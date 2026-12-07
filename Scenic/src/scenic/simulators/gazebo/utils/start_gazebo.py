import logging
from time import monotonic, sleep

from action_msgs.msg import GoalStatus
from simulation_interfaces.action import SimulateSteps
from simulation_interfaces.srv import SetSimulationState, ResetSimulation
from simulation_interfaces.msg import Result, SimulationState

import rclpy

from scenic.simulators.gazebo.utils.ros_services import GazeboServiceTimeout, call_service


def _set_simulation_state(node, client, state):
    request = SetSimulationState.Request()
    request.state.state = state
    deadline = monotonic() + 30
    while True:
        try:
            call_service(node, client, request, timeout=min(5.0, max(0.0, deadline - monotonic())))
            return
        except GazeboServiceTimeout as exc:
            # gzserver can time out observing the transition after sending it to Gazebo.
            # Setting the same absolute play/pause state again is safe.
            if deadline - monotonic() <= 0.25:
                raise
            logging.warning("Retrying Gazebo %s request: %s",
                            "pause" if state == SimulationState.STATE_PAUSED else "play", exc)
            sleep(0.25)


def PauseGazebo(node, client):
    _set_simulation_state(node, client, SimulationState.STATE_PAUSED)


def UnpauseGazebo(node, client):
    _set_simulation_state(node, client, SimulationState.STATE_PLAYING)


def TakeStep(node, client, steps, simulated_seconds):
    """Wait for Gazebo to finish the requested physics iterations."""
    if not client.wait_for_server(timeout_sec=5):
        raise RuntimeError("Gazebo action /gzserver/simulate_steps is unavailable")
    goal = client.send_goal_async(SimulateSteps.Goal(steps=steps))
    # Goal acceptance and the action result are separate events. Scenic may
    # read the next pose only after the requested physics iterations finish.
    rclpy.spin_until_future_complete(node, goal, timeout_sec=5)
    if not goal.done():
        raise RuntimeError("Timed out waiting for Gazebo to accept the step goal")
    handle = goal.result()
    if not handle.accepted:
        raise RuntimeError(f"Gazebo rejected the request for {steps} physics steps")

    # StepSimulation can acknowledge a batch before the physics loop runs it.
    # The action result arrives after completion; ROS callbacks also run here.
    future = handle.get_result_async()
    try:
        timeout = max(30, 10 * simulated_seconds)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"Timed out waiting for Gazebo to finish {steps} physics steps")
    finally:
        if not future.done() and rclpy.ok(context=node.context):
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=5)
    response = future.result()
    result = response.result.result
    if response.status != GoalStatus.STATUS_SUCCEEDED or result.result != Result.RESULT_OK:
        raise RuntimeError(f"Gazebo stepping failed (status {response.status}): {result.error_message}")


def ResetGazeboWorld(node, client):
    """Reset the Gazebo world."""
    call_service(node, client, ResetSimulation.Request(), timeout=30.0)

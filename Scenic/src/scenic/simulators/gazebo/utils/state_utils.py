from threading import Condition

from simulation_interfaces.srv import GetEntityState
from scenic.simulators.gazebo.utils.quaternion_utils import euler_from_quaternion
from scenic.simulators.gazebo.utils.ros_services import call_service

import numpy as np


def _gz_service(service, request_type, request, response_type):
    import subprocess
    from google.protobuf import text_format

    # A separate client lets high-rate Python sensor callbacks keep dispatching.
    command = ["gz", "service", "-s", service, "--reqtype", request_type,
               "--reptype", response_type.DESCRIPTOR.full_name, "--timeout", "3000",
               "--req", request]
    for _ in range(2):
        try:
            result = subprocess.run(command, capture_output=True, text=True, timeout=5)
        except subprocess.TimeoutExpired as exc:
            reason = str(exc)
            continue
        if result.returncode == 0:
            response = text_format.Parse(result.stdout, response_type())
            if response.data:
                return response.data
        reason = result.stderr.strip() or "empty reply"
    raise RuntimeError(f"Gazebo did not answer {service} after two requests: {reason}")


def _world_sdf(world_name):
    import xml.etree.ElementTree as ET
    try:
        from gz.msgs.stringmsg_pb2 import StringMsg
    except ImportError:
        from gz.msgs10.stringmsg_pb2 import StringMsg

    xml = _gz_service(f"/world/{world_name}/generate_world_sdf",
                      "gz.msgs.SdfGeneratorConfig", "global_entity_gen_config {}", StringMsg)
    return ET.fromstring(xml).find("world")


def get_physics_timestep():
    """Read the physics step from the world served on this partition."""
    try:
        from gz.msgs.stringmsg_v_pb2 import StringMsg_V
    except ImportError:
        from gz.msgs10.stringmsg_v_pb2 import StringMsg_V

    worlds = _gz_service("/gazebo/worlds", "gz.msgs.Empty", "", StringMsg_V)
    # The ROS step action counts physics ticks. Picking another world's step
    # size would silently advance the wrong duration on every Scenic decision.
    if len(worlds) != 1:
        raise RuntimeError("Multiple Gazebo worlds found; specify physics_timestep on GazeboSimulator")
    # Gazebo Sim's SimulationRunner uses the first physics profile. SDFormat
    # supplies a 1 ms max_step_size when the world leaves it unspecified.
    return float(_world_sdf(worlds[0]).findtext("physics[1]/max_step_size", "0.001"))


def get_world_model_pose(world_name, model_name):
    """Get a top-level model's live pose from a Gazebo Sim world snapshot."""
    for model in _world_sdf(world_name).findall("model"):
        if model.get("name") == model_name:
            return tuple(map(float, model.findtext("pose", "0 0 0 0 0 0").split()))
    raise RuntimeError(f"Model {model_name!r} missing from Gazebo world {world_name!r}")


class WorldPoseStream:
    """Read model poses broadcast by SceneBroadcaster while the world is paused."""

    def __init__(self, world):
        self.world = world
        self.topic = f"/world/{world}/pose/info"
        self.condition = Condition()
        self.latest = None
        self.node = None
        try:
            from gz.msgs.pose_v_pb2 import Pose_V
            from gz.transport import Node
        except ImportError:
            try:
                from gz.msgs10.pose_v_pb2 import Pose_V
                from gz.transport13 import Node
            except ImportError:
                return  # The CLI snapshot also works without Python transport bindings.
        node = Node()
        if node.subscribe(Pose_V, self.topic, self._receive):
            self.node = node

    def _receive(self, message):
        with self.condition:
            self.latest = message
            self.condition.notify_all()

    def model_pose(self, name, stamp):
        if self.node is not None:
            # SceneBroadcaster repeats the final timestamp while paused. Require a
            # new broadcast so a cached pose from before the last step cannot win.
            with self.condition:
                previous = self.latest

                def at_boundary():
                    if self.latest is None or self.latest is previous:
                        return False
                    received = self.latest.header.stamp
                    return (received.sec, received.nsec) >= (stamp.sec, stamp.nanosec)

                arrived = self.condition.wait_for(at_boundary, timeout=0.5)
                message = self.latest
            if arrived:
                poses = [p for p in message.pose if p.name == name]
                if len(poses) == 1:
                    p, q = poses[0].position, poses[0].orientation
                    return (p.x, p.y, p.z, *euler_from_quaternion(q.x, q.y, q.z, q.w))
        # Older worlds may lack the broadcaster, or reuse a model name on a link.
        return get_world_model_pose(self.world, name)

    def close(self):
        if self.node is not None:
            self.node.unsubscribe(self.topic)
            self.node = None

def GetObjectPose(obj, node, client, frame="map"):
    """
    String obj: the name of the object
    String frame: the reference frame for the pose
    Returns: dictionary containing pose information
    """
    state = GetObjectGazeboState(obj, node, client, frame=frame)
    if state:
        pos = state.pose.position
        ori = state.pose.orientation
        ori = euler_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        return dict(x=pos.x, y=pos.y, z=pos.z, roll=ori[0], pitch=ori[1], yaw=ori[-1])

    return None


def GetObjectState(obj, node, client, frame="map"):
    """
    Probably what you want to call to get an object's current states
    String obj: the name of the object
    String frame: the reference frame for the pose
    Returns: dictionary containing state information
    """
    try:
        state = GetObjectGazeboState(obj, node, client, frame)
        if state:
            pos = state.pose.position
            ori = state.pose.orientation
            ori = euler_from_quaternion(ori.x, ori.y, ori.z, ori.w)
            linear = state.twist.linear
            angular = state.twist.angular
            # Keep the ROS timestamp alongside the twist so a pose obtained
            # from SceneBroadcaster can be checked against this physics step.
            state = dict(
                stamp=state.header.stamp,
                x=pos.x,
                y=pos.y,
                z=pos.z,
                roll=ori[0],
                pitch=ori[1],
                yaw=ori[-1],
                speed=np.linalg.norm(np.array([linear.x, linear.y, linear.z])),
                velocity=linear,
                angularSpeed=np.linalg.norm(np.array([angular.x, angular.y, angular.z])),
                angularVelocity=angular,
            )
        return state
    except Exception as e:
        node.get_logger().error("GetObjectState failed!")
        raise e


def GetObjectGazeboState(obj, node, client, frame="map"):
    """Read an entity's state from Gazebo."""
    request = GetEntityState.Request(entity=obj)
    return call_service(node, client, request).state

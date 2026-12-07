"""Scenic action for the AUV's Gazebo Transport thrusters."""

from gz.msgs.double_pb2 import Double
from gz.transport import Node
from scenic.core.simulators import Action


class Thrusters:
    def __init__(self, model):
        self.node = Node()
        # Gazebo derives these topics from the model and joint names in auv.sdf.
        # Publisher order must match the (left, right) pair returned by the pilot.
        self.publishers = [
            self.node.advertise(f"/model/{model}/joint/{side}_thruster/cmd_thrust", Double)
            for side in ("left", "right")
        ]


class SetThrust(Action):
    def __init__(self, left, right):
        self.forces = (left, right)

    def applyTo(self, agent, simulation):
        # Actions are retained in Scenic's trajectory. Keep native handles on
        # the simulation so repeated episodes have independent publishers.
        if not hasattr(simulation, "auv_thrusters"):
            simulation.auv_thrusters = {}
        if agent.name not in simulation.auv_thrusters:
            simulation.auv_thrusters[agent.name] = Thrusters(agent.name)
        motors = simulation.auv_thrusters[agent.name]
        for publisher, force in zip(motors.publishers, self.forces):
            if not publisher.publish(Double(data=force)):
                raise RuntimeError("Gazebo thrust publication failed")

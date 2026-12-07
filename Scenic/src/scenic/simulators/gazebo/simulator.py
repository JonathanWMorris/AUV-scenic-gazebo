"""Simulator interface for Gazebo."""
from copy import copy
import logging
import math
import sys
from time import monotonic
import traceback
from uuid import uuid4

from simulation_interfaces.action import SimulateSteps
from simulation_interfaces.srv import (
    SpawnEntity, 
    DeleteEntity, 
    SetSimulationState, 
    GetEntityState, 
    SetEntityState, 
    ResetSimulation,
)
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions

from scenic.core.simulators import Simulation, SimulationCreationError, Simulator
from scenic.core.vectors import Vector
from scenic.simulators.gazebo.sensors import (
    GazeboCameraStartupTimeout,
    GazeboRGBSensor,
    sdf_with_cameras,
)
from scenic.simulators.gazebo.utils.spawn_delete_model import DeleteObject, SpawnObject
from scenic.simulators.gazebo.utils.start_gazebo import (
    PauseGazebo,
    ResetGazeboWorld,
    UnpauseGazebo,
    TakeStep
)
from scenic.simulators.gazebo.utils.state_utils import ( 
    GetObjectState,
    get_physics_timestep,
    WorldPoseStream,
)

from scenic.core.simulators import SimulationCreationError
from scenic.syntax.veneer import verbosePrint

class GazeboSimCreationError(SimulationCreationError):
    """
    If anything went wrong in setting up the scene, this error is thrown.
    If Scenic is run using the CLI, The current scene terminates, and a new scene is started
    Args:
    String msg: the message to be given
    """

    def __init__(self, msg):
        self.msg = msg
        super().__init__(self.msg)


class GazeboSimRuntimeError(SimulationCreationError):
    """
    If anything went wrong in running the scene, this error is thrown.
    If Scenic is run using the CLI, The current scene terminates, and a new scene is started
    Args:
    String msg: the message to be given
    Exception exc: the exception thrown by other parts of the code that makes us stop scene
    """

    def __init__(self, msg, exc):
        self.msg = exc.args[0]
        self.file_name, self.lineno = exc.filename, exc.lineno
        super().__init__(self.msg)
        self.with_traceback(exc.__traceback__)


class GazeboSimulator(Simulator):
    """Implementation of `Simulator`."""

    def __init__(
        self,
        record="",
        timestep=0.1,
        physics_timestep=None,
    ):  
        super().__init__()
        verbosePrint(f"Connecting to Gazebo simulator")
        self.timestep = timestep
        self.physics_timestep = physics_timestep
        self.record = record
        self.scenario_number = 0

        # Let Scenic handle Ctrl+C and clean up while the ROS context is live.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

        # create rclpy node and clients to interact with gazebo services
        self.scenicNode = rclpy.create_node("scenic")
        self.spawnClient = self.scenicNode.create_client(SpawnEntity, "/gzserver/spawn_entity")
        self.deleteClient = self.scenicNode.create_client(DeleteEntity, "/gzserver/delete_entity")
        self.controlClient = self.scenicNode.create_client(SetSimulationState, "/gzserver/set_simulation_state")
        self.resetClient = self.scenicNode.create_client(ResetSimulation, "/gzserver/reset_simulation")
        self.observeClient = self.scenicNode.create_client(GetEntityState, "/gzserver/get_entity_state")
        self.stepClient = ActionClient(self.scenicNode, SimulateSteps, "/gzserver/simulate_steps")
        self.poseClient = self.scenicNode.create_client(SetEntityState, "/gzserver/set_entity_state")


    def createSimulation(self, scene, timestep, **kwargs):
        if timestep is not None and timestep != self.timestep:
            raise RuntimeError(
                "cannot customize timestep for individual Gazebo simulations; "
                "set timestep when creating the GazeboSimulator instead"
            )
        
        self.scenario_number += 1
        return GazeboSimulation(
            scene,
            self.scenicNode,
            self.spawnClient,
            self.deleteClient,
            self.controlClient,
            self.resetClient,
            self.observeClient,
            self.stepClient,
            self.poseClient,
            self.record,
            timestep=self.timestep,
            physics_timestep=self.physics_timestep,
            **kwargs,
        )

    def destroy(self):
        self.stepClient.destroy()
        self.stepClient = None
        self.scenicNode.destroy_node()
        rclpy.shutdown()
        super().destroy()


class GazeboSimulation(Simulation):
    """
    Simulation class for Gazebo-Scenic
    gazebo_<xyz>_ground_truth: the offset FROM the Gazebo frame TO the robot frame
    gazebo_yaw_ground_truth: true offset FROM the Gazebo frame TO the robot frame
    """

    def __init__(self, scene, scenicNode, spawnClient, deleteClient, controlClient, resetClient, observeClient, stepClient, poseClient, record, timestep=0.1, physics_timestep=None, **kwargs):
        self.scenicNode = scenicNode
        self.spawnClient = spawnClient
        self.deleteClient = deleteClient
        self.controlClient = controlClient
        self.resetClient = resetClient
        self.observeClient = observeClient
        self.stepClient = stepClient
        self.poseClient = poseClient
        
        self.record = record
        self.timestep = timestep
        self.physics_timestep = physics_timestep
        self.step_actions = []
        self._spawned_objects = []
        self._cameras = []
        self._world_pose_streams = {}
        self._initial_placement_complete = False
        self._setup_complete = False
        self.navigation_status = None

        self.transforms_available = True
        self.numSteps = 0

        # TODO the following gazebo_<>_ground_truth are meant to be used in
        # coordinate transform functions. Specify them if needed
        self.gazebo_x_ground_truth = 0.0
        self.gazebo_y_ground_truth = 0.0
        self.gazebo_z_ground_truth = 0.0
        self.gazebo_to_robot_yaw_rot = 0.0
        self.gazebo_yaw_ground_truth = 0.0
        
        super().__init__(scene, timestep=timestep, **kwargs)

    def setup(self):
        if self.physics_timestep is None:
            self.physics_timestep = get_physics_timestep()
        for name in ("timestep", "physics_timestep"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"Gazebo {name} must be finite and positive (got {value})")
        self._ticks_per_step = self.timestep / self.physics_timestep
        PauseGazebo(self.scenicNode, self.controlClient)
        super().setup()  # Calls createObjectInSimulator for each object
        # Placement has finished even if a camera now times out. Teardown
        # uses this flag to reset the world after a failed warm-up.
        self._initial_placement_complete = True
        self._start_cameras(self._cameras)
        self._setup_complete = True

    def _start_cameras(self, cameras):
        if not cameras:
            return
        for camera, topic in cameras:
            camera.connect(self.scenicNode, topic)

        # Scenic asks for an observation at step zero. Let the renderer
        # produce the first frames after all initial models have been placed.
        UnpauseGazebo(self.scenicNode, self.controlClient)
        try:
            deadline = monotonic() + 30
            while pending := [topic for camera, topic in cameras if not camera.ready]:
                remaining = deadline - monotonic()
                if remaining <= 0:
                    raise GazeboCameraStartupTimeout(
                        f"No RGB camera image received within 30 seconds on {', '.join(pending)}"
                    )
                rclpy.spin_once(self.scenicNode, timeout_sec=min(0.05, remaining))
            for camera, topic in cameras:
                # A decoding error also wakes the readiness loop. Reading once
                # here reports it on the Scenic thread before the first decision.
                try:
                    camera.getObservation()
                except RuntimeError as exc:
                    raise RuntimeError(f"Cannot read RGB camera on {topic}: {exc}") from exc
        finally:
            PauseGazebo(self.scenicNode, self.controlClient)

    def createObjectInSimulator(self, obj):
        """Place the object and prepare its declared cameras."""
        # Robot and SDF objects can refer to entities already in the world.
        # Only a model we spawn can receive a new camera in its SDF.
        spawn = obj.object_type not in ("robot", "sdf_object", "goal_object")
        cameras = {}
        generated = []
        for key, specification in obj.sensors.items():
            if not isinstance(specification, GazeboRGBSensor):
                continue
            camera = copy(specification)
            topic = camera.ros_topic
            if not topic:
                if not spawn:
                    raise ValueError(
                        f"RGB camera {key!r} on {obj.name!r} requires an existing ROS image topic"
                    )
                name = f"scenic_rgb_{uuid4().hex}"
                topic = camera.output_topic or f"/scenic/camera/{name}/image"
                generated.append((camera, name, topic))
            cameras[key] = (camera, topic)

        sdf_xml = sdf_with_cameras(obj.description_file, generated) if generated else None
        if spawn:
            self._spawn_object(obj, sdf_xml)
        if cameras:
            # Each run owns its callbacks and buffers, even if a scene is reused.
            runtime_sensors = {key: camera for key, (camera, _) in cameras.items()}
            obj.sensors = {**obj.sensors, **runtime_sensors}
            bindings = list(cameras.values())
            self._cameras.extend(bindings)
            if self._setup_complete:
                # A runtime spawn needs its own warm-up. Initial placements
                # instead share the single warm-up in setup().
                self._start_cameras(bindings)

    def _spawn_object(self, obj, sdf_xml):
        position = obj.position
        position = (position[0], position[1], position[2], obj.roll, obj.pitch, obj.yaw)
        x, y, z, roll, pitch, yaw = self.ScenicToGazeboMap(position, obj=obj)

        try:
            SpawnObject(
                obj.name,
                object_xml=obj.description_file,
                node=self.scenicNode,
                client=self.spawnClient,
                x=x,
                y=y,
                z=z,
                roll=roll,
                pitch=pitch,
                yaw=yaw,
                file_type=obj.description_file_type,
                sdf_xml=sdf_xml,
            )
        except (OSError, RuntimeError) as exc:
            raise GazeboSimCreationError(f"Could not spawn {obj.name!r}: {exc}") from exc
        # Delete only confirmed spawns during teardown, including partial setup.
        self._spawned_objects.append(obj.name)

    def step(self):
        """Apply queued actions and advance to the next simulated-time boundary."""
        for a in self.step_actions:
            try:
                a()
            except Exception as e:
                print(
                    f"Failed to execute action, proceed to next action, exception\n{str(e)}"
                )
                logging.error(traceback.format_exc())
        self.step_actions = []

        # Round cumulative targets so fractional ticks do not accumulate drift.
        start_tick = round(self.numSteps * self._ticks_per_step)
        end_tick = round((self.numSteps + 1) * self._ticks_per_step)
        ticks = end_tick - start_tick
        if ticks:
            TakeStep(self.scenicNode, self.stepClient, ticks, ticks * self.physics_timestep)
            # The action can report the final iteration before gzserver sees the
            # paused flag. Synchronize that flag before another goal can start.
            PauseGazebo(self.scenicNode, self.controlClient)
        self.numSteps += 1

    def getProperties(self, obj, properties):
        """
        Gets the state of the object at each timestep
        Not directly called by the user
        """
        try:
            obj_gazebo_state = GetObjectState(obj.name, node=self.scenicNode, client=self.observeClient)
            pose = (
                obj_gazebo_state["x"],
                obj_gazebo_state["y"],
                obj_gazebo_state["z"],
                obj_gazebo_state["roll"],
                obj_gazebo_state["pitch"],
                obj_gazebo_state["yaw"],
            )

            # ros_gz_sim can report identity even after a dynamic model moves.
            world = getattr(obj, "gazebo_pose_world", "")
            if world and not any(pose):
                if world not in self._world_pose_streams:
                    self._world_pose_streams[world] = WorldPoseStream(world)
                pose = self._world_pose_streams[world].model_pose(
                    obj.name, obj_gazebo_state["stamp"]
                )
            pose = self.GazeboToScenicMap(pose, obj=obj)
            v = obj_gazebo_state["velocity"]
            w = obj_gazebo_state["angularVelocity"]
            d = dict(
                position=Vector(pose[0], pose[1], pose[2]),
                yaw=pose[-1],
                pitch=pose[4],
                roll=pose[3],
                speed=obj_gazebo_state["speed"],
                velocity=Vector(v.x, v.y, v.z),
                angularSpeed=obj_gazebo_state["angularSpeed"],
                angularVelocity=Vector(w.x, w.y, w.z),
            )

            return d

        except Exception as e:
            raise RuntimeError(f"Failed to read Gazebo state for {obj.name!r}: {e}") from e

    def destroy(self):
        # Scenic also calls destroy while unwinding a failed setup or step.
        # Keep that original exception visible if entity removal fails too.
        original_error = sys.exc_info()[1]
        cleanup_errors = []

        def attempt(operation, *args):
            try:
                operation(*args)
            except Exception as exc:
                logging.warning("Gazebo cleanup failed in %s: %s", operation.__name__, exc)
                cleanup_errors.append(exc)

        try:
            for stream in self._world_pose_streams.values():
                attempt(stream.close)
            for camera, _ in self._cameras:
                attempt(camera.close)
            # Reset the world even if camera startup failed after placement.
            if self._initial_placement_complete:
                attempt(PauseGazebo, self.scenicNode, self.controlClient)
            for name in self._spawned_objects:
                attempt(DeleteObject, name, self.scenicNode, self.deleteClient)
            if self._initial_placement_complete:
                attempt(ResetGazeboWorld, self.scenicNode, self.resetClient)
        finally:
            self.stepClient = None
            super().destroy()
        if cleanup_errors and original_error is None:
            raise cleanup_errors[0]
        
    # NOTE: You may need to modify these to your own use case if needed.
    def GazeboToRobotMap(self, pose):
        """
        Converts from the gazebo map frame to the Robot map frame
        Args:
        pose = Tuple(x, y, z, roll, pitch, yaw)
        """
        x_offset = self.gazebo_x_ground_truth
        y_offset = self.gazebo_y_ground_truth
        z_offset = self.gazebo_z_ground_truth
        yaw_offset = self.gazebo_yaw_ground_truth
        yaw_rotation = self.gazebo_to_robot_yaw_rot

        g = np.array(
            [
                [np.cos(yaw_offset), -np.sin(yaw_offset), x_offset],
                [np.sin(yaw_offset), np.cos(yaw_offset), y_offset],
                [0, 0, 1],
            ]
        )
        g = np.linalg.inv(g)

        x, y, _ = g @ np.array(list(pose[:2]) + [1])
        z = pose[2] - z_offset
        yaw = pose[-1] - yaw_offset

        return (x, y, z, pose[3], pose[4], yaw)

    def RobotToGazeboMap(self, pose):
        """
        Converts from the Robot map frame to the gazebo map frame
        Args:
        pose: (x, y, z, roll, pitch, yaw)
        """
        x_offset = self.gazebo_x_ground_truth
        y_offset = self.gazebo_y_ground_truth
        z_offset = self.gazebo_z_ground_truth
        yaw_offset = self.gazebo_yaw_ground_truth
        g = np.array(
            [
                [np.cos(yaw_offset), -np.sin(yaw_offset), x_offset],
                [np.sin(yaw_offset), np.cos(yaw_offset), y_offset],
                [0, 0, 1],
            ]
        )
        x, y, _ = g @ np.array(list(pose[:2]) + [1])

        z = pose[2] + z_offset
        yaw = pose[-1] + yaw_offset

        return (x, y, z, pose[3], pose[4], yaw)

    def ScenicToRobotMap(self, pose, obj=None):
        """
        Converts from the Scenic map coordinate to the Robot map frame
        Args:
        pose: (x, y, z, yaw)
        """
        x, y, z, roll, pitch, yaw = pose
        if obj and hasattr(obj, "positionOffset"):
            dx, dy, dz = (
                obj.positionOffset[0],
                obj.positionOffset[1],
                obj.positionOffset[2],
            )
            x = x + dx
            y = y + dy
            z = z + dz

        # At zero yaw Scenic faces world +Y. That same direction is +pi/2
        # for a Gazebo model whose nose points along its local +X axis.
        return (x, y, z, roll, pitch, yaw + math.pi / 2)

    def RobotToScenicMap(self, pose, obj=None):
        """
        Converts from the Robot 'map' frame coordinate to the Scenic map coordinate
        Args:
        pose: (x, y, z, roll, pitch, yaw)
        obj: the Scenic object
        """
        x, y, z, roll, pitch, yaw = pose

        if obj and hasattr(obj, "positionOffset"):
            dx, dy, dz = (
                obj.positionOffset[0],
                obj.positionOffset[1],
                obj.positionOffset[2],
            )
            x = x - dx
            y = y - dy
            z = z - dz
        return (x, y, z, roll, pitch, yaw - math.pi / 2)

    def ScenicToGazeboMap(self, pose, obj=None):
        """
        Converts from the Scenic map coordinate to the Gazebo map frame coordinate
        Args:
        pose = Tuple(x, y, z, roll, pitch, yaw)
        obj: the scenic object
        """
        return self.RobotToGazeboMap(self.ScenicToRobotMap(pose, obj=obj))

    def GazeboToScenicMap(self, pose, obj=None):
        """
        Converts from the Gazebo map frame coordinate to the Scenic map coordinate
        Args:
        pose = Tuple(x, y, z, roll, pitch, yaw)
        obj: the scenic object
        """
        return self.RobotToScenicMap(self.GazeboToRobotMap(pose), obj=obj)

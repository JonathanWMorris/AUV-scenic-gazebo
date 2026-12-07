# Code adapted from the spawn_model script from gazebo_ros

from pathlib import Path

from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from simulation_interfaces.srv import DeleteEntity, SpawnEntity

from scenic.simulators.gazebo.utils.quaternion_utils import quaternion_from_euler
from scenic.simulators.gazebo.utils.ros_services import call_service


def DeleteObject(name, node, client, sim=None):
    """Delete an entity by name."""
    call_service(node, client, DeleteEntity.Request(entity=name))
    return True


def SpawnObject(
    name,
    object_xml,
    node,
    client,
    x=0,
    y=0,
    z=0,
    roll=0,
    pitch=0,
    yaw=0,
    file_type="sdf",
    ref_frame="world",
    *,
    sdf_xml=None,
):
    """Spawn a model file or an inline SDF model at the requested pose."""
    if sdf_xml is None:
        path = Path(object_xml).resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Gazebo model file does not exist: {path}")

    qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)
    pose = Pose(
        position=Point(x=float(x), y=float(y), z=float(z)),
        orientation=Quaternion(x=float(qx), y=float(qy), z=float(qz), w=float(qw)),
    )
    # Scenic uses this name for state queries, actuator topics and deletion.
    # A collision must fail rather than silently binding those to another model.
    request = SpawnEntity.Request(name=name, allow_renaming=False)
    resource = getattr(request, "entity_resource", request)  # Jazzy uses flat fields.
    if sdf_xml is None:
        resource.uri = str(path)
    else:
        # This copy contains the sensors for one instance of the source model.
        resource.resource_string = sdf_xml
    request.initial_pose = PoseStamped(pose=pose)
    request.initial_pose.header.frame_id = ref_frame
    call_service(node, client, request)
    return True

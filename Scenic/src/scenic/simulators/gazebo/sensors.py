"""RGB cameras for the Gazebo backend."""

import math
from operator import index
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from scenic.core.sensors import NO_OBSERVATION, CallbackSensor, RGBSensor


class GazeboCameraStartupTimeout(RuntimeError):
    """Gazebo did not deliver the first frame from a subscribed camera in time."""


class GazeboRGBSensor(CallbackSensor, RGBSensor):
    """Read RGB images from a camera attached to a Gazebo model.

    Offsets use Scenic's object frame and rotations are (yaw, pitch, roll)
    in radians. Set attributes["link"] to select a mounting link or
    attributes["topic"] to read an existing ROS Image topic.
    """

    def __init__(
        self, offset=(0, 0, 0), rotation=(0, 0, 0), width=None, height=None, attributes=None
    ):
        super().__init__()
        self.offset = tuple(offset)
        self.rotation = tuple(rotation)
        self.width = None if width is None else index(width)
        self.height = None if height is None else index(height)
        if any(size is not None and size <= 0 for size in (self.width, self.height)):
            raise ValueError("Camera width and height must be positive")
        self.attributes = dict(attributes or {})
        self.ros_topic = self.attributes.get("topic")
        self.output_topic = self.attributes.get("output_topic")
        if self.ros_topic and self.output_topic:
            raise ValueError("Specify either a ROS input topic or a Gazebo output topic")
        self._error = None
        self._unsubscribe = None

    def add_to_model(self, model, name, topic):
        """Add a camera to an SDF model with a pose expressed in the model frame."""
        link_name = self.attributes.get("link", model.get("canonical_link"))
        links = model.findall("link")
        link = next(
            (link for link in links if not link_name or link.get("name") == link_name), None
        )
        if link is None:
            raise ValueError(
                f"Cannot mount RGB camera on link {link_name!r} in model {model.get('name')!r}"
            )

        x, y, z = self.offset
        yaw, pitch, roll = self.rotation
        # Scenic's +Y forward and +X right become Gazebo's +X forward and -Y right.
        pose = (y, -x, z, roll, -pitch, yaw)
        # The link carries the sensor as it moves. The initial mount pose is
        # measured from the model origin, even when the chosen link is offset.
        sensor = ET.SubElement(link, "sensor", name=name, type="camera")
        ET.SubElement(sensor, "pose", relative_to="__model__").text = " ".join(map(str, pose))
        ET.SubElement(sensor, "topic").text = topic
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = str(self.attributes.get("update_rate", 10))

        camera = ET.SubElement(sensor, "camera")
        ET.SubElement(camera, "horizontal_fov").text = str(
            self.attributes.get("horizontal_fov", math.pi / 3)
        )
        image = ET.SubElement(camera, "image")
        ET.SubElement(image, "width").text = str(self.width or 640)
        ET.SubElement(image, "height").text = str(self.height or 480)
        ET.SubElement(image, "format").text = "R8G8B8"
        clip = ET.SubElement(camera, "clip")
        ET.SubElement(clip, "near").text = str(self.attributes.get("near", 0.05))
        ET.SubElement(clip, "far").text = str(self.attributes.get("far", 100))

    def connect(self, ros_node, topic):
        """Subscribe to a generated Gazebo camera or a configured ROS image topic."""
        self._lastObservation = NO_OBSERVATION
        self._error = None
        if self.ros_topic:
            # An existing camera supplies ROS Image messages. Cameras added by
            # sdf_with_cameras publish Gazebo Image messages on Gazebo Transport.
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image

            subscription = ros_node.create_subscription(
                Image, topic, self.onData, qos_profile_sensor_data
            )
            self._unsubscribe = lambda: ros_node.destroy_subscription(subscription)
        else:
            try:
                from gz.msgs.image_pb2 import Image
                from gz.transport import Node
            except ImportError:
                try:
                    from gz.msgs10.image_pb2 import Image
                    from gz.transport13 import Node
                except ImportError as exc:
                    raise RuntimeError(
                        "Gazebo RGB cameras require Gazebo Transport and Gazebo Msgs "
                        "Python bindings for the running simulator"
                    ) from exc
            node = Node()
            if not node.subscribe(Image, topic, self.onData):
                raise RuntimeError(f"Cannot subscribe to Gazebo image topic {topic!r}")
            self._unsubscribe = lambda: node.unsubscribe(topic)

    def close(self):
        if self._unsubscribe is not None:
            self._unsubscribe()
            self._unsubscribe = None

    def onData(self, data):
        # Gazebo invokes this from a transport thread. Surface decoding errors
        # in the simulation thread.
        try:
            super().onData(data)
        except ValueError as exc:
            self._error = str(exc)

    @property
    def ready(self):
        return self._error is not None or self._lastObservation is not NO_OBSERVATION

    def getObservation(self):
        if self._error is not None:
            raise RuntimeError(self._error)
        return super().getObservation()

    def process(self, data):
        if self.ros_topic:
            encoding = data.encoding
        else:
            enum = data.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type
            pixel_format = enum.values_by_number.get(data.pixel_format_type)
            encoding = pixel_format.name if pixel_format else data.pixel_format_type
            encoding = {"RGB_INT8": "rgb8", "BGR_INT8": "bgr8"}.get(encoding, encoding)
        if encoding not in ("rgb8", "bgr8"):
            raise ValueError(f"Unsupported Gazebo camera encoding {encoding!r}")

        height, width, stride = data.height, data.width, data.step
        pixels = np.frombuffer(data.data, dtype=np.uint8)
        if height <= 0 or width <= 0 or stride < 3 * width or pixels.size != height * stride:
            raise ValueError("Invalid Gazebo camera dimensions, row stride or buffer size")
        # step includes any row padding. Remove it before grouping RGB triples,
        # then copy so the observation owns its pixels after the callback returns.
        rgb = pixels.reshape(height, stride)[:, : 3 * width].reshape(height, width, 3)
        if encoding == "bgr8":
            rgb = rgb[:, :, ::-1]
        return rgb.copy()


def sdf_with_cameras(path, cameras):
    """Add cameras to a copy of an SDF model, preserving local resource paths."""
    path = Path(path).resolve()
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise ValueError(f"Invalid XML in {path}") from exc
    models = root.findall("model")
    if root.tag != "sdf" or len(models) != 1:
        raise ValueError(f"RGB camera placement requires a single SDF model in {path}")

    # Inline SDF has no source directory. Resolve file paths that were relative
    # to the original model before passing the modified SDF to Gazebo.
    resource_tags = {
        "uri", "albedo_map", "normal_map", "roughness_map", "metalness_map",
        "environment_map", "ambient_occlusion_map", "emissive_map", "light_map",
        "diffuse", "normal",
    }
    for element in root.iter():
        if element.tag in resource_tags and element.text:
            value = element.text.strip()
            resource = path.parent / value
            if value and "://" not in value and not Path(value).is_absolute() and resource.exists():
                element.text = str(resource.resolve())

    for camera, name, topic in cameras:
        camera.add_to_model(models[0], name, topic)
    return ET.tostring(root, encoding="unicode")

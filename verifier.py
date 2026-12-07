"""Independent, sampled centerline coverage for the flat inspection world."""

from bisect import bisect_left
from collections import deque
from pathlib import Path
from threading import Lock
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from scenic.simulators.gazebo.sensors import GazeboRGBSensor


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nsec


class InspectionCamera(GazeboRGBSensor):
    """Keep the normal RGB observation and independently buffer timestamped frames."""

    def add_to_model(self, model, name, topic):
        super().add_to_model(model, name, topic)
        plugin = ET.SubElement(model, "plugin", filename="gz-sim-pose-publisher-system",
                               name="gz::sim::systems::PosePublisher")
        ET.SubElement(plugin, "publish_model_pose").text = "true"
        ET.SubElement(plugin, "publish_link_pose").text = "false"
        ET.SubElement(plugin, "update_frequency").text = "100"

    def connect(self, ros_node, topic):
        from gz.msgs.pose_pb2 import Pose
        from gz.transport import Node

        # connect runs on the runtime copy of the Scenic sensor for this episode.
        self.lock = Lock()
        self.poses = deque(maxlen=256)
        self.frames = deque(maxlen=16)
        self.dropped = 0
        self.coverage = None
        self.pose_topic = "/auv/pose"
        self.pose_node = Node()
        if not self.pose_node.subscribe(Pose, self.pose_topic, self._on_pose):
            raise RuntimeError(f"Could not subscribe to {self.pose_topic}")
        super().connect(ros_node, topic)

    def close(self):
        super().close()
        if getattr(self, "pose_node", None) is not None:
            self.pose_node.unsubscribe(self.pose_topic)
            self.pose_node = None

    def _on_pose(self, pose):
        if pose.name == "auv":
            p, q = pose.position, pose.orientation
            sample = (stamp_ns(pose), np.array([p.x, p.y, p.z]), (q.x, q.y, q.z, q.w))
            with self.lock:
                if not self.poses or sample[0] > self.poses[-1][0]:
                    self.poses.append(sample)

    def process(self, message):
        rgb = super().process(message)
        with self.lock:
            if len(self.frames) == self.frames.maxlen:
                self.dropped += 1
            self.frames.append((stamp_ns(message), rgb))
        return rgb

    @property
    def ready(self):
        # Keep Gazebo playing through warm-up until even a step-zero placement
        # run has a frame bracketed by pose samples.
        if self._error is not None:
            return True
        if not super().ready:
            return False
        with self.lock:
            return bool(self.poses and any(
                self.poses[0][0] <= stamp <= self.poses[-1][0]
                for stamp, _ in self.frames
            ))

    def matched_frames(self):
        """Only use exact poses or interpolation between close simulation timestamps."""
        matched = []
        with self.lock:
            times = [pose[0] for pose in self.poses]
            while self.frames and times:
                stamp, rgb = self.frames[0]
                i = bisect_left(times, stamp)
                if i == len(times):
                    break  # a later pose can bracket this frame on the next step
                self.frames.popleft()
                _, pos, quat = self.poses[i]
                if times[i] == stamp:
                    attitude = Rotation.from_quat(quat)
                elif i and times[i] - times[i - 1] <= 100_000_000:
                    # Interpolate translation and rotation at image capture time.
                    # Wider pose gaps (>100 ms) give too uncertain a projection.
                    prev_time, prev_pos, prev_quat = self.poses[i - 1]
                    t = (stamp - prev_time) / (times[i] - prev_time)
                    pos = prev_pos + t * (pos - prev_pos)
                    attitude = Slerp([0, 1], Rotation.from_quat([prev_quat, quat]))(t)
                else:
                    self.dropped += 1
                    continue
                matched.append((rgb, pos, attitude))
            unpaired = self.dropped + len(self.frames)
        return matched, unpaired

    def coverage_report(self, segments, length, overlay):
        if self.coverage is None:
            self.coverage = CableCoverage(segments, length, self, overlay)
        frames, unpaired = self.matched_frames()
        for rgb, position, attitude in frames:
            self.coverage.observe(rgb, position, attitude)
        return self.coverage.report(unpaired)


class CableCoverage:
    def __init__(self, segments, length, camera, overlay_path=""):
        # Adjacent segments share their endpoint. Keep both outer endpoints
        # and count every interior joint once, in order along the cable.
        n = int(np.ceil(length / 0.05))
        sections = []
        for center, yaw in segments:
            forward = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
            offsets = np.linspace(-length / 2, length / 2, n + 1)
            section = np.asarray(center) + offsets[:, None] * forward
            sections.append(section[1:] if sections else section)
        self.points = np.concatenate(sections)
        # Arc distance follows the sections in order along the cable.
        arc = np.linspace(0, length * len(sections), len(self.points))
        self.edges = np.r_[0, (arc[:-1] + arc[1:]) / 2, arc[-1]]
        self.seen = np.zeros(len(self.points), dtype=bool)
        self.frames_checked = 0
        self.overlay_path = overlay_path

        x, y, z = camera.offset
        self.offset = np.array([y, -x, z])
        yaw, pitch, roll = camera.rotation
        self.mount = Rotation.from_euler("ZYX", [yaw, -pitch, roll])
        self.fov = camera.attributes.get("horizontal_fov", np.pi / 3)
        self.near = camera.attributes.get("near", 0.05)
        self.far = camera.attributes.get("far", 100)

    def project(self, shape, position, attitude):
        h, w = shape[:2]
        origin = position + attitude.apply(self.offset)
        # Bring world samples into the moving camera's forward/left/up frame.
        # Forward is depth. Image columns grow rightward and rows downward.
        forward, left, up = (attitude * self.mount).inv().apply(self.points - origin).T
        indexes = np.flatnonzero((forward >= self.near) & (forward <= self.far))
        focal = w / (2 * np.tan(self.fov / 2))
        u = (w - 1) / 2 - focal * left[indexes] / forward[indexes]
        v = (h - 1) / 2 - focal * up[indexes] / forward[indexes]
        pixels = np.rint(np.column_stack([u, v])).astype(int)
        inside = ((pixels >= 0) & (pixels < (w, h))).all(axis=1)
        return indexes[inside], pixels[inside]

    def observe(self, rgb, position, attitude):
        indexes, pixels = self.project(rgb.shape, position, attitude)
        u, v = pixels.T
        # Test just the 5x5 neighborhoods at projected samples, on original RGB pixels.
        h, w = rgb.shape[:2]
        offsets = np.arange(-2, 3)
        rows = np.clip(v[:, None, None] + offsets[None, :, None], 0, h - 1)
        cols = np.clip(u[:, None, None] + offsets[None, None, :], 0, w - 1)
        hits = np.zeros(len(indexes), dtype=bool)
        if len(indexes):
            patches = rgb[rows, cols].reshape(-1, 25, 3)
            hsv = cv2.cvtColor(patches, cv2.COLOR_RGB2HSV)
            hits = cv2.inRange(hsv, (8, 125, 45), (26, 255, 255)).any(axis=1)
            # Coverage is cumulative. Later frames may lose sight of a sample
            # after an earlier frame supplied the required color evidence.
            self.seen[indexes[hits]] = True
        if self.overlay_path and self.frames_checked == 0:
            overlay = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            for pixel, hit in zip(pixels, hits):
                cv2.circle(overlay, tuple(pixel), 4, (0, 240, 0) if hit else (0, 0, 255), 1)
            path = Path(self.overlay_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            if not cv2.imwrite(str(path), overlay):
                raise OSError(f"Could not write coverage overlay to {path}")
        self.frames_checked += 1

    def report(self, unpaired):
        # Each sample represents the arc up to the midpoints to its neighbors.
        # Thus the two endpoint samples each carry half a sample's length.
        changes = np.flatnonzero(np.diff(np.r_[False, ~self.seen, False]))
        gaps = self.edges[changes].reshape(-1, 2)
        lengths = gaps[:, 1] - gaps[:, 0]
        longest = gaps[lengths.argmax()].round(6).tolist() if len(gaps) else None
        return {
            "passed": bool(self.seen.all()),
            "percent": round(float(100 * np.diff(self.edges)[self.seen].sum() / self.edges[-1]), 6),
            "longestMissedMeters": round(float(lengths.max()), 6) if len(gaps) else 0.0,
            "longestMissedArc": longest,
            "seenSamples": int(self.seen.sum()),
            "totalSamples": len(self.seen),
            "framesChecked": self.frames_checked,
            "unpairedFrames": unpaired,
        }

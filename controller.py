"""Cable inspection using the forward RGB camera and planar vehicle odometry."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


CRUISE_SPEED = 0.14       # m/s along the cable
SEARCH_YAW_RATE = 0.20    # rad/s during an in-place search sweep
SEARCH_ADVANCE_SPEED = 0.20  # m/s between empty sweeps
SPEED_KP = 9.0            # newtons per m/s of forward speed error
HEADING_KP = 6.0          # differential newtons per radian of heading error
YAW_RATE_KD = 10.0         # differential newtons per rad/s of measured yaw rate
SLIP_SPEED = 0.01        # m/s of lateral drift commanding 45° of correction
MAX_SLIP_ANGLE = math.radians(5)
WAYPOINT_SPACING = 0.30   # metres along the camera-estimated centerline
WAYPOINT_RADIUS = 0.35    # metres from the hull center to advance to the next point
ACQUISITION_RANGE = 2.8   # prefer a nearby section during the first search sweep


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class CableView:
    # Points along the visible cable, in metres forward and left of the hull.
    points: np.ndarray
    ends_inside: tuple[bool, bool]


def find_cable(rgb, altitude):
    """Trace the largest orange component and project it onto the seabed."""
    image = cv2.resize(rgb, (320, 180), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, (8, 125, 45), (26, 255, 255))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count < 2:
        return None
    label = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    y, x = np.nonzero(labels == label)
    if len(x) < 30:
        return None

    # Slice along the long axis so a cable crossing sideways is traceable too.
    pixels = np.column_stack((x, y))
    axis = np.linalg.eigh(np.cov(pixels.T))[1][:, -1]
    along = pixels @ axis
    if np.ptp(along) < 12:
        return None
    bins = np.minimum(((along - along.min()) / np.ptp(along) * 24).astype(int), 23)
    slices = [pixels[bins == i] for i in np.unique(bins)]
    centers = np.array([part.mean(axis=0) for part in slices])

    def inside(tip):
        # A clipped cross section reaches an image edge, even if its center does not.
        return bool(np.all((tip > (3, 3)) & (tip < (316, 176))))

    component = labels == label
    # Walk the perimeter once. Each background-to-orange transition marks
    # one connected stretch of cable touching the frame.
    border = np.r_[component[0], component[1:, -1], component[-1, -2::-1], component[-2:0:-1, 0]]
    crossings = np.count_nonzero(border & ~np.roll(border, 1))
    # A bend may have its extreme pixel inside the image while both arms exit.
    ends_inside = (
        crossings < 2 and inside(np.vstack(slices[:2])),
        crossings < 2 and inside(np.vstack(slices[-2:])),
    )
    # Intrinsics below use the resized 320×180 image and a 60° horizontal FOV.
    focal = 160 / math.tan(math.radians(30))
    u, v = ((centers - (159.5, 89.5)) / focal).T
    tilt = math.radians(30)
    # Intersect each pixel ray with the cable plane at world Z = 0.04 m.
    # Add the camera's 0.56 m nose offset for hull-relative range. Pixel u
    # increases to the right, so a positive u gives a negative left coordinate.
    depth = (altitude - 0.04) / (math.sin(tilt) + v * math.cos(tilt))
    forward = 0.56 + depth * (math.cos(tilt) - v * math.sin(tilt))
    return CableView(np.column_stack((forward, -depth * u)), ends_inside)


class CableController:
    """Follow the camera-estimated cable with two reversible thrusters."""

    def __init__(self, cruise_speed=None):
        self.cruise_speed = CRUISE_SPEED if cruise_speed is None else cruise_speed
        if not math.isfinite(self.cruise_speed) or self.cruise_speed <= 0:
            raise ValueError("Follow speed must be finite and positive")
        self.state = "SEARCH"
        self.first_end = None
        self.endpoint = None
        self.confirmations = 0
        self.candidate = None
        self.sightings = 0
        self.last_frame = None
        # World-space waypoints survive changes in camera heading. The first
        # point is the current target and the last is where new views extend it.
        self.path = []
        self.direction = None
        self.last_heading = None
        self.sweep = 0.0
        self.search_origin = None
        self.searched_full_circle = False
        self.turn_heading = None
        self.braking = False
        self.braking_for_turn = False
        self.reverse_axis = False

    def update(self, rgb, position, heading, velocity, yaw_rate):
        """Return left and right newtons. Heading is CCW from world +X."""
        if self.state == "DONE":
            return 0.0, 0.0
        pos = np.array(position[:2], dtype=float)
        vel = np.array(velocity[:2], dtype=float)
        nose = np.array([math.cos(heading), math.sin(heading)])
        left = np.array([-nose[1], nose[0]])
        if self.last_heading is None:
            self.last_heading = heading
        delta = wrap(heading - self.last_heading)
        self.last_heading = heading

        if self.state == "TURN_AROUND":
            error = wrap(self.turn_heading - heading)
            if abs(error) < 0.15 and abs(yaw_rate) < 0.2:
                self.direction = -self.direction
                self._search()
            else:
                return self._thrust(0, error, nose, vel, yaw_rate)

        # Camera frames arrive asynchronously. Count distinct frames for confirmation.
        if self.state != "APPROACH_END" and rgb is not self.last_frame:
            self.last_frame = rgb
            view = find_cable(rgb, position[2])
            self.sightings = self.sightings + 1 if view is not None else 0
            if self.sightings >= 2:
                self._track(view, pos, nose, left)
            else:
                self.confirmations = 0

        if self.state in ("FOLLOW", "APPROACH_END"):
            while self.path and np.linalg.norm(self.path[0] - pos) < WAYPOINT_RADIUS:
                self.path.pop(0)
            if self.state == "APPROACH_END":
                # A visible tip can be across a bend. Finish its observed waypoints
                # before steering directly to the endpoint and braking there.
                if (self.braking or not self.path
                        or np.linalg.norm(self.path[0] - self.endpoint) < WAYPOINT_RADIUS
                        or np.linalg.norm(pos - self.endpoint) < WAYPOINT_RADIUS):
                    return self._approach_end(pos, heading, nose, vel, yaw_rate)
            if self.path:
                return self._follow_cable(pos, nose, vel, yaw_rate)
            self._search()

        # A full empty sweep is followed by a short advance and another sweep.
        if self.search_origin is not None:
            if np.linalg.norm(pos - self.search_origin) < 0.75:
                return self._thrust(SEARCH_ADVANCE_SPEED, wrap(self.turn_heading - heading),
                                    nose, vel, yaw_rate)
            self.search_origin = None
            self.sweep = 0.0
        self.sweep += delta
        if self.sweep >= 2 * math.pi:
            self.searched_full_circle = True
            self.search_origin = pos
            self.turn_heading = heading
        return self._thrust(0, 0, nose, vel, yaw_rate, target_yaw_rate=SEARCH_YAW_RATE)

    def _approach_end(self, pos, heading, nose, vel, yaw_rate):
        distance = np.linalg.norm(self.endpoint - pos)
        # Once braking starts, keep damping drift even if inertia carries the
        # hull back outside the braking radius. Check arrival once it settles.
        self.braking = self.braking or distance < 0.27
        if self.braking and np.linalg.norm(vel) > 0.035:
            return self._brake(heading, nose, vel, yaw_rate)
        self.braking = False
        if distance < 0.45 and np.linalg.norm(vel) <= 0.035:
            if abs(yaw_rate) > 0.12:
                return self._thrust(0, 0, nose, vel, yaw_rate)
            if self.first_end is not None:
                self.state = "DONE"
                return 0.0, 0.0
            self.first_end = self.endpoint
            self.turn_heading = math.atan2(-self.direction[1], -self.direction[0])
            self.state = "TURN_AROUND"
            return self._thrust(0, wrap(self.turn_heading - heading), nose, vel, yaw_rate)
        return self._drive_to_point(self.endpoint, pos, nose, vel, yaw_rate, stop=True)

    def _search(self):
        self.reverse_axis = False
        self.state = "SEARCH"
        # Keep the leg's travel direction when reacquiring a clipped cable.
        self.candidate = None
        self.path.clear()
        self.sightings = self.confirmations = 0
        self.sweep = 0.0
        self.search_origin = None
        self.searched_full_circle = False

    def _track(self, view, pos, nose, left):
        points = pos + view.points @ np.stack((nose, left))
        direction = self.direction if self.direction is not None else nose
        # The image's principal axis can flip sign between frames. Order the
        # points along this leg so the last point is always the candidate tip.
        reverse = (points[-1] - points[0]) @ direction < 0
        if reverse:
            points = points[::-1]
        # Extend only where this image overlaps the previously seen cable.
        if self.path:
            distances = np.linalg.norm(points - self.path[-1], axis=1)
            nearest = distances.argmin()
            if distances[nearest] > 0.65:
                self.confirmations = 0
                return
        else:
            distances = np.linalg.norm(points - pos, axis=1)
            nearest = distances.argmin()
            if (self.state == "SEARCH" and not self.searched_full_circle
                    and distances[nearest] > ACQUISITION_RANGE):
                return
            self.path.append(points[nearest])
            tangent = points[-1] - points[0]
            self.direction = tangent / max(np.linalg.norm(tangent), 1e-6)
        self.state = "FOLLOW"
        for point in points[nearest:]:
            # Overlapping frames can end behind the last accepted point. Only
            # extend in the local direction of travel, even as the hull turns.
            span = point - self.path[-1]
            length = np.linalg.norm(span)
            if length > WAYPOINT_SPACING and span @ self.direction > 0:
                self.path.append(point)
                self.direction = span / length

        tip = points[-1]
        # Confirm a tip in successive views. On the return leg the first tip
        # can reappear in frame before the other end comes into view.
        if (view.ends_inside[0 if reverse else 1] and np.linalg.norm(tip - pos) < 3.5
                and (self.first_end is None or np.linalg.norm(tip - self.first_end) > 1.3)):
            same = self.candidate is not None and np.linalg.norm(tip - self.candidate) < 0.25
            self.confirmations = self.confirmations + 1 if same else 1
            self.candidate = tip
            if self.confirmations >= 3:
                self.endpoint = tip
                self.state = "APPROACH_END"
        else:
            self.confirmations = 0

    def _drive_to_point(self, target, pos, nose, vel, yaw_rate, stop=False):
        """Approach an endpoint or an isolated waypoint with no usable cable tangent."""
        offset = target - pos
        distance = np.linalg.norm(offset)
        unit = offset / max(distance, 1e-6)
        speed = min(self.cruise_speed, (0.65 if stop else 0.95) * distance)
        heading = math.atan2(nose[1], nose[0])
        # Turning the drag-free hull cannot redirect its existing momentum.
        # Brake before reversing course when most of our speed is across or away
        # from the waypoint. Smaller errors can be corrected while cruising.
        drift = np.linalg.norm(vel)
        if drift > 0.12 and vel @ unit < drift * math.cos(math.radians(70)):
            self.braking_for_turn = True
        if self.braking_for_turn and drift > 0.045:
            return self._brake(heading, nose, vel, yaw_rate)
        self.braking_for_turn = False
        # A hull facing the waypoint can still be sliding past it. Steer into
        # the drift and project the desired ground velocity onto the thrust axis.
        lateral = unit[0] * vel[1] - unit[1] * vel[0]
        correction = np.clip(math.atan2(lateral, SLIP_SPEED), -MAX_SLIP_ANGLE, MAX_SLIP_ANGLE)
        error = wrap(math.atan2(unit[1], unit[0]) - correction - heading)
        alignment = max(0.0, math.cos(error)) ** 2
        return self._thrust(speed * (unit @ nose) * alignment, error, nose, vel, yaw_rate)

    def _brake(self, heading, nose, vel, yaw_rate):
        brake_angle = math.atan2(vel[1], vel[0])
        if vel @ nose < 0:
            brake_angle += math.pi
        return self._thrust(0, wrap(brake_angle - heading), nose, vel, yaw_rate)

    @staticmethod
    def _thrust(speed, heading_error, nose, vel, yaw_rate, target_yaw_rate=0.0):
        # Pointing at a waypoint targets zero yaw rate. A search sweep targets a steady turn.
        common = np.clip(SPEED_KP * (speed - nose @ vel), -4, 4)
        rate_error = target_yaw_rate - yaw_rate
        turn = np.clip(HEADING_KP * heading_error + YAW_RATE_KD * rate_error, -3, 3)
        # Both thrusters point along +X. Their summed force acts along the hull.
        # Increasing right thrust relative to left gives counterclockwise yaw.
        return float(common - turn), float(common + turn)


    def _follow_heading(self, velocity_error, tangent, normal):
        along = velocity_error @ tangent
        across = velocity_error @ normal
        # A nearly sideways correction has two equally good thrust axes. Hold
        # the last choice until there is a meaningful forward/backward error.
        band = min(0.04, self.cruise_speed / 3)  # m/s, including at slower cruise settings
        if along < -band:
            self.reverse_axis = True
        elif along > band:
            self.reverse_axis = False
        sign = -1 if self.reverse_axis else 1
        # Small velocity errors should only request small changes in heading.
        offset = math.atan2(sign * across, band + max(sign * along, 0))
        return math.atan2(tangent[1], tangent[0]) + offset

    def _follow_cable(self, pos, nose, vel, yaw_rate):
        target = self.path[0]
        if len(self.path) < 2:
            return self._drive_to_point(target, pos, nose, vel, yaw_rate)
        segment = self.path[1] - target
        length = np.linalg.norm(segment)
        if length < 1e-6:
            return self._drive_to_point(target, pos, nose, vel, yaw_rate)
        tangent = segment / length
        normal = np.array([-tangent[1], tangent[0]])
        # Positive cross-track error places the hull left of the observed
        # cable, so the desired ground velocity needs a rightward component.
        cross_track = (pos - target) @ normal
        # Send the hull along the cable and back toward its local centerline.
        desired = self.cruise_speed * tangent - 0.4 * cross_track * normal
        desired *= self.cruise_speed / np.linalg.norm(desired)
        velocity_error = desired - vel
        heading_target = self._follow_heading(velocity_error, tangent, normal)
        heading_error = wrap(heading_target - math.atan2(nose[1], nose[0]))
        # _thrust projects actual velocity onto the nose and applies the existing thrust limits.
        return self._thrust(desired @ nose, heading_error, nose, vel, yaw_rate)

model scenic.simulators.gazebo.model
from cable import cable_model_file

# The seabed in inspection.sdf is centered at the origin and measures 20 × 16 m.
param auvX = Range(-10, 10)
param auvY = Range(-8, 8)
param auvYaw = Range(-180 deg, 180 deg)
param cableStartY = Range(-0.4, 0.4)
param cableStartYaw = Range(-100 deg, -80 deg)
param cableBend = Options([-1, 1]) * Range(45 deg, 65 deg)
param cablePeakFraction = Range(0.25, 0.75)
param preview = 0
param camera = 1
param saveFrame = 0
param autonomous = 0
param followSpeed = None
param missionTime = 240
param verifyCoverage = globalParameters.autonomous
param stopOnFullCoverage = 0
param coverageOverlay = ""

# Both camera classes expose the same RGB array to InspectCable. Only the
# verifier also receives the sampled cable geometry and timestamped hull poses.
cameraClass = RGBSensor
if globalParameters.verifyCoverage:
    from verifier import InspectionCamera
    cameraClass = InspectionCamera
    if not globalParameters.camera:
        raise ValueError("Cable coverage verification requires the front RGB camera")

monitor VerifyCable(segments, length):
    sensor = ego.sensors["front_rgb"]
    while True:
        report = sensor.coverage_report(segments, length, globalParameters.coverageOverlay)
        if globalParameters.stopOnFullCoverage and report["passed"]:
            terminate
        wait

if globalParameters.autonomous:
    from controller import CableController, wrap
    from thrusters import SetThrust
    simulator GazeboSimulator(timestep=0.1)

behavior InspectCable():
    # A fresh pilot keeps its search direction, waypoint queue and endpoint
    # history for exactly one trial, including the return leg.
    pilot = CableController(cruise_speed=globalParameters.followSpeed)
    dt = simulation().timestep
    previousPosition, previousYaw = self.position, self.yaw
    while True:
        # The paused Gazebo server can report zero twist even for a moving hull.
        # Consecutive poses are exactly one controller timestep apart after take.
        velocity = (self.position - previousPosition) / dt
        yawRate = wrap(self.yaw - previousYaw) / dt
        previousPosition, previousYaw = self.position, self.yaw
        # Scenic yaw is zero along +Y. The controller measures heading from +X.
        left, right = pilot.update(self.observations["front_rgb"], self.position,
            self.yaw + 90 deg, velocity, yawRate)
        if self.inspectionState != pilot.state:
            print(f"Inspection {pilot.state} at {self.position}", flush=True)
            if pilot.state in ("TURN_AROUND", "DONE"):
                self.inspectionEnds += (tuple(map(float, pilot.endpoint)),)
        self.inspectionState = pilot.state
        take SetThrust(left, right)
        if pilot.state == "DONE":
            terminate

class InspectionAUV(GazeboObject):
    inspectionState: "SEARCH"
    inspectionEnds: ()

if globalParameters.autonomous and not globalParameters.camera:
    raise ValueError("Autonomous inspection requires the front RGB camera")

auvSensors = {}
if globalParameters.camera:
    auvSensors["front_rgb"] = cameraClass(
        offset=(0, 0.56, 0), rotation=(0, -30 deg, 0),
        width=1280, height=720,
        attributes={"output_topic": "/auv/camera/image", "far": 15}
    )

ego = new InspectionAUV at (globalParameters.auvX, globalParameters.auvY, 1),
    with name "auv",
    with description_file localPath("auv.sdf"),
    with gazebo_pose_world "cable_inspection",
    with yaw globalParameters.auvYaw,
    with length 1,
    with width 0.48,
    with height 0.3,
    with sensors auvSensors,
    with behavior (InspectCable() if globalParameters.autonomous else None)

segmentCount = 20
segmentLength = 0.5  # Matches the straight section in cable_segment.sdf.

class InspectionCable(GazeboObject):
    sectionPoses: ()
    description_file: cable_model_file(self.sectionPoses)
    allowCollisions: True

# Vary the heading smoothly along the cable. Adjacent segments share an endpoint.
# The section centers and yaws feed both the Gazebo model and the coverage
# monitor, so their centerlines agree even when the bend moves along the cable.
sections = []
start = Vector(-4, globalParameters.cableStartY, 0.04)
peak = globalParameters.cablePeakFraction
for index in range(segmentCount):
    along = index / segmentCount
    # At the sampled peak, phase = 1/2: the sideways component of the
    # heading switches sign.
    phase = along * (1 - peak) / (along * (1 - peak) + (1 - along) * peak)
    bend = globalParameters.cableBend * sin(360 deg * phase)
    yaw = globalParameters.cableStartYaw + bend
    span = Vector(0, segmentLength, 0).rotatedBy(yaw)
    sections.append((start + span / 2, yaw))
    start = start + span

# Section coordinates are in the world frame. Scenic yaw -90° is Gazebo yaw zero.
cable = new InspectionCable at (0, 0, 0), with yaw -90 deg,
    with name "cable", with sectionPoses tuple(sections)

# Scenic reads the simulator's object state before evaluating these records.
if globalParameters.verifyCoverage:
    require monitor VerifyCable(cable.sectionPoses, segmentLength)
    # Drain once more at termination, including placement runs ending at step zero.
    record final ego.sensors["front_rgb"].coverage_report(cable.sectionPoses, segmentLength, globalParameters.coverageOverlay) as cableCoverage
record initial ego.position as placedPosition
record initial ego.yaw as placedYaw
record initial cable.sectionPoses as cablePoses
if globalParameters.camera:
    record initial ego.observations["front_rgb"].shape as imageShape
    if globalParameters.saveFrame and not globalParameters.preview:
        record ego.observations["front_rgb"] to "front_rgb_{step}.png"

# Bound autonomous runs so missed cables and endpoints are observable outcomes.
if globalParameters.autonomous:
    record final ego.inspectionState as inspectionState
    record final ego.inspectionEnds as reachedEnds
    record final (ego.inspectionState == "DONE") as inspectionCompleted
    terminate after globalParameters.missionTime seconds
else:
    terminate when globalParameters.preview == 0

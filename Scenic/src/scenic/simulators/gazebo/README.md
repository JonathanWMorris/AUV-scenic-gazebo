# Scenic-Gazebo Interface
This is the code for the Scenic-Gazebo interface.

## Requirements and Installation

The AUV cable-inspection example runs this interface on Ubuntu 26.04 ARM64
with ROS 2 Lyrical and Gazebo Jetty 10.5.0. Its launcher sources the ROS
environment before starting Scenic with uv so Python can import the ROS and
Gazebo Transport bindings.

The original simulator setup used the following versions and packages.

- Gazebo Harmonic
- ROS 2 Jazzy
### ROS Packages
- ros-gz
- simulation-interfaces
- ros2launch
- libsdformat14
- python3-sdformat14

## Instructions
This interface requires a running Gazebo simulation with the /gzserver endpoint up, which is launched with a ROS launch file. combined_launch.py is provided as a simple example of one. To use the interface, run:
- ros2 launch combined_launch.py
- scenic *some_scenario.scenic* -S

The interface can spawn, delete, get object states, and pause, unpause, and reset the simulation. Any robot-specific code isn't included.

## Simulation time

`GazeboSimulator(timestep=0.2)` advances 0.2 simulated seconds per Scenic
step. The adapter reads `max_step_size` from the running world's SDF when
setting up each trial. With a 0.001 s physics step, it sends a goal of 200
iterations to the ROS action `/gzserver/simulate_steps`. Gazebo returns to
pause before Scenic reads object state and chooses the next action. For
fractional ratios, the adapter rounds each cumulative time boundary to the
nearest physics tick.

Automatic discovery uses `gz service` and Gazebo Msgs on the server's
Gazebo Transport partition. For a ROS-only connection or a partition with
multiple worlds, set `physics_timestep` to the server world's
`max_step_size` in seconds. Keep that physics setting fixed during the trial.
Camera startup can advance the world separately to obtain a first image,
including when a scenario spawns a camera during a run. If Gazebo times out
confirming play or pause, Scenic reissues the same state request within a
30-second window. Camera startup also allows 30 seconds for all first frames.

If ROS intermittently reports an identity pose for a moving object, set its
`gazebo_pose_world` to the Gazebo world name. On those reads the adapter uses
the world's `pose/info` broadcast from SceneBroadcaster. It waits for a fresh
message at or after the ROS state timestamp. A world SDF snapshot supplies
the top-level model pose if the broadcast is unavailable or the name is ambiguous.

## RGB cameras

Enable Gazebo's Sensors system in the world and launch it with rendering support.
Declare a camera on a model that Scenic spawns from an SDF file.

```scenic
model scenic.simulators.gazebo.model

ego = new GazeboObject at (0, 0, 1),
    with name "vehicle",
    with description_file localPath("vehicle.sdf"),
    with sensors {
        "front_rgb": RGBSensor(offset=(0, 0.5, 0.2), rotation=(0, -15 deg, 0),
                               width=320, height=240)
    }

record ego.observations["front_rgb"] to "frame_{step}.png"
```

The offset is in metres from the model origin, with Scenic's local +Y forward
and +Z up. The rotation is (yaw, pitch, roll) in radians. The backend mounts
the camera on the model's canonical link or its first direct link by default.
Set `attributes={"link": "mast"}` to choose a direct link by name. The camera
moves with that link. A generated camera uses Gazebo Transport and requires
the Gazebo Transport and Gazebo Msgs Python bindings for the running release.
`attributes["output_topic"]` can set a Gazebo topic for external viewers.

To read a camera already configured in Gazebo, declare
`RGBSensor(attributes={"topic": "/camera/image"})` and make its
`sensor_msgs/msg/Image` stream available on ROS 2. A one-way
`ros_gz_bridge` can publish it from Gazebo Transport. The SDF controls the
existing camera's settings.

Scenic receives the latest available frame as a (height, width, 3) array of
8-bit RGB pixels. Camera-enabled runs allow Gazebo to render the first image
before Scenic's initial observation.

## Notes
- python3-sdformat14 is a system package, to use it in a venv add include-system-site-packages = true to your venv config file

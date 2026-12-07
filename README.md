# AUV cable inspection in Scenic and Gazebo

## Set up the environment

Dependencies:
- Ubuntu 26.04 ARM64
- ROS 2 Lyrical
- Gazebo Jetty
- Python 3.14

### Steps
1. Enable the ROS 2 apt repository using the locale and **Enable
 required repositories** steps in the [ROS 2 Lyrical Ubuntu
 installation
 guide](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html).

Install the ROS desktop, Gazebo integration, and simulation services.

   ```bash
   sudo apt update
   sudo apt install git ros-lyrical-desktop ros-lyrical-ros-gz ros-lyrical-simulation-interfaces
   source /opt/ros/lyrical/setup.bash
   ```

2. Install `uv`. [uv installation guide](https://docs.astral.sh/uv/getting-started/installation/)

3. Clone the repo and install VerifAI submodule.

   ```bash
   git clone --recurse-submodules https://github.com/JonathanWMorris/AUV-scenic-gazebo.git
   cd AUV-scenic-gazebo
   ```

   If you already cloned the repository, run `git submodule update --init --recursive` from its root.


4. From the repository root, create the environment and install the
   two local packages. Using Ubuntu’s Python with system site packages
   keeps the compiled ROS bindings available. The launchers select
   this environment automatically.


   ```bash
   source /opt/ros/lyrical/setup.bash
   uv venv --python /usr/bin/python3 --system-site-packages .venv
   uv pip install --python .venv/bin/python -e ./Scenic -e ./VerifAI
   ```

   `Scenic/` contains the modified Gazebo interface, based on commit `8dba94d` of the `Gazebo-Interface` fork. `VerifAI/` is pinned to commit `bf0494d` on `dfremont-v3`. The editable installs use the source in this checkout. [Scenic fork](https://github.com/lxu03/Scenic/tree/8dba94d8989ec8545f7c9db4c14149bf3377abed) · [VerifAI revision](https://github.com/BerkeleyLearnVerify/VerifAI/tree/bf0494d87652b60afa2c20d991c2d051897876ed)

## run.sh

To watch the AUV search for and follow the cable, run

```bash
./run.sh --gui --auto --seed 216
```

`--gui` opens Gazebo’s world view. `--auto` enables the
controller. Omit `--gui` for a camera-only run, or omit `--seed` for a
fresh layout. The default mission limit is 240 simulated seconds. The
final `cableCoverage` record reports the verdict, percentage, and
longest missed stretch.

On a machine without an X display, camera-only runs automatically use
software rendering.
To select it explicitly, run `./run.sh --software --auto --seed 216`.

## Run VerifAI trials

For a small experiment on one Gazebo server, run

```bash
./run.sh --falsify --trials 2 --seed 216 --mission-time 240 --follow-speed 0.10
```

VerifAI runs the controller on two sampled layouts. Each trial stops
after the pipe is fully inspected, controller completion, or the
simulated time limit. Any completed trial with missed samples is a
counterexample. The launcher prints the batch directory under
`results/`. Open `trials.csv` for the sampled parameters, coverage,
and verdict per trial. `counterexamples.csv` and `passes.csv` contain
VerifAI’s result tables.


## Run batches with run_parallel.py

For ten trials split across two independent Gazebo servers, run

```bash
./run_parallel.py --workers 2 --trials-per-worker 5 --seed 233
```

`--workers` sets the number of seeded batches. `--trials-per-worker` sets how many layouts each batch samples. In this example the batches use seeds 233 and 234. Each worker launches its own Gazebo server and ROS domain. The launcher limits concurrency to the logical CPUs available to the process. Lower `--workers` for a smaller experiment. Use `--mission-time` for a time limit in simulated seconds and `--follow-speed` for speed in metres per second.

With no arguments, `./run_parallel.py` requests **35 batches × 5 trials = 175 trials**, starting at seed 233 with a follow speed of 0.10 m/s. Use `./run_parallel.py --help` to see all options.

The launcher prints a `results/parallel-…/` directory. Its outputs include

| File | Data |
| --- | --- |
| `summary.txt` | Completed trial count, distinct layouts, and the pass rate for a complete run. |
| `trials.csv` | One row per collected trial. The `duplicateOf` column identifies repeated layouts. |
| `trials.partial.csv` | Available rows if a worker failed or the experiment was interrupted. The summary identifies the affected worker. |
| `pass-fail-layouts.png` | Cable shapes and AUV spawn arrows overlaid by verdict, generated when at least one row was collected. |
| `worker-*/run.log` | Simulator output and trial progress for an individual batch. |

## Code

- [setup_scene.scenic](setup_scene.scenic) samples the layout, attaches the RGB sensor, and connects the controller and coverage monitor.
- [inspection.sdf](inspection.sdf) defines the world, [auv.sdf](auv.sdf) defines the vehicle, and [cable.py](cable.py) builds the cable from its sampled segments.
- [controller.py](controller.py) interprets the camera image and selects thrust. [verifier.py](verifier.py) independently measures cable coverage.
- [falsify.py](falsify.py) connects the Scenic sampler to VerifAI and writes trial results.
- The [Scenic–Gazebo interface documentation](Scenic/src/scenic/simulators/gazebo/README.md#rgb-cameras) describes how to attach an RGB camera to another model.

# Getting started

## Docker

If you would rather not install any of this on your own machine:

```bash
docker build -t ramp-autonomy .
docker run --rm -it ramp-autonomy
```

That builds the workspace and launches the sharp-ramp world headless. The build pulls ROS 2 Jazzy, Gazebo Harmonic and Nav2, takes a while
the first time, and produces a 3.4 GB image. Dependencies are resolved by `rosdep` from the eight `package.xml` files rather than listed in
the Dockerfile, so the image cannot drift from what the workspace actually declares.

Any launch argument from the table below works as a command:

```bash
docker run --rm -it ramp-autonomy ros2 launch ramp_autonomy_bringup ramp_autonomy_bringup.launch.py \
    world:=construction_site payload_mass:=100.0 headless:=true
```

The validation suite is in the image at `/ws/validation`, so a recorded run can be reproduced inside it.

**Headless only, out of the box.** Anything that opens a window - the Gazebo GUI, or `rviz:=true` - needs a GPU and an X socket from the host,
which is a host-specific problem this image does not try to solve:

```bash
xhost +local:docker
docker run --rm -it --gpus all -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix ramp-autonomy \
    ros2 launch ramp_autonomy_bringup ramp_autonomy_bringup.launch.py world:=sharp
```

The nine Fuel models the construction site needs are baked into the image, so the first launch does not stall for a download that looks like
a hang.

### Does the container cost real-time factor?

No, measurably. [#14](https://github.com/skunal3318/Ramp-Autonomy/issues/14) asked for this to be measured rather than assumed, since a
container that quietly made reproduction harder would be worse than none. `validation/container_rtf.py` launches the stack, waits for the
managed nodes, and samples sim time against real time; run it either side to compare.

Three runs each on `construction_site`, same machine, same session:

| | native | container |
|---|---|---|
| mean | 0.9659 | 0.9632 |
| range | 0.9410 - 0.9786 | 0.9542 - 0.9698 |

The difference in means is -0.0027 against a run-to-run standard deviation of 0.0146, so there is no container penalty to find. On `sharp`
both sit at about 0.997.

The three native `construction_site` readings straddled the hard 0.95 floor. In a later headless study on mains power, both `construction_site`
and `sharp` cleared it in all ten runs on each world. That follow-up did not repeat the container comparison. See the
[repeat-run measurements](../validation/phase8/rtf_variance/README.md) for the ranges and [#36](https://github.com/skunal3318/Ramp-Autonomy/issues/36)
for the original comparison. A single low reading is not enough to judge what your machine sustains.

## Requirements

Only needed if you are not using Docker.

ROS2 Jazzy, Gazebo gz-sim 8, and Nav2 (`nav2_controller`, `nav2_lifecycle_manager`, `nav2_velocity_smoother`, `robot_localization`). The MPPI
critic plugins in `ramp_autonomy_critics` additionally need `libxtensor-dev`.

### Python packages

The validation and analysis scripts import five third-party packages directly. All five are packaged for Ubuntu 24.04, and on a normal
ROS 2 Jazzy install only `python3-pandas` is actually missing:

```bash
sudo apt install python3-numpy python3-yaml python3-scipy python3-pandas python3-matplotlib
```

`numpy` and `pyyaml` are needed to **run** the suite. `scipy`, `pandas` and `matplotlib` are needed only to **analyse** its output, so if
you just want to watch the robot drive you can skip the last three.

`requirements.txt` lists the same five with version floors, for anyone who would rather use pip. Two things are worth knowing before you do:

- **Do not create a plain virtualenv.** 65 of these scripts import `rclpy`, and a venv made without `--system-site-packages` cannot see the
  ROS 2 Python packages at all, which turns a missing-package problem into a broken-ROS one:

  ```
  $ python -m venv venv && source venv/bin/activate
  $ python -c "import rclpy"
  ModuleNotFoundError: No module named 'yaml'
  ```

  If you want a venv, it needs `python -m venv --system-site-packages venv`.

- **Do not pin numpy.** Jazzy on Ubuntu 24.04 ships `python3-numpy` 1.26.4 and `rclpy`'s compiled extensions are built against that ABI.
  Installing `numpy` 2.x over the top is a known way to break `rclpy`. `requirements.txt` expresses a floor rather than a pin for exactly
  this reason.

## Build

```bash
cd ramp_autonomy_ws
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
# unloaded run, sharp-transition ramp world
ros2 launch ramp_autonomy_bringup ramp_autonomy_bringup.launch.py world:=sharp

# loaded run, payload offset 0.1 m forward, curved-transition world
ros2 launch ramp_autonomy_bringup ramp_autonomy_bringup.launch.py \
    world:=curved payload_mass:=100.0 payload_cg_offset:=0.1

# the realistic construction site (the primary test environment since phase 8)
ros2 launch ramp_autonomy_bringup ramp_autonomy_bringup.launch.py world:=construction_site payload_mass:=100.0
```

Watch `/ramp_state`, `/stability_margin`, and `/wheel_slip` with `ros2 topic echo` to see the state machine react as the robot crosses a
ramp.

If the Gazebo GUI client crashes on your setup (a `libpthread.so.0: undefined symbol: __libc_pthread_init` symbol clash from a snap-packaged GTK
library on `LD_LIBRARY_PATH` is the specific case this project hit), add `headless:=true`. Physics, sensors, and every topic/bridge work
identically either way - you just don't get a 3D view. `visualization/run_live_gui.sh` wraps the environment fix (`unset GTK_PATH
GTK_EXE_PREFIX`) that resolves it when the GUI is needed.

### Watch the stack in RViz

From the sourced workspace, start RViz on a machine with a graphical session:

```bash
ros2 launch ramp_autonomy_bringup ramp_autonomy_bringup.launch.py world:=sharp headless:=true rviz:=true
```

`headless:=true` hides only the Gazebo client; RViz still opens. The view uses the `odom` frame and shows the robot model, TF tree,
and both LiDARs. The orange `/scan` is rolled 90° for ramp profiling, so its scan plane is vertical with respect to the robot.
The cyan `/scan_360` is the level-mounted obstacle scan.

The green arrows are recent poses from `/odometry/filtered`, not a planned route. During a `FollowPath` goal, the magenta line shows the
portion of the requested path that MPPI is currently using (`/transformed_global_plan`). It is not a global planner output. RViz and MPPI
plan visualization are both off unless you opt in.

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `world` | `sharp` | `sharp`, `curved`, or `construction_site` |
| `payload_mass` | `0.0` | kg added to the robot; `0.0` renders no payload |
| `payload_cg_offset` | `0.0` | forward/back offset of the payload's center of gravity, metres |
| `detachable_payload` | `false` | `true` spawns the payload as a separate model held by a fixed joint, released at the delivery pad |
| `cargo_mode` | `secured` | `loose` makes the payload a free rigid body from spawn - a demo mode, never used by any validated test; see `results.md` |
| `spawn_x`/`spawn_y`/`spawn_z` | `1.0`/`0.0`/`0.23` | robot spawn pose |
| `headless` | `false` | `true` runs the Gazebo server only, no GUI |
| `rviz` | `false` | `true` opens the live RViz view and enables MPPI plan visualization; independent of `headless` |

## Running the validation suite

The scripts that produced the numbers in `results.md` live under `validation/phase8/`. They resolve the workspace root from the `RAMP_WS`
environment variable, so export it once before running any of them:

```bash
export RAMP_WS=/path/to/ramp_autonomy_ws
```

A script run without `RAMP_WS` set exits immediately with a message rather than silently reading the wrong path.

Each session's own `README.md` in that tree documents its exact invocation; `validation/phase8/harness/harness_guard.py` is the shared clean-host guard (process cleanup, a pre-run real-time-factor
check, a health monitor during the run) every guarded script calls before and after driving the robot - see `validation-methodology.md` for why.

A representative example, the ground-truth-gated construction-site round trip:

```bash
cd validation/phase8/construction_site_descent
python3 arc_turn_followpath_test_ekf.py <out.csv>
```

### If the guard refuses to start

`harness_guard.py` enforces a hard real-time-factor floor of 0.95 before any guarded trial. Ten runs per world on a 12-core laptop with an
RTX 3050, headless on mains, full stack, each run a fresh launch with the host cleaned before and after:

| world | median RTF | range over 10 runs | against the 0.95 floor |
|---|---|---|---|
| `sharp` | **0.9987** | 0.9975-0.9993 | clears, 10 of 10 |
| `construction_site` | **0.9755** | 0.9691-0.9818 | clears, 10 of 10 |

**Measure before you conclude anything.** An earlier version of this section said the construction site misses the floor, on the strength of a
single reading of 0.9428. That reading did not recur in any of ten runs. If you see an abort like

```
!! HARNESS GUARD FAILED - DO NOT RUN THE TRIAL
!! real-time factor 0.94 < 0.95 (simulator cannot keep real time)
```

take it seriously but repeat it, because one low reading is not evidence that your machine is too slow. `HG_LOW_RTF` will not get you past it,
because it relaxes a different, in-run check. `headless:=true` helps but is not enough on its own.

The most common real cause is something else still running. The guard refuses to launch on a host that already has a simulator on it, including
one inside a container, so read what it prints rather than only its exit status.

An earlier version of this section blamed "this project's own nodes" for the deficit. That was measured and is wrong: removing all four Nav2
nodes recovers 0.0031, MPPI optimizing costs about 0.001, and the ground-truth poller costs about 0.0003. The construction site itself is the
difference, and the cost appears only once something processes the scene - `ramp_classifier_node` costs 0.0183 there against 0.0035 on
`sharp`. `known-limitations.md` has the full working. Check you are on mains power before anything else, since the same machine on battery runs the
full stack at about half the real-time factor. Share your readings in the [RTF reporting thread](https://github.com/skunal3318/Ramp-Autonomy/issues/1),
including whether you ran headless or with the GUI and whether the machine was on mains power.

### A note on the recorded data

This repository tracks the harness, the analysis code and the written-up results, but not the several GB of raw per-run output the suite
produces (rosbags, per-topic CSV/JSON traces, node logs, screen recordings). All of it is regenerated by re-running the scripts above. The
round-trip videos referenced from the README are attached to the GitHub release instead of committed.

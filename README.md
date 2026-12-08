# Autonav stack for STEVE

This repository contains Project Manas's autonomous navigation stack for the
STEVE robot, developed at Manipal Institute of Technology for IGVC 2025. The
original ROS 1 Noetic workspace is under [`src/`](src/). A scoped ROS 2 Jazzy
port of the mapping pipeline and IGVC simulation is under
[`ros2_ws/`](ros2_ws/).

![STEVE robot](images/steve.jpg)

## What is in this repository

| Path | Contents |
| --- | --- |
| [`src/`](src/) | ROS 1 competition packages and linked sensor, robot, and simulation submodules. |
| [`ros2_ws/src/sparse_mapper/`](ros2_ws/src/sparse_mapper/) | ROS 2 occupancy mapper, cloud transform, observation sync, lane filter, and launch files. |
| [`ros2_ws/src/igvc_sim_jazzy/`](ros2_ws/src/igvc_sim_jazzy/) | Gazebo Harmonic assets, bridge, and launch for the adapted IGVC course. |
| [`ros2_ws/src/nav2_local_baselines/`](ros2_ws/src/nav2_local_baselines/) | Nav2 obstacle and voxel layer configurations and diagnostic mission runners. |
| [`ros2_ws/scripts/`](ros2_ws/scripts/) | Build, launch, and smoke-check scripts. |

The ROS 2 work covers the mapper and a simulation path. It does not port the
complete ROS 1 competition stack or its real-robot drivers. Nav2 route runs in
this workspace are engineering pilots; they are not a validated, matched
performance comparison.

## Get the source

Clone the ROS 2 branch with its submodules:

```bash
git clone --branch ros2 --recurse-submodules https://github.com/W-OK-E/autonav-ws.git
cd autonav-ws
```

If you already cloned the repository, fetch the simulation and robot assets
used by the ROS 2 asset generator:

```bash
git submodule update --init --recursive src/IGVC_sim src/robot_description
```

Other submodules under `src/` belong to the legacy ROS 1 stack.

## ROS 2 Jazzy quick start

The static checks need Python 3 and a C++17 compiler. They do not require a
running ROS installation:

```bash
bash ros2_ws/scripts/test_static.sh
```

The live simulation requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic,
`ros_gz`, `colcon`, `rclcpp`, `rclpy`, `nav_msgs`, `sensor_msgs`, `std_msgs`,
`cv_bridge`, OpenCV, and NumPy. The virtual environment setup also needs
`python3-venv` and pip support. From the repository root, set up the camera
filter's Python environment and launch the default mapper condition:

```bash
bash ros2_ws/scripts/setup_venv.sh
IGVC_VENV=ros2_ws/.venv bash ros2_ws/scripts/run_sim.sh
```

In another terminal, check the live Gazebo-to-ROS topic contract:

```bash
bash ros2_ws/scripts/check_sim.sh
```

The simulator launches headless and generates its adapted course assets under
`ros2_ws/generated/`. For a camera frame and mask inspection, run
`IGVC_VENV=ros2_ws/.venv bash ros2_ws/scripts/check_scene.sh` in another
terminal after the simulator starts. The default renderer is Ogre 1 with
software rendering; `IGVC_RENDER_ENGINE=ogre2` and
`IGVC_SOFTWARE_RENDERING=0` are available for a working graphics driver.
The generated course uses adapted obstacle and robot geometry, so comparisons
must identify it as an adapted simulation model.

## Legacy ROS 1 workspace

The original stack targets Ubuntu 20.04 and ROS Noetic. After checking out the
legacy `master` branch and initializing its submodules, build it with
`catkin_make` and source `devel/setup.bash`. The launch files are under
[`src/launcher/launch/`](src/launcher/launch/); package-specific notes are in
the corresponding `src/*/README.md` files.

## Research status

The manuscript revision and ROS 2 evaluation protocol are in progress. The
existing Nav2 route pilots diagnose launch, sensor, and navigation behavior;
they do not establish mapping accuracy, navigation superiority, or robot
performance. The project does not plan to evaluate the stack on KITTI or other
external datasets. Any reported comparison should be traceable to its exact
code revision, input conditions, and retained run records.

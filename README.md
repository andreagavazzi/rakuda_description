# rakuda_description

`rakuda_description` provides the full robot model and visualization assets for the **Rakuda** humanoid research platform.  
It contains the URDF/Xacro definitions, kinematic tree, inertial parameters and meshes needed to load the robot in ROS 2 tools such as `robot_state_publisher`, `joint_state_publisher(_gui)`, RViz2 and simulation environments.

The package is designed as the single source of truth for the mechanical structure of Rakuda, supporting dual 6-DOF arms, torso, head and sensor mounts, and is meant to be reused by control, perception and simulation packages across the project.


<img src="rviz.png" alt="Rakuda in RViz" height="300">

---

## Features

- Full URDF/Xacro model for the Rakuda humanoid research platform
- Dual 6-DOF arm kinematic chains with torso, neck and head links
- Visual meshes for RViz2 and simplified collision meshes for simulation
- Ready-to-use launch file for `robot_state_publisher` + RViz2
- Configurable as a shared description package for other Rakuda ROS 2 stacks

---

## Dependencies

This package targets **ROS 2 Jazzy** with the usual desktop tools installed.

Runtime dependencies include:

- `xacro`
- `robot_state_publisher`
- `joint_state_publisher` and/or `joint_state_publisher_gui`
- `rviz2`
- `hardware_interface` (provides `mock_components/GenericSystem`)
- `dynamixel_hardware_interface` (real hardware)

---

## Package layout

- `urdf/`
  - `rakuda.urdf.xacro` – main robot description
  - `rakuda.ros2_control.xacro` – ros2_control / Dynamixel hardware configuration
- `meshes/`
  - `visual/` – high-resolution .dae meshes used for visualization
  - `collision/` – simplified .stl meshes used for collision checking and physics
- `launch/`
  - `description.launch.py` – convenience launch file to visualize the model in RViz2
- `rviz/`
  - `display.rviz` – RViz2 configuration preloaded with the Rakuda model
- `rakuda_description/`
  - Python package scaffold for `ament_python`

---

## Install & build

Clone the repository into your ROS 2 workspace:

```bash
cd ~/ros2_ws/src
git clone https://github.com/andreagavazzi/rakuda_description.git
```

Build the package:

```bash
cd ~/ros2_ws
colcon build --packages-select rakuda_description
```

Source the workspace:

```bash
source install/setup.bash
```

---

## Usage

To visualize Rakuda in RViz2:

```bash
ros2 launch rakuda_description description.launch.py demo:=true rviz:=true
```

This will start:

- `robot_state_publisher` with the full Rakuda URDF
- `joint_state_publisher_gui` (only with `demo:=true`) to interactively move joints
- `rviz2` with the preconfigured `display.rviz` layout

Launch arguments:

| Argument | Default | Description |
|---|---|---|
| `rviz` | `false` | Start RViz2 with `rviz/display.rviz` |
| `demo` | `false` | Start `joint_state_publisher_gui` |
| `use_mock_hardware` | `false` | Use `mock_components/GenericSystem` instead of the Dynamixel hardware in the `<ros2_control>` tag |

This launch file is the single source of `/robot_description` for the whole stack:
on Jazzy, `ros2_control_node` (in `rakuda_control`) reads the URDF from that topic.


---

## Roadmap

Ongoing and planned improvements:

- [x] Refine **mass values** from the latest CAD models
- [x] Improve **inertial tensors** based on accurate CAD exports
- [x] Replace temporary shapes with optimized **collision meshes**
- [ ] Add additional sensor options and mounting configurations
- [ ] Provide example simulation setups (Gazebo / other simulators)

---

## About

ROS 2 package with URDF/Xacro description of the Rakuda humanoid research platform.

---

## License

This project is licensed under the [Apache-2.0](LICENSE) license.

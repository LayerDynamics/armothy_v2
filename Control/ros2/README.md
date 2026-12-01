# Armothy ROS 2 + Simulation Stack (`armothy_bringup`)

ROS 2 Jazzy package for visualizing, simulating (Gazebo Harmonic + MuJoCo), and driving Armothy (J1 base yaw + J2 shoulder pitch) via the ESP32 `armothy-esp32-v2` motion controller.

## Build on Raspberry Pi 5 (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
cd /path/to/armothy-v2/Control/ros2
colcon build --symlink-install
source install/setup.bash
```

## 1. RViz2 Kinematics Preview (No Hardware Required)

```bash
ros2 launch armothy_bringup display.launch.py
```

Loads `urdf/armothy_ur_coaxial_6dof.urdf.xacro` with the preconfigured `rviz/armothy.rviz` layout (`world` frame, Grid, RobotModel, TF) and `joint_state_publisher_gui`.

## 2. Gazebo Harmonic Physics Simulation

```bash
ros2 launch armothy_bringup sim_gazebo.launch.py
```

Spawns the URDF in Gazebo with `gz_ros2_control` and `config/armothy_controllers.yaml` (`joint_state_broadcaster` + `armothy_trajectory_controller`).

## 3. MuJoCo Simulation (`sim/armothy_workbench.xml` & `sim/armothy_ur_coaxial_6dof.xml`)

Open directly with `python3 -m mujoco.viewer --mjcf=armothy_bringup/sim/armothy_workbench.xml` to test gravity loading, `J1–J6` joint limits, symmetric parallel-jaw gripper coupling, and 3-camera workbench rendering.

## 4. Live Hardware Bridge (`esp32_ros_node`)

```bash
ros2 run armothy_bringup esp32_ros_node --ros-args -p port:=/dev/ttyUSB0 -p baudrate:=115200
```

- **Publishes:** `/joint_states` (`sensor_msgs/JointState` with position + velocity at 20 Hz) and `/armothy/diagnostics` (`diagnostic_msgs/DiagnosticArray`).
- **Subscribes:** `/armothy/joint_commands` (`sensor_msgs/JointState`, single-axis ramped `MOVE`) and `/armothy/joint_trajectory` (`trajectory_msgs/JointTrajectory`, time-synchronized `MOVE_SYNC`).
- **Services (`std_srvs/Trigger`):** `/armothy/home`, `/armothy/estop` (gravity-safe `FAULT_HOLD`), and `/armothy/clear_fault`.

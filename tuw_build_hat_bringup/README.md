# tuw_build_hat_bringup

Launch files and configuration to bring up the LEGO vehicles with [ros2_control](https://control.ros.org), either in Gazebo or on the real robot with a Raspberry Pi Build HAT.

The robot descriptions are taken from `tuw_build_hat_description` (`models/<model>/main.xacro`), the model is selected with the `model` argument:

* `diffdrive` differential-drive vehicle
* `diffdrive_with_gripper` differential-drive vehicle with a gripper

## vehicle.launch.py

Generates the robot description of the model and starts:

* `robot_state_publisher` with the generated `robot_description`
* `setup:=gz` spawns the model into a running Gazebo world; the `gz_ros2_control` plugin inside Gazebo provides the controller manager
* `setup:=hw` starts a `ros2_control_node` (controller manager) with the Build HAT hardware interface on `serial_port`
* the `diff_drive_controller` and `joint_state_broadcaster` spawners
* the `gripper_controller` spawner (`model:=diffdrive_with_gripper` only)
* `rviz2` (optional)

`use_sim_time` follows the setup: `true` with Gazebo (it publishes `/clock`), `false` on the real hardware. The controller configuration is `config/controllers/<model>.yaml`.

### arguments

* `setup` `gz` for simulation or `hw` for the real robot. required, no default
* `model` robot model folder in `tuw_build_hat_description/models`, also selects the controller configuration. default `diffdrive`
* `entity_name` robot name, also selects the rviz config `config/<entity_name>.rviz`. default `r0`
* `serial_port` serial port of the Build HAT, only used with `setup:=hw`. default `/dev/ttyUSB0`
* `launch_rviz` launches rviz on `true`. default `true`
* `x`, `y`, `z`, `R`, `P`, `Y` spawn pose, only used with `setup:=gz` (passed on to `ros_gz_sim gz_spawn_model.launch.py`)

The generated description is also written to `/tmp/<user>/robot_description.urdf` for debugging.

### usage

```bash
# simulation: start an empty world (-r runs it right away) and bridge the simulation clock to ROS
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r empty.sdf"
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock

# then spawn the vehicle
ros2 launch tuw_build_hat_bringup vehicle.launch.py setup:=gz model:=diffdrive_with_gripper x:=0.0 y:=0.0 Y:=0.0

# real robot (Build HAT on the Pi's UART, headless Pi without rviz)
ros2 launch tuw_build_hat_bringup vehicle.launch.py setup:=hw model:=diffdrive_with_gripper serial_port:=/dev/ttyAMA0 launch_rviz:=false

# drive the vehicle
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true

# close / open the gripper
ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.8]}"
ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0]}"
```

A tmux setup which starts all of this at once is described in the [repository README](../README.md#tmux).

### topics

* `/cmd_vel` velocity command for the `diff_drive_controller` (`geometry_msgs/msg/TwistStamped`)
* `/diff_drive_controller/odom` wheel odometry, the controller also publishes the `odom` → `base_link` transform
* `/joint_states` joint states from the `joint_state_broadcaster`
* `/gripper_controller/commands` gripper opening angle in rad, `0.0` = open, `0.8` = closed (`std_msgs/msg/Float64MultiArray`, `model:=diffdrive_with_gripper` only)

## config

* `controllers/diffdrive.yaml` controller manager, `diff_drive_controller` (wheel separation `0.112 m`, wheel radius `0.028 m`, velocity limits) and `joint_state_broadcaster`
* `controllers/diffdrive_with_gripper.yaml` the same with wheel separation `0.13 m`, plus the `gripper_controller` (`forward_command_controller/ForwardCommandController` on the `position` interface of `gripper_right_joint`); `enforce_command_limits: false`, because the hardware interface clamps the gripper command itself and ros2_control would otherwise deactivate the controller when the measured position overshoots the limits a little
* `r0.rviz` rviz configuration for `entity_name:=r0`

Both controller configurations are shared by simulation and hardware. In simulation the `gz_ros2_control` plugin loads them via `$(find tuw_build_hat_bringup)` in `tuw_build_hat_description/models/<model>/control/ros2_gz_control.xacro`.

## screenshots

| | Gazebo | rviz2 |
|---|---|---|
| `diffdrive` | <img src="res/diffdrive_gz.jpg" width="300"> | <img src="res/diffdrive_rviz.jpg" width="300"> |
| `diffdrive_with_gripper` | <img src="res/diffdrive_with_gripper_gz.jpg" width="300"> | <img src="res/diffdrive_with_gripper_rviz.jpg" width="300"> |

`diffdrive_with_gripper` on the real robot:

<img src="res/diffdrive_with_gripper_hw01.jpg" width="300"> <img src="res/diffdrive_with_gripper_hw02.jpg" width="300">

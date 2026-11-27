# tuw_build_hat

ROS 2 packages to drive a LEGO differential-drive vehicle, optionally with a gripper, with a Raspberry Pi [Build HAT](https://www.raspberrypi.com/products/build-hat/), on the real robot and in Gazebo, using [ros2_control](https://control.ros.org).

| Real Robot | Simulated |
|---|---|
| <img src="tuw_build_hat_bringup/res/diffdrive_with_gripper_hw02.jpg" height="400"> | <img src="tuw_build_hat_bringup/res/diffdrive_with_gripper_gz.jpg" height="400"> |

## packages

* [tuw_build_hat_driver](tuw_build_hat_driver/README.md) pure C++ driver for the Build HAT over a serial connection (firmware upload, motors in speed or position control), no ROS dependency at runtime
* [tuw_build_hat_hardware_interface](tuw_build_hat_hardware_interface/README.md) ros2_control hardware interfaces based on the driver
  * `tuw_build_hat_hardware_interface/DiffDrive` two wheel motors (speed control)
  * `tuw_build_hat_hardware_interface/DiffDriveWithGripper` two wheel motors and a gripper motor (position control)
* [tuw_build_hat_description](tuw_build_hat_description/README.md) robot descriptions of the LEGO vehicles
  * `models/diffdrive/main.xacro` differential-drive vehicle
  * `models/diffdrive_with_gripper/main.xacro` differential-drive vehicle with a gripper
* [tuw_build_hat_bringup](tuw_build_hat_bringup/README.md) launch files and controller configurations (`config/controllers/<model>.yaml`) to start a vehicle in simulation (`setup:=gz`) or on hardware (`setup:=hw`)

## build

```bash
cd <your_ws>
colcon build --symlink-install --packages-up-to tuw_build_hat_bringup tuw_build_hat_hardware_interface
source install/setup.bash
```

## start a vehicle

```bash
ros2 launch tuw_build_hat_bringup vehicle.launch.py setup:=<gz|hw> model:=<diffdrive|diffdrive_with_gripper>
```

* `setup` (required) `gz` spawns the vehicle into a running Gazebo world, `hw` loads the Build HAT hardware interface
* `model` robot model folder in `tuw_build_hat_description/models`, also selects the controller configuration. default `diffdrive`
* `serial_port` serial port of the Build HAT (`hw` only). default `/dev/ttyUSB0`
* `rviz_launch` on true it starts rviz2. default `true`

`use_sim_time` is set by the setup: `true` with Gazebo, `false` on the real hardware.

### Build HAT ports (real robot)

| port | motor | model |
|---|---|---|
| 0 | left wheel | both |
| 1 | right wheel | both |
| 2 | gripper | `diffdrive_with_gripper` |

The ports and the controller parameters (gains, deadzones, PWM settings, ...) are set as hardware parameters in `tuw_build_hat_description/models/<model>/control/ros2_hw_control.xacro`, see [tuw_build_hat_hardware_interface](tuw_build_hat_hardware_interface/README.md).

## drive and grip

The vehicle is driven with `geometry_msgs/msg/TwistStamped` on `/cmd_vel`, e.g. with `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true`.

With `model:=diffdrive_with_gripper` the gripper is commanded with `std_msgs/msg/Float64MultiArray` on `/gripper_controller/commands`, the value is the opening angle in rad, `0.0` = open, `0.8` = closed:

```bash
ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.8]}"   # close
ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0]}"   # open
```

## tmux

Both files use the tmux session name `build_hat`, so stop a running session with `tmuxinator stop build_hat` before starting the other one. The model is selected with `model=...` (default `diffdrive_with_gripper`).

### simulation

`tmux/gz.yml` starts the whole simulation in one tmux session: Gazebo world, clock bridge, vehicle (spawned as soon as the world is ready) and teleop.

#### diffdrive

```bash
tmuxinator start -p tmux/gz.yml model=diffdrive world=empty  # select model and world
```

| Gazebo | rviz2 |
|---|---|
| <img src="tuw_build_hat_bringup/res/diffdrive_gz.jpg" width="400"> | <img src="tuw_build_hat_bringup/res/diffdrive_rviz.jpg" width="400"> |

#### diffdrive with gripper

```bash
tmuxinator start -p tmux/gz.yml model=diffdrive_with_gripper world=empty  # select model and world
```

| Gazebo | rviz2 |
|---|---|
| <img src="tuw_build_hat_bringup/res/diffdrive_with_gripper_gz.jpg" width="400"> | <img src="tuw_build_hat_bringup/res/diffdrive_with_gripper_rviz.jpg" width="400"> |

### real robot

`tmux/hw.yml` brings up the vehicle on the real hardware in a `robot` pane, together with a `teleop_input` pane to drive it.

```bash
tmuxinator start -p tmux/hw.yml                                  # Build HAT on the Pi's UART /dev/ttyAMA0
tmuxinator start -p tmux/hw.yml port=/dev/ttyUSB0 model=diffdrive_with_gripper  # Build HAT via a USB-UART adapter
```

| Real Robot | rviz2 |
|---|---|
| <img src="tuw_build_hat_bringup/res/diffdrive_with_gripper_hw01.jpg" height="400"> | <img src="tuw_build_hat_bringup/res/diffdrive_with_gripper_rviz.jpg" height="400"> |


* `port` serial port of the Build HAT, default `/dev/ttyAMA0` (the Pi's built-in UART); with a USB-UART adapter on a desktop PC use `/dev/ttyUSB0`
* rviz2 is started as well (`rviz_launch:=true`); on a headless Pi set it to `false` in `tmux/hw.yml` and start rviz2 on your desktop instead

`teleop_twist_keyboard` only reads keys from the terminal that owns it, so keep the focus in the `teleop_input` pane while driving. To use a gamepad instead, comment the keyboard line in `tmux/hw.yml` and enable the prepared line above it:

```bash
ros2 run tuw_gamepad gamepad_node --ros-args -p use_stamped_velocity:=true -p scale_linear:=0.5 -p scale_angular:=3.14 -p debug:=true
```

The individual commands are described in [tuw_build_hat_bringup](tuw_build_hat_bringup/README.md).

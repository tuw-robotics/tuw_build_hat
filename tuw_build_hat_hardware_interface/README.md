# tuw_build_hat_hardware_interface

[ros2_control](https://control.ros.org) hardware interfaces for a Raspberry Pi Build HAT, based on [tuw_build_hat_driver](../tuw_build_hat_driver/README.md).

| plugin | library | motors | used by model |
|---|---|---|---|
| `tuw_build_hat_hardware_interface/DiffDrive` | `libdiffdrive.so` | two wheel motors (speed control) | `diffdrive` |
| `tuw_build_hat_hardware_interface/DiffDriveWithGripper` | `libdiffdrive_with_gripper.so` | two wheel motors (speed control) and a gripper motor (position control) | `diffdrive_with_gripper` |

Both are `hardware_interface::SystemInterface` plugins, registered in `tuw_build_hat_hardware_interface.xml`.

## behaviour

Both plugins:

* `on_configure` opens the serial port and uploads the Build HAT firmware if needed (`firmware.bin` / `signature.bin` from `tuw_build_hat_driver/firmware`)
* the **first joint is the right**, the second one the left wheel; each wheel joint has a `velocity` command interface and `position` / `velocity` state interfaces, in rad/s and rad
* `write` sends the wheel velocity commands to the motors' onboard speed controllers, `read` returns the wheel velocities and cumulative positions
* the left wheel motor is mounted mirrored, its direction is inverted internally
* with `diffdrive_disable_pid_on_zero` a zero speed command switches the wheel's control loop off instead of regulating to zero speed (no jitter at standstill)
* `on_deactivate` stops all motors

`DiffDrive` expects exactly these two joints.

`DiffDriveWithGripper` expects four joints, in this order:

1. right wheel
2. left wheel
3. `gripper_right_joint` with a `position` command interface (with `min` / `max`) and `position` / `velocity` state interfaces
4. `gripper_left_joint` (`mimic="true"`, state interfaces only), it follows the right gripper joint mirrored

For the gripper:

* the command is clamped to the `min` / `max` of its command interface; ros2_control's own command limit check is switched off in the controller configuration (`enforce_command_limits: false`), because it deactivates the controller as soon as the measured position overshoots the limits a little
* a target is only sent once a finite command arrived and only when it changed, as a `set ramp` over `gripper_duration` seconds
* motor angle = `gripper_command_scale` × joint angle, for the gear between motor and gripper arms
* `read` returns the motor's absolute angle (divided by the scale), the same reference as the command

## hardware parameters

Set as `<param>` tags in the `<hardware>` block.

general

* `serial_port` serial port of the Build HAT. default `/dev/ttyUSB0`
* `msgs_loglevel` log level of the driver messages. default `1`
* `filename_msgs_log` file for driver messages. default empty (`std::cout`)
* `filename_serial_log` file for the raw serial communication. default empty (`std::cout`)

wheel motors (both plugins)

* `port_diffdrive_motor_left` Build HAT port of the left motor. default `0`
* `port_diffdrive_motor_right` Build HAT port of the right motor. default `1`
* `diffdrive_kp`, `diffdrive_ki`, `diffdrive_kd` speed PID gains (error in percent of the max speed). default `0.003`, `0.01`, `0.0`
* `diffdrive_deadzone` deadzone of the speed controllers in percent. default `2.0`
* `diffdrive_pwmthresh`, `diffdrive_minpwm` `pwmparams` (threshold for the slow/fast PWM switchover, minimum PWM). default `0.65`, `0.0`
* `diffdrive_disable_pid_on_zero` `true`: a zero speed command stops the control loop instead of regulating to zero speed, `false`: keeps regulating (holds the wheels). default `true`

gripper motor (`DiffDriveWithGripper` only)

* `port_gripper_motor` Build HAT port of the gripper motor. default `2`
* `gripper_kp`, `gripper_ki`, `gripper_kd` position PID gains (error in revolutions). default `5.0`, `0.0`, `0.1`
* `gripper_duration` time in seconds a gripper movement takes, `0` jumps to the target. default `2.0`
* `gripper_deadzone` deadzone of the position controller in revolutions. default `0.005` (~2°)
* `gripper_pwmthresh`, `gripper_minpwm` `pwmparams`. default `0.65`, `0.0`
* `gripper_command_scale` motor angle per gripper joint angle. default `1.0`

### example

```xml
<ros2_control name="MobileBase" type="system">
  <hardware>
    <plugin>tuw_build_hat_hardware_interface/DiffDrive</plugin>
    <param name="serial_port">/dev/ttyAMA0</param>
    <param name="port_diffdrive_motor_left">0</param>
    <param name="port_diffdrive_motor_right">1</param>
  </hardware>
  <joint name="right_motor_wheel_joint">
    <command_interface name="velocity" />
    <state_interface name="position" />
    <state_interface name="velocity" />
  </joint>
  <joint name="left_motor_wheel_joint">
    <command_interface name="velocity" />
    <state_interface name="position" />
    <state_interface name="velocity" />
  </joint>
</ros2_control>
```

The vehicles use this in `tuw_build_hat_description/models/<model>/control/ros2_hw_control.xacro` (`diffdrive` and `diffdrive_with_gripper`, the latter is the complete example for `DiffDriveWithGripper`), started with `ros2 launch tuw_build_hat_bringup vehicle.launch.py setup:=hw model:=<model>`.

## demo

`demo` drives two motors directly through the driver, without ros2_control, to test the hardware. It is installed to `lib/` (not `lib/<package>`), so it is started by path instead of `ros2 run`:

```bash
$(ros2 pkg prefix tuw_build_hat_hardware_interface)/lib/demo --help
```

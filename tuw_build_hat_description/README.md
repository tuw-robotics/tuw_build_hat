# tuw_build_hat_description

Robot descriptions (URDF/xacro) and meshes of the LEGO vehicles, used for simulation in Gazebo and for the real robot with a Raspberry Pi Build HAT.

| model | description | ros2_control plugin with `setup:=hw` | controller configuration |
|---|---|---|---|
| `models/diffdrive` | differential-drive vehicle | `tuw_build_hat_hardware_interface/DiffDrive` | `tuw_build_hat_bringup/config/controllers/diffdrive.yaml` |
| `models/diffdrive_with_gripper` | differential-drive vehicle with a gripper | `tuw_build_hat_hardware_interface/DiffDriveWithGripper` | `tuw_build_hat_bringup/config/controllers/diffdrive_with_gripper.yaml` |

## model structure

Each model's `main.xacro` builds the vehicle from:

* `body/common_properties.xacro` dimensions, masses, materials and the `box_inertia` / `surface_friction` macros
* `body/mobile_base.xacro` links and joints: base plate, Raspberry Pi, battery, two motors with wheels (`left_motor_wheel_joint`, `right_motor_wheel_joint`) and a caster ball
* `body/gripper.xacro` (`diffdrive_with_gripper` only) the gripper with two arms (`gripper_right_joint`, `gripper_left_joint`)
* `control/ros2_gz_control.xacro` ros2_control block with `gz_ros2_control/GazeboSimSystem` and the `gz_ros2_control` plugin, included with `setup:=gz`
* `control/ros2_hw_control.xacro` ros2_control block with the Build HAT hardware interface and its hardware parameters (motor ports, gains, ...), included with `setup:=hw`, see [tuw_build_hat_hardware_interface](../tuw_build_hat_hardware_interface/README.md)

Both wheel joints expose a `velocity` command interface and `position` / `velocity` state interfaces.

### gripper (`diffdrive_with_gripper`)

* one control value: `gripper_right_joint` has a `position` command interface, 0 = open, 0.8 = closed (`gripper_arm_lower` / `gripper_arm_upper` in `body/gripper.xacro`)
* `gripper_left_joint` mimics `gripper_right_joint` mirrored (`<mimic multiplier="-1"/>`) and has state interfaces only
* both arms are `revolute` joints in simulation and on the real robot (ros2_control does not accept fixed joints)
* in simulation the `gz-sim-pose-publisher-system` plugin publishes the ground truth model pose on `/<entity_name>/pose`

### xacro arguments

* `setup` `gz` (simulation) or `hw` (real robot). default `gz`
* `namespace` robot namespace. default empty
* `pkg_prefix` prefix of the packages, used to find the meshes (`package://<pkg_prefix>_description/meshes/...`) and the controller configuration; use `tuw_build_hat`. default empty
* `serial_port` serial port of the Build HAT, only used with `setup:=hw`. default `/dev/ttyAMA0`
* `color` body color (`diffdrive_with_gripper` only), a material from `body/common_properties.xacro`. default `yellow`
* `entity_name` Gazebo entity name, scopes the Gazebo topics (`diffdrive_with_gripper` only). default `r0`

```bash
xacro $(ros2 pkg prefix --share tuw_build_hat_description)/models/diffdrive_with_gripper/main.xacro \
  setup:=gz namespace:=r0 pkg_prefix:=tuw_build_hat > /tmp/robot_description.urdf
```

In simulation the `gz_ros2_control` plugin loads the controller configuration of the model from `tuw_build_hat_bringup/config/controllers/<model>.yaml`.

## meshes

`meshes/lego/*.dae` LEGO parts (plate, motors, wheel, sensors, chassis) used as visuals.

## launch

* `display.launch.py` / `display.launch.xml` show the description in rviz with `joint_state_publisher_gui` (config `rviz/urdf_config.rviz`)

## environment

The environment hooks in `hooks/` add the package `share` and `models` directories to `GZ_SIM_RESOURCE_PATH`, so Gazebo finds the meshes after sourcing the workspace.

To start a vehicle use [tuw_build_hat_bringup](../tuw_build_hat_bringup/README.md).

# tuw_build_hat_driver

A C++ driver for the Raspberry Pi Build HAT, talking to it directly over a serial
connection (Boost.Asio). It uploads firmware to the Build HAT bootloader when needed,
and drives motors plugged into its ports in closed-loop speed or position control and
reads back their feedback.

> This package does not depend on ROS; only the ROS 2 build system (`ament_cmake`/`colcon`) is used.

## A ROS 2 package, but only at the build-system level

This is packaged as a regular `ament_cmake` package (`package.xml` +
`CMakeLists.txt` calling `find_package(ament_cmake REQUIRED)` / `ament_package()`) so
it builds and installs cleanly inside a `colcon` workspace alongside other ROS 2
packages, and exports a standard CMake target (`tuw_build_hat_driver::build_hat_driver`)
for other ament packages to depend on.

**The driver itself stays pure C++ and has no ROS dependency at runtime.**
`BuildHat`, `Device` and `Motor` don't include `rclcpp`, don't define any nodes,
topics, services or messages, and don't link against ROS middleware — their only
third-party dependency is Boost (`boost::asio` for the serial link,
`boost::program_options` in the demo for argument parsing). ROS 2 is only involved in
*how the package is built and found* (`ament_cmake`/`colcon`), not in what the driver
code does. This makes `BuildHat`/`Device`/`Motor` reusable from non-ROS code too, as
long as that code links against the `build_hat_driver` library directly.

## Layout

- `include/tuw_build_hat_driver/`, `src/tuw_build_hat_driver/` — the `build_hat_driver` library:
  - `Device` (`device.hpp`/`.cpp`) — abstract base for anything attached to a Build HAT
    port: owns the port id, the feedback rate (`selrate`), the power limit (`plimit`) and a
    queued command buffer, and declares the hooks (`init()`, `deactivate()`, `decode()`,
    `is_feedback()`) that a concrete device implements. Also provides unit-conversion helpers
    (speed ↔ percent, degrees ↔ radians ↔ revolutions, angle normalization).
  - `Motor` (`motor.hpp`/`.cpp`) — a `Device` that drives a Build HAT motor port with the
    firmware's onboard PID controller, see [Motor](#motor), and decodes its speed, cumulative
    position and absolute position feedback.
  - `BuildHat` (`build_hat.hpp`/`.cpp`) — owns the serial connection, uploads firmware if
    the Build HAT boots into its bootloader, and dispatches commands/feedback for all
    registered devices. Optionally logs the raw serial communication (`set_logfile_serial()`)
    and its own messages (`set_logfile_msgs()`).
- `src/demo.cpp` — a small example executable, see [Demo](#demo).
- `firmware/` — firmware/signature binaries uploaded to the Build HAT bootloader.
- `res/` — the Build HAT serial protocol (`RP-008140-DS-1-build-hat-serial-protocol.pdf`) and pictures.

## Motor

| | speed control | position control |
|---|---|---|
| call | `set_target_radian_per_sec(speed, parameters)` | `set_target_radian_position(angle, parameters)` |
| target | rad/s, sent as -100..100 % of `MAX_RAD_PER_SEC` | rad, sent in revolutions |
| process variable | speed (M1 SPEED) | absolute position (M3 APOS), unwrapped, so targets beyond ±π turn further |
| default `Parameters` | kp `0.003`, ki `0.01`, kd `0`, deadzone `2.0` % | kp `5`, ki `0`, kd `0.1`, duration `2` s, deadzone `0.005` rev |

`Motor::Parameters` holds the controller settings: `kp`, `ki`, `kd`, `deadzone`, the
`pwmparams` `pwmthresh` / `minpwm`, the `duration` of a position movement and
`disable_pid_on_zero`.

* `pwmparams` + `pid` are only sent when the mode or a setting changes, because re-sending
  `pid` restarts the firmware's control loop and clears its integrator.
* position control ramps the setpoint linearly over `duration` seconds (`set ramp`) instead
  of a step, which avoids overshoot; `duration` ≤ 0 sets the target directly.
* with `disable_pid_on_zero` (default `true`) a speed that rounds to 0 % switches the port to
  direct PWM with 0 output instead of regulating to zero speed, which avoids jitter at
  standstill; the next non-zero speed re-arms the PID.

### usage

```cpp
#include "tuw_build_hat_driver/build_hat.hpp"
#include "tuw_build_hat_driver/motor.hpp"

auto wheel = std::make_shared<tuw_build_hat_driver::Motor>(0);   // port 0, speed control
auto arm = std::make_shared<tuw_build_hat_driver::Motor>(2);     // port 2, position control

tuw_build_hat_driver::BuildHat build_hat;
build_hat.set_device("/dev/ttyUSB0", 115200);
build_hat.set_firmware("firmware/firmware.bin", "firmware/signature.bin");
build_hat.add_device(wheel);
build_hat.add_device(arm);
build_hat.init();                                    // opens the port, uploads firmware if needed

wheel->set_target_radian_per_sec(3.14);              // default speed Parameters
arm->set_target_radian_position(1.57, tuw_build_hat_driver::Motor::Parameters(5.0, 0.0, 0.1, 1.0, 0.005));
build_hat.commit();                                  // sends all queued commands

double speed = wheel->get_velocity_radian_per_sec(); // feedback, updated in the background
double angle = arm->get_position_absolute_radian();

build_hat.deactivate();                              // stops all motors, closes the port
```

### notes on the firmware

The protocol PDF in `res/` is from 2021, the firmware in `firmware/` is newer (2025):

* `pid` takes an 11th parameter, the deadzone
* `pwmparams <pwmthresh> <minpwm>` configures the PWM driver
* `bias` is not supported any more (answers `Error` and drops the rest of the line), `minpwm` replaces it
* floats are sent with a short, fixed precision (e.g. `0.0027777778`), like in the PDF examples

## Building

Since `CMakeLists.txt` relies on `ament_cmake` (and `find_package(rclcpp REQUIRED)`),
building it requires a sourced ROS 2 environment, normally as part of a colcon
workspace:

```bash
source /opt/ros/<distro>/setup.bash
colcon build --packages-select tuw_build_hat_driver
source install/setup.bash
```

It can also be configured with plain CMake instead of colcon, as long as the ROS 2
environment is sourced first so `ament_cmake`/`rclcpp` can be found on
`CMAKE_PREFIX_PATH`:

```bash
source /opt/ros/<distro>/setup.bash
cd tuw_build_hat_driver
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## USB-UART

The Build HAT can also be connected to a normal desktop PC through a USB-to-UART
adapter, instead of being stacked on a Raspberry Pi. The figure below shows such a
connection.

![Build HAT connected to a PC via a USB-UART adapter](res/RaspberryPi__Build_HAT.jpg)

> **Note:** If the Build HAT is powered via its own **Power Input** (e.g. a
> battery pack for the motors), disconnect the USB/UART power feed to the
> HAT — do not power it from both sources at the same time.

## Demo

`demo` is a minimal example program that registers one `Motor` and first spins it in
speed control forward, then backward, then moves it in position control to 0, π/2 and
back to 0, each step held for `--time` seconds. Run it with `--help` to see all options
(paths below assume the plain CMake build; with colcon it's
`install/tuw_build_hat_driver/lib/demo` instead):

```bash
./build/demo --help
```

```
Allowed options:
  -h [ --help ]                         produce help message
  -d [ --serial-device ] arg (=/dev/ttyUSB0)
                                        serial port the Build HAT is connected to
  -f [ --firmware-dir ] arg (=...)
                                        directory containing the firmware.bin and
                                        signature.bin files
  -s [ --serial_log ] arg               file to log the serial communication to
  -m [ --msgs_log ] arg                 file to log the msgs to if empty it will be
                                        printed to std::cout
  -l [ --loglevel ] arg (=1)            log level: 0 = debug, 1 = info, 2 = warning,
                                        3 = error
  -p [ --port ] arg (=0)                Build HAT port the motor is connected to
  -t [ --time ] arg (=5)                seconds to hold each target speed for
  -r [ --rad-per-sec ] arg (=3.14159)   target speed in radians per second
```

The default of `--firmware-dir` is a fixed path on the development machine, so pass the
`firmware/` directory explicitly.

### Examples

Run with the defaults (serial device `/dev/ttyUSB0`, motor on port 0, info-level logging):

```bash
./build/demo --firmware-dir firmware
```

Drive the motor on port 1 at half the default speed for 2 seconds in each step:

```bash
./build/demo --firmware-dir firmware --port 1 --rad-per-sec 1.57 --time 2
```

Use a different serial device and enable debug-level logging plus a raw serial log file:

```bash
./build/demo \
  --firmware-dir firmware \
  --serial-device /dev/ttyAMA0 \
  --loglevel 0 \
  --serial_log /tmp/build_hat_serial.log
```

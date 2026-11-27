#include "tuw_build_hat_driver/motor.hpp"
#include "tuw_build_hat_driver/build_hat.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace tuw_build_hat_driver {

Motor::Motor(unsigned int port) : Device(port) {
    plimit(1.0);
}

const std::string &Motor::info() const {
    static const std::string name = "Motor";
    return name;
}

void Motor::init() {
    cmd_ += std::format("port {}; ", port_);
    cmd_ += std::format("port_plimit {}; ", plimit()); // port_plimit only sets the limt on the selected port
    cmd_ += std::format("combi 0 {} 0 {} 0 {} 0; ", BuildHat::MODE_SPEED, BuildHat::MODE_POS, BuildHat::MODE_APOS);
    cmd_ += std::format("select 0; ");             // streams the whole payload
    cmd_ += std::format("selrate {}; ", selrate_); // updates rate
    cmd_ += std::format("\r");

    serial_serach_str_ = "P" + std::to_string(port_) + "C0";
    cumulative_deg_offset_ = std::numeric_limits<long>::max();
    parameters_.mode = PidMode::NONE;
}

void Motor::queue_pid_config() {

    int pvport = port_;          // Port to read the process variable from
    int pvmode = 0;              // Combi mode 0, configured and selected in init()
    int pvoffset = 0;            // Byte offset of the process variable in that mode's data
    const char *pvformat = "";   // Data type of the process variable
    std::string pvscale;         // Multiplier applied to the raw value, as text with a short precision
    int pvunwrap = 0;            // 0 = no phase unwrapping, otherwise modulo for the unwrapping
    int windup = 0;              // Absolute clamp on the integrator

    switch (parameters_.mode) {
    case PidMode::SPEED:
        pvoffset = 0;                // Speed is at byte 0 (M1 SPEED)
        pvformat = "s1";             // Signed byte, speed is an integer from -100 to +100 %
        pvscale = "1";               // keeps the process variable in percent
        pvunwrap = 0;                // no unwrapping for speed
        windup = 100;
        break;
    case PidMode::POSITION:
        pvoffset = 5;                // M3 APOS (M1 speed is 1 byte, M2 POS is 4 bytes)
        pvformat = "s2";             // Signed 16-bit, absolute angle -180..+179 deg
        // deg -> revolutions, so "set" takes a target in revolutions; fixed, short precision
        // like the PDF example (0.0027777778)
        pvscale = std::format("{:.10f}", 1.0 / 360.0);
        pvunwrap = 1;                // Unwrap modulo 1 revolution, so the angle doesn't jump at +-180 deg
        windup = 3;
        break;
    case PidMode::NONE:
    case PidMode::STOPPED:
        return;                      // no controller to arm
    }

    // pwmparams configure parameters for PWM driver, same values for all modes.
    // Note: "bias" from the 2021 protocol PDF seems to be unsupported by this firmware (a line
    // with "bias" answered "Error" and its "pid" had no effect), pwmparams' minpwm replaces it.
    double pwmthresh = 0.65; // threshold for slow/fast PWM switchover (default 0)
    // A nonzero minpwm floors every small correction, which makes the speed loop limit-cycle
    // instead of settling; the integrator breaks stiction on its own, so no floor is needed.
    double minpwm = 0.0;     // minimum PWM driver input value (default 0)

    cmd_ += std::format("port {}; ", port_);
    cmd_ += std::format("pwmparams {} {}; ", pwmthresh, minpwm);
    cmd_ += std::format("pid {} {} {} {} {} {} {} {} {} {} {}; ", pvport, pvmode, pvoffset, pvformat, pvscale, pvunwrap,
                        parameters_.kp, parameters_.ki, parameters_.kd, windup, parameters_.deadzone);
    cmd_ += std::format("\r");
}

void Motor::set_target_radian_per_sec(double speed, const Parameters &parameters) {

    speed_target_ = speed;

    int percent = Device::convert_speed_to_percent(speed_target_, MAX_RAD_PER_SEC);

    // Zero speed: stop the control loop instead of regulating to 0%, which makes the motor
    // jitter at standstill. Direct PWM with 0 output, sent only once while stopped.
    if (percent == 0) {
        if (parameters_.mode != PidMode::STOPPED) {
            cmd_ += std::format("port {}; ", port_);
            cmd_ += std::format("pwm; set 0; ");
            cmd_ += std::format("\r");
            parameters_.mode = PidMode::STOPPED;
        }
        return;
    }

    // Re-sending "pid" restarts the firmware's control loop and clears its integrator, so only
    // emit it when the mode or the gains change - otherwise the I term can never accumulate.
    Parameters requested(parameters);
    requested.mode = PidMode::SPEED;
    if (requested.mode != parameters_.mode || requested.gains_differ(parameters_)) {
        parameters_ = requested;
        queue_pid_config();
    }

    cmd_ += std::format("port {}; ", port_);
    cmd_ += std::format("set {}; ", percent);
    cmd_ += std::format("\r");
}


void Motor::set_target_radian_position(double angle, const Parameters &parameters) {
    // Ramp start: while the position loop keeps running, its setpoint is still the last target.
    // A (re)started loop unwraps from the measured absolute position, so start there instead.
    double angle_start = angle_target_;

    // Re-sending "pid" restarts the firmware's control loop and clears its integrator, so only
    // emit it when the mode or the gains change - otherwise the I term can never accumulate.
    Parameters requested(parameters);
    requested.mode = PidMode::POSITION;
    if (requested.mode != parameters_.mode || requested.gains_differ(parameters_)) {
        parameters_ = requested;
        queue_pid_config();
        angle_start = absolute_rad_;
    }

    angle_target_ = angle;

    double rev_start = Device::convert_rad_to_rev(angle_start);
    double rev_target = Device::convert_rad_to_rev(angle_target_);

    // floats with a short precision, see queue_pid_config()
    cmd_ += std::format("port {}; ", port_);
    if (parameters.use_duration()) {
        // linear setpoint ramp from rev_start to rev_target in duration seconds, the 4th parameter is ignored
        cmd_ += std::format("set ramp {:.6f} {:.6f} {:.3f} 0; ", rev_start, rev_target, parameters.duration);
    } else {
        cmd_ += std::format("set {:.6f}; ", rev_target);
    }
    cmd_ += std::format("\r");
}

void Motor::deactivate() {
    cmd_ += std::format("port {};", port_);
    cmd_ += std::format("coast;");
    cmd_ += std::format("select");
    cmd_ += std::format("\r");
    parameters_.mode = PidMode::NONE; // coast stops the firmware control loop
}

bool Motor::is_feedback(const std::string &line) const {

    if (line.find(serial_serach_str_) != std::string_view::npos) {
        return true;
    }
    return false;
}

int Motor::decode(const std::string &line) {

    int port = -1;
    int combi = -1;
    int speed_percent = 0;
    long cumulative_deg = 0;
    int absolute_deg = 0;
    // %d / %ld accept leading '+' and '-', spaces are skipped automatically
    int n = std::sscanf(line.c_str(), " P%dC%d: %d %ld %d", &port, &combi, &speed_percent, &cumulative_deg, &absolute_deg);

    if (n != 5 || static_cast<int>(port_) != port) {
        return BuildHat::DECODE_ERROR;
    }

    if(cumulative_deg_offset_ == std::numeric_limits<long>::max()){
        cumulative_deg_offset_ = cumulative_deg;
    }
    speed_current_ = Device::convert_percent_to_speed(speed_percent, MAX_RAD_PER_SEC);
    cumulative_rad_ = Device::convert_deg_to_rad(cumulative_deg - cumulative_deg_offset_);
    absolute_rad_ = Device::normalize_rad(Device::convert_deg_to_rad(absolute_deg));

    return BuildHat::DECODE_SUCCESS;
}
} // namespace tuw_build_hat_driver

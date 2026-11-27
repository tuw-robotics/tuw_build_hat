#include "tuw_build_hat_hardware_interface/diffdrive_with_gripper.hpp"
#include <ament_index_cpp/get_package_share_path.hpp>
#include <algorithm>
#include <cmath>

namespace tuw_build_hat_hardware_interface {

static constexpr char FIRMWARE_FILENAME[] = "firmware.bin";
static constexpr char SIGNATURE_FILENAME[] = "signature.bin";

hardware_interface::CallbackReturn DiffDriveWithGripper::on_init(const hardware_interface::HardwareComponentInterfaceParams &params) {
    if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // expected order (see ros2_hw_control.xacro): right wheel, left wheel, gripper right, gripper left (mimic)
    if (params.hardware_info.joints.size() != 4) {
        RCLCPP_ERROR(get_logger(), "Expected 4 joints (right wheel, left wheel, gripper right, gripper left), got %zu",
                     params.hardware_info.joints.size());
        return CallbackReturn::ERROR;
    }
    std::string diffdrive_joint_right = params.hardware_info.joints[0].name;
    std::string diffdrive_joint_left = params.hardware_info.joints[1].name;
    RCLCPP_INFO(get_logger(), "Left joint name: %s", diffdrive_joint_left.c_str());
    RCLCPP_INFO(get_logger(), "Right joint name: %s", diffdrive_joint_right.c_str());


    shm_diffdrive_velocity_left_ = diffdrive_joint_left + "/velocity";
    shm_diffdrive_velocity_right_ = diffdrive_joint_right + "/velocity";
    shm_diffdrive_position_left_ = diffdrive_joint_left + "/position";
    shm_diffdrive_position_right_ = diffdrive_joint_right + "/position";
    
    std::string gripper_right_joint = params.hardware_info.joints[2].name;
    // limits of the gripper command, from <param name="min"/"max"> of its command interface
    // (clamped in write(), ros2_control's enforce_command_limits is off, see diffdrive_with_gripper.yaml)
    const auto &gripper_command_interface = params.hardware_info.joints[2].command_interfaces.at(0);
    gripper_command_min_ = std::stod(gripper_command_interface.min);
    gripper_command_max_ = std::stod(gripper_command_interface.max);
    RCLCPP_INFO(get_logger(), "Gripper command range: [%4.3lf, %4.3lf] rad", gripper_command_min_, gripper_command_max_);
    std::string gripper_left_joint = params.hardware_info.joints[3].name;


    shm_gripper_velocity_left_ = gripper_left_joint + "/velocity";
    shm_gripper_velocity_right_ = gripper_right_joint + "/velocity";
    shm_gripper_position_left_ = gripper_left_joint + "/position";
    shm_gripper_position_right_ = gripper_right_joint + "/position";

    std::filesystem::path firmware_directory = ament_index_cpp::get_package_share_path("tuw_build_hat_driver") / "firmware";
    RCLCPP_INFO(get_logger(), "Firmware directory: %s", firmware_directory.c_str());

    serial_port_ = "/dev/ttyUSB0";
    if (!info_.hardware_parameters.count("serial_port")) {
        RCLCPP_WARN(get_logger(), "Missing important hardware parameter 'serial_port' using default: %s", serial_port_.c_str());
    } else {
        serial_port_ = info_.hardware_parameters["serial_port"];
        RCLCPP_INFO(get_logger(), "Serial port: %s", serial_port_.c_str());
    }

    int port_diffdrive_motor_left = 0;
    if (!info_.hardware_parameters.count("port_diffdrive_motor_left")) {
        RCLCPP_WARN(get_logger(), "Missing important hardware parameter 'port_diffdrive_motor_left' using default: %d", port_diffdrive_motor_left);
    } else {
        port_diffdrive_motor_left = std::stoi(info_.hardware_parameters["port_diffdrive_motor_left"]);
    }

    int port_diffdrive_motor_right = 1;
    if (!info_.hardware_parameters.count("port_diffdrive_motor_right")) {
        RCLCPP_WARN(get_logger(), "Missing important hardware parameter 'port_diffdrive_motor_right' using default: %d", port_diffdrive_motor_left);
    } else {
        port_diffdrive_motor_right = std::stoi(info_.hardware_parameters["port_diffdrive_motor_right"]);
    }
    RCLCPP_INFO(get_logger(), "Motor left on port: %d, motor right on port: %d", port_diffdrive_motor_left, port_diffdrive_motor_right);

    int port_gripper_motor = 2;
    if (!info_.hardware_parameters.count("port_gripper_motor")) {
        RCLCPP_WARN(get_logger(), "Missing important hardware parameter 'port_gripper_motor' using default: %d", port_gripper_motor);
    } else {
        port_gripper_motor = std::stoi(info_.hardware_parameters["port_gripper_motor"]);
    }
    RCLCPP_INFO(get_logger(), "Motor gripper on port: %d", port_gripper_motor);

    msgs_loglevel_ = 1;
    if (info_.hardware_parameters.count("msgs_loglevel")) {
        msgs_loglevel_ = std::stoi(info_.hardware_parameters["msgs_loglevel"]);
    }

    if (info_.hardware_parameters.count("filename_msgs_log")) {
        filename_msgs_log_ = info_.hardware_parameters["filename_msgs_log"];
    }
    RCLCPP_INFO(get_logger(),
                "Msgs Log to: %s with loglevel: %d",
                (filename_msgs_log_.empty() ? "std::cout" : filename_msgs_log_.c_str()),
                msgs_loglevel_);

    if (info_.hardware_parameters.count("filename_serial_log")) {
        filename_serial_log_ = info_.hardware_parameters["filename_serial_log"];
    }
    RCLCPP_INFO(get_logger(), "Serial Log to: %s", (filename_serial_log_.empty() ? "std::cout" : filename_serial_log_.c_str()));

    // defaults: kp, ki, kd, duration (not used for speed), deadzone in percent
    parameters_diffdrive_ = tuw_build_hat_driver::Motor::Parameters(0.003, 0.01, 0.0, 0.0, 2.0);
    if (info_.hardware_parameters.count("diffdrive_kp")) {
        parameters_diffdrive_.kp = std::stod(info_.hardware_parameters["diffdrive_kp"]);
    }
    if (info_.hardware_parameters.count("diffdrive_ki")) {
        parameters_diffdrive_.ki = std::stod(info_.hardware_parameters["diffdrive_ki"]);
    }
    if (info_.hardware_parameters.count("diffdrive_kd")) {
        parameters_diffdrive_.kd = std::stod(info_.hardware_parameters["diffdrive_kd"]);
    }
    if (info_.hardware_parameters.count("diffdrive_disable_pid_on_zero")) {
        // true/1: a zero speed command stops the wheel motors' control loop instead of regulating to 0
        const std::string &value = info_.hardware_parameters["diffdrive_disable_pid_on_zero"];
        parameters_diffdrive_.disable_pid_on_zero = (value == "true" || value == "True" || value == "1");
    }
    // deadzone in percent, pwmparams of the PWM driver (see tuw_build_hat_driver::Motor::Parameters)
    if (info_.hardware_parameters.count("diffdrive_deadzone")) {
        parameters_diffdrive_.deadzone = std::stod(info_.hardware_parameters["diffdrive_deadzone"]);
    }
    if (info_.hardware_parameters.count("diffdrive_pwmthresh")) {
        parameters_diffdrive_.pwmthresh = std::stod(info_.hardware_parameters["diffdrive_pwmthresh"]);
    }
    if (info_.hardware_parameters.count("diffdrive_minpwm")) {
        parameters_diffdrive_.minpwm = std::stod(info_.hardware_parameters["diffdrive_minpwm"]);
    }
    RCLCPP_INFO(get_logger(), "Diffdrive deadzone: %4.3lf, pwmthresh: %4.3lf, minpwm: %4.3lf",
                parameters_diffdrive_.deadzone, parameters_diffdrive_.pwmthresh, parameters_diffdrive_.minpwm);
    RCLCPP_INFO(get_logger(), "PID Parameters are: %4.3lf, %4.3lf, %4.3lf, disable pid on zero: %s", parameters_diffdrive_.kp,
                parameters_diffdrive_.ki, parameters_diffdrive_.kd, parameters_diffdrive_.disable_pid_on_zero ? "true" : "false");

    // defaults for the gripper (position control): kp, ki, kd (error in revolutions),
    // duration of a movement in seconds, deadzone in revolutions (0.005 rev ~ 2 deg)
    parameters_gripper_ = tuw_build_hat_driver::Motor::Parameters(5.0, 0.0, 0.1, 2.0, 0.005);
    if (info_.hardware_parameters.count("gripper_kp")) {
        parameters_gripper_.kp = std::stod(info_.hardware_parameters["gripper_kp"]);
    }
    if (info_.hardware_parameters.count("gripper_ki")) {
        parameters_gripper_.ki = std::stod(info_.hardware_parameters["gripper_ki"]);
    }
    if (info_.hardware_parameters.count("gripper_kd")) {
        parameters_gripper_.kd = std::stod(info_.hardware_parameters["gripper_kd"]);
    }
    if (info_.hardware_parameters.count("gripper_duration")) {
        parameters_gripper_.duration = std::stod(info_.hardware_parameters["gripper_duration"]);
    }
    if (info_.hardware_parameters.count("gripper_command_scale")) {
        gripper_command_scale_ = std::stod(info_.hardware_parameters["gripper_command_scale"]);
    }
    // deadzone in revolutions, pwmparams of the PWM driver (see tuw_build_hat_driver::Motor::Parameters)
    if (info_.hardware_parameters.count("gripper_deadzone")) {
        parameters_gripper_.deadzone = std::stod(info_.hardware_parameters["gripper_deadzone"]);
    }
    if (info_.hardware_parameters.count("gripper_pwmthresh")) {
        parameters_gripper_.pwmthresh = std::stod(info_.hardware_parameters["gripper_pwmthresh"]);
    }
    if (info_.hardware_parameters.count("gripper_minpwm")) {
        parameters_gripper_.minpwm = std::stod(info_.hardware_parameters["gripper_minpwm"]);
    }
    RCLCPP_INFO(get_logger(), "Gripper deadzone: %4.3lf, pwmthresh: %4.3lf, minpwm: %4.3lf",
                parameters_gripper_.deadzone, parameters_gripper_.pwmthresh, parameters_gripper_.minpwm);
    RCLCPP_INFO(get_logger(), "Gripper PID Parameters are: %4.3lf, %4.3lf, %4.3lf, duration: %4.3lf s, command scale: %4.3lf",
                parameters_gripper_.kp, parameters_gripper_.ki, parameters_gripper_.kd, parameters_gripper_.duration,
                gripper_command_scale_);


    filename_firmware_ = (std::filesystem::path(firmware_directory) / FIRMWARE_FILENAME).string();
    filename_signature_ = (std::filesystem::path(firmware_directory) / SIGNATURE_FILENAME).string();
    RCLCPP_INFO(get_logger(), "Build Firmware: %s", filename_firmware_.c_str());

    build_hat_ = std::make_shared<tuw_build_hat_driver::BuildHat>();
    motor_diffdrive_left_ = std::make_shared<tuw_build_hat_driver::Motor>(port_diffdrive_motor_left);
    motor_diffdrive_right_ = std::make_shared<tuw_build_hat_driver::Motor>(port_diffdrive_motor_right);
    motor_gripper_ = std::make_shared<tuw_build_hat_driver::Motor>(port_gripper_motor);
    build_hat_->set_device(serial_port_, 115200);
    build_hat_->set_firmware(filename_firmware_, filename_signature_);
    build_hat_->set_logfile_serial(filename_serial_log_);
    build_hat_->set_logfile_msgs(filename_msgs_log_);
    build_hat_->set_loglevel(msgs_loglevel_);
    build_hat_->add_device(motor_diffdrive_left_);
    build_hat_->add_device(motor_diffdrive_right_);
    build_hat_->add_device(motor_gripper_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveWithGripper::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {
    if (build_hat_->init() != tuw_build_hat_driver::BuildHat::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveWithGripper::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {

    set_state(shm_diffdrive_velocity_left_, 0.);
    set_state(shm_diffdrive_velocity_right_, 0.);
    set_state(shm_diffdrive_position_left_, 0.);
    set_state(shm_diffdrive_position_right_, 0.);
    set_state(shm_gripper_velocity_left_, 0.);
    set_state(shm_gripper_velocity_right_, 0.);
    set_state(shm_gripper_position_left_, 0.);
    set_state(shm_gripper_position_right_, 0.);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveWithGripper::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {

    if (build_hat_->deactivate() != tuw_build_hat_driver::BuildHat::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DiffDriveWithGripper::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
    set_state(shm_diffdrive_velocity_left_, -motor_diffdrive_left_->get_velocity_radian_per_sec());
    set_state(shm_diffdrive_velocity_right_, motor_diffdrive_right_->get_velocity_radian_per_sec());
    set_state(shm_diffdrive_position_left_, -motor_diffdrive_left_->get_position_cumulative_radian());
    set_state(shm_diffdrive_position_right_, motor_diffdrive_right_->get_position_cumulative_radian());
    set_state(shm_gripper_velocity_left_, -motor_gripper_->get_velocity_radian_per_sec() / gripper_command_scale_);
    set_state(shm_gripper_velocity_right_, motor_gripper_->get_velocity_radian_per_sec() / gripper_command_scale_);
    // absolute angle: the same reference as the position command (see Motor::set_target_radian_position())
    set_state(shm_gripper_position_left_, -motor_gripper_->get_position_absolute_radian() / gripper_command_scale_);
    set_state(shm_gripper_position_right_, motor_gripper_->get_position_absolute_radian() / gripper_command_scale_);
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffDriveWithGripper::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
    
    motor_diffdrive_left_->set_target_radian_per_sec(-get_command(shm_diffdrive_velocity_left_), parameters_diffdrive_);
    motor_diffdrive_right_->set_target_radian_per_sec(get_command(shm_diffdrive_velocity_right_), parameters_diffdrive_);
    // The gripper command is NaN until the gripper_controller received its first command, and a
    // new "set ramp" restarts the movement, so only send finite targets and only when they change.
    double gripper_command = get_command(shm_gripper_position_right_);
    if (std::isfinite(gripper_command)) {
        gripper_command = std::clamp(gripper_command, gripper_command_min_, gripper_command_max_);
    }
    if (std::isfinite(gripper_command) && gripper_command != gripper_command_last_) {
        motor_gripper_->set_target_radian_position(gripper_command_scale_ * gripper_command, parameters_gripper_);
        gripper_command_last_ = gripper_command;
    }
    build_hat_->commit();
    return hardware_interface::return_type::OK;
}

} // namespace tuw_build_hat_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(tuw_build_hat_hardware_interface::DiffDriveWithGripper, hardware_interface::SystemInterface)

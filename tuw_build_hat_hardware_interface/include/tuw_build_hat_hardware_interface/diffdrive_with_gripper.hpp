#ifndef TUW_BUILD_HAT_HARDWARE_INTERFACE__DIFFDRIVE_WITH_GRIPPER_HPP
#define TUW_BUILD_HAT_HARDWARE_INTERFACE__DIFFDRIVE_WITH_GRIPPER_HPP


#include <limits>

#include "hardware_interface/system_interface.hpp"

#include "tuw_build_hat_driver/build_hat.hpp"
#include "tuw_build_hat_driver/motor.hpp"


namespace tuw_build_hat_hardware_interface {

    class DiffDriveWithGripper : public hardware_interface::SystemInterface {
        public:
            // Lifecycle node override
            hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
            hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
            hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

            // SystemInterface override
            hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
            hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;
            hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

        private:
            //hardware_interface::HardwareInfo info_;
            std::shared_ptr<tuw_build_hat_driver::BuildHat> build_hat_;
            std::shared_ptr<tuw_build_hat_driver::Motor> motor_diffdrive_left_;
            std::shared_ptr<tuw_build_hat_driver::Motor> motor_diffdrive_right_;
            std::shared_ptr<tuw_build_hat_driver::Motor> motor_gripper_;
            std::string serial_port_;
            std::string filename_firmware_;
            std::string filename_signature_;
            std::string filename_serial_log_;
            std::string filename_msgs_log_;
            std::string shm_diffdrive_velocity_left_;
            std::string shm_diffdrive_velocity_right_;
            std::string shm_diffdrive_position_left_;
            std::string shm_diffdrive_position_right_;
            std::string shm_gripper_velocity_left_;
            std::string shm_gripper_velocity_right_;
            std::string shm_gripper_position_left_;
            std::string shm_gripper_position_right_;
            tuw_build_hat_driver::Motor::Parameters parameters_diffdrive_; ///< PID gains and deadzone of the wheel motors
            tuw_build_hat_driver::Motor::Parameters parameters_gripper_;   ///< PID gains, duration and deadzone of the gripper motor (position control)
            double gripper_command_last_ = std::numeric_limits<double>::quiet_NaN(); ///< gripper target last sent to the motor [rad], NaN = none yet
            double gripper_command_min_ = 0.0; ///< lower limit of the gripper command [rad], min of its command interface
            double gripper_command_max_ = 0.0; ///< upper limit of the gripper command [rad], max of its command interface
            double gripper_command_scale_ = 1.0; ///< motor angle = scale * gripper joint angle (gear ratio between motor and gripper arms)
            int msgs_loglevel_;

    };


}  // namespace tuw_build_hat_hardware_interface
#endif // TUW_BUILD_HAT_HARDWARE_INTERFACE__DIFFDRIVE_WITH_GRIPPER_HPP
#ifndef TUW_BUILD_HAT_DRIVER__MOTOR_HPP
#define TUW_BUILD_HAT_DRIVER__MOTOR_HPP

#include "tuw_build_hat_driver/device.hpp"

namespace tuw_build_hat_driver {

/**
 * @brief Device implementation for a Build HAT motor port, driven in closed-loop speed or position mode.
 *
 * A Motor is set up in "combi" mode 0, streaming speed, cumulative position and absolute
 * position feedback for its port every selrate() milliseconds. set_target_radian_per_sec() and
 * set_target_radian_position() drive the port with the Build HAT firmware's onboard PID speed or
 * position controller, and decode() parses the resulting feedback lines back into rad/s and
 * radians so they can be read back with get_velocity_radian_per_sec(),
 * get_position_cumulative_radian() and get_position_absolute_radian().
 */
class Motor : public Device {
  public:
    /**
     * @brief Which onboard controller the port is currently armed with.
     */
    enum class PidMode {
      NONE,     ///< no "pid" sent yet, or the loop was stopped (init(), deactivate())
      STOPPED,  ///< direct PWM with 0 output, set by set_target_radian_per_sec() for a zero speed if disable_pid_on_zero is set
      SPEED,    ///< speed controller, armed by queue_pid_config()
      POSITION  ///< position controller, armed by queue_pid_config()
    };

    /**
     * @brief Parameters of the onboard PID controller (gains) and of a movement.
     */
    class Parameters {
     public:
      Parameters()
        : kp(0.0), ki(0.0), kd(0.0), duration(0.0), deadzone(0.0),
          pwmthresh(PWMTHRESH_DEFAULT), minpwm(MINPWM_DEFAULT), disable_pid_on_zero(true), mode(PidMode::NONE){
      }
      Parameters(double kp, double ki, double kd)
        : kp(kp), ki(ki), kd(kd), duration(0.0), deadzone(0.0),
          pwmthresh(PWMTHRESH_DEFAULT), minpwm(MINPWM_DEFAULT), disable_pid_on_zero(true), mode(PidMode::NONE){
      }
      Parameters(double kp, double ki, double kd, double duration, double deadzone)
        : kp(kp), ki(ki), kd(kd), duration(duration), deadzone(deadzone),
          pwmthresh(PWMTHRESH_DEFAULT), minpwm(MINPWM_DEFAULT), disable_pid_on_zero(true), mode(PidMode::NONE){
      }
      Parameters(double kp, double ki, double kd, double duration, double deadzone, double pwmthresh, double minpwm)
        : kp(kp), ki(ki), kd(kd), duration(duration), deadzone(deadzone),
          pwmthresh(pwmthresh), minpwm(minpwm), disable_pid_on_zero(true), mode(PidMode::NONE){
      }
      static constexpr double PWMTHRESH_DEFAULT = 0.65; ///< default of pwmthresh
      static constexpr double MINPWM_DEFAULT = 0.0;     ///< default of minpwm

      double kp, ki, kd;   ///< proportional, integral and derivative gain (time base 1 s)
      double duration;     ///< time in seconds a movement should take, 0 (or negative) = not used, see use_duration()
      double deadzone;     ///< error band where the controller does not react, in the unit of the
                           ///< controlled value (speed: percent, position: revolutions)
      double pwmthresh;    ///< "pwmparams": threshold for the slow/fast PWM switchover (firmware default 0)
      double minpwm;       ///< "pwmparams": minimum PWM driver input value (firmware default 0); a nonzero
                           ///< value floors every small correction, which makes the speed loop limit-cycle
                           ///< instead of settling; the integrator breaks stiction on its own
      bool disable_pid_on_zero; ///< speed control only: if true, a speed of 0% stops the control loop
                                ///< (PidMode::STOPPED, direct PWM with 0 output) instead of regulating
                                ///< to zero speed, which avoids jitter at standstill (default: true)
      PidMode mode;        ///< controller the gains are meant for / currently armed with

      /**
       * @brief Check whether the controller settings (kp, ki, kd, deadzone, pwmthresh, minpwm) differ
       *        from those of another set, i.e. whether "pwmparams" + "pid" have to be sent again.
       * @param other parameters to compare with
       * @return true if any of kp, ki, kd, deadzone, pwmthresh or minpwm differs
       */
      bool gains_differ(const Parameters &other) const {
        return kp != other.kp || ki != other.ki || kd != other.kd || deadzone != other.deadzone ||
               pwmthresh != other.pwmthresh || minpwm != other.minpwm;
      }

      /**
       * @brief Check whether a duration is set; a duration of zero (or below) means it is not used,
       *        e.g. set_target_radian_position() then sets the target directly instead of ramping.
       * @return true if duration > 0
       */
      bool use_duration() const {
        return duration > 0.0;
      }
    };
  public:
    /**
     * @brief Maximum motor speed, in radians per second, used to scale between rad/s and the
     *        -100..100% "set" value the Build HAT firmware expects.
     */
    static constexpr double MAX_RAD_PER_SEC = 18.5;

    /**
     * @brief Construct a Motor attached to a given Build HAT port.
     * @param port id of the Build HAT port (0-3) the motor is plugged into
     */
    explicit Motor(unsigned int port);

    virtual ~Motor() = default;

    /**
     * @brief Get a short human-readable name for this device, used in log messages.
     * @return the string "Motor"
     */
    const std::string &info() const override;

    /**
     * @brief Queue a command that drives the motor to a target speed using the Build HAT's
     *        onboard PID speed controller.
     *
     * Converts speed into a -100..100% setpoint (relative to MAX_RAD_PER_SEC) and appends a
     * "set" command to the pending command buffer; call BuildHat::commit() to actually send it
     * to the Build HAT. The "pwmparams" + "pid" configuration is only appended when the mode or
     * the controller settings differ from the ones currently armed on the port.
     *
     * If parameters.disable_pid_on_zero is set (default), a speed that rounds to 0% stops the
     * control loop instead of regulating to zero speed: the port is switched to direct PWM with
     * 0 output ("pwm; set 0"), which avoids the motor jittering at standstill. This is sent only
     * once; the next non-zero speed re-arms the PID.
     *
     * @param speed target speed in radians per second (positive/negative for direction)
     * @param parameters gains kp, ki, kd of the onboard speed controller (time base 1 s), its
     *        deadzone in percent, pwmthresh, minpwm and disable_pid_on_zero; duration is not used
     */
    void set_target_radian_per_sec(double speed, const Parameters &parameters = Parameters(0.003, 0.01, 0.0, 0.0, 2.0));

    /**
     * @brief Queue commands that move the motor to a target angle using the Build HAT's
     *        onboard PID position controller.
     *
     * The setpoint is ramped linearly from the current position to the target over duration
     * seconds ("set ramp"), which avoids the overshoot of a setpoint step. The ramp starts at the
     * last target if the position controller is already armed, otherwise at the measured absolute
     * position. The "pwmparams" + "pid" configuration is only appended when the controller mode
     * or the controller settings change. Call BuildHat::commit() to actually send the commands.
     *
     * @param angle target angle in radians; the controller unwraps the absolute position, so
     *        values beyond +-pi turn the motor further instead of wrapping
     * @param parameters gains kp, ki, kd of the onboard position controller (error in revolutions,
     *        time base 1 s), the duration in seconds the movement should take (<= 0 sets the
     *        target directly), the deadzone in revolutions (0.005 rev ~ 2 deg), pwmthresh and minpwm
     */
    void set_target_radian_position(double angle, const Parameters &parameters = Parameters(5.0, 0.0, 0.1, 2.0, 0.005));
    
    /**
     * @brief Get the last known absolute position of the motor, as decoded from feedback.
     * @return position in radians, normalized to [-pi, pi)
     */
    double get_position_absolute_radian() const {
      return absolute_rad_;
    }
    /**
     * @brief Get the last known cumulative position of the motor.
     * @return position in radians, not normalized
     */
    double get_position_cumulative_radian() const {
      return cumulative_rad_;
    }

    /**
     * @brief Get the last known velocity of the motor, as decoded from feedback.
     * @return velocity in radians per second
     */
    double get_velocity_radian_per_sec() const {
      return speed_current_;
    }

    /**
     * @brief Get the target velocity last requested via set_target_radian_per_sec().
     * @return velocity in radians per second
     */
    double get_velocity_radian_per_sec_target() const {
      return speed_target_;
    }

  private:
    /**
     * @brief Queue the "pwmparams" + "pid" commands that arm the port's onboard controller for
     *        parameters_.mode with the gains and deadzone currently stored in parameters_.
     *
     * - PidMode::SPEED: the process variable is the speed (M1 SPEED, byte offset 0 of combi
     *   mode 0 selected in init()) in percent, so the "set" value is a speed in percent.
     * - PidMode::POSITION: the process variable is the absolute position (M3 APOS, byte offset 5),
     *   scaled to revolutions and unwrapped modulo one revolution, so the "set" value is a
     *   target angle in revolutions.
     * - PidMode::NONE / PidMode::STOPPED: nothing is queued.
     */
    void queue_pid_config();

    /**
     * @brief Queue the commands that arm the port in combi speed/position/absolute-position
     *        mode and start streaming feedback at selrate() ms.
     */
    void init() override;

    /**
     * @brief Parse a feedback line for this motor's port and update the cached speed/position.
     * @param msg one line read from the serial port
     * @return BuildHat::DECODE_SUCCESS on success, BuildHat::DECODE_ERROR if the line could not be parsed
     */
    int decode(const std::string &msg) override;

    /**
     * @brief Check whether a line read from the serial port is feedback for this motor's port.
     * @param msg one line read from the serial port
     * @return true if msg contains this motor's port/combi prefix (e.g. "P0C0")
     */
    bool is_feedback(const std::string &msg) const override;

    /**
     * @brief Queue the command that coasts the motor and deselects its port.
     */
    void deactivate() override;

  private:
    long cumulative_deg_offset_ = 0;
    double speed_target_ = 0.0;   ///< target speed, last requested via set_target_radian_per_sec() [rad/s]
    double angle_target_ = 0.0;   ///< target angle, last requested via set_target_radian_position() [rad]
    double speed_current_ = 0.0;  ///< current speed, as decoded from feedback [rad/s]
    double cumulative_rad_ = 0.0; ///< cumulative (unwrapped) position, as decoded from feedback [rad]
    double absolute_rad_ = 0.0;   ///< absolute position normalized to [-pi, pi), as decoded from feedback [rad]
    Parameters parameters_;       ///< controller mode and settings currently armed on the port
    std::string serial_search_str_; ///< "P<port>C0" prefix used by is_feedback() to recognize this motor's lines
};

} // namespace tuw_build_hat_driver

#endif // TUW_BUILD_HAT_DRIVER__MOTOR_HPP

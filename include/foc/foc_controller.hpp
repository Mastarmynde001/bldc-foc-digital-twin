#pragma once

#include <cstdint>

#include "foc/pi_controller.hpp"
#include "foc/smo_observer.hpp"
#include "foc/types.hpp"

namespace foc {

enum class FeedbackSource : std::uint8_t {
    Encoder = 0U,
    SensorlessSMO = 1U
};

enum class ControlMode : std::uint8_t {
    OpenLoopVF = 0U,
    CurrentDQ = 1U,
    Velocity = 2U
};

class FOCController {
public:
    explicit FOCController(MotorParams motor = {},
                           double current_loop_bandwidth_rad_s = 6283.185307179586) noexcept;

    [[nodiscard]] DutyABC step(double time_s, const PhaseABC& phase_currents,
                               double encoder_theta_e, double encoder_omega_m,
                               double dt = 50.0e-6) noexcept;

    void set_feedback_source(FeedbackSource source) noexcept;
    void set_control_mode(ControlMode mode) noexcept;
    void set_current_reference(const DQFrame& reference) noexcept;
    void set_velocity_reference(double omega_m_reference) noexcept;
    void set_velocity_gains(double kp, double ki) noexcept;
    void set_current_gains(double kp, double ki) noexcept;
    void set_open_loop_vf(double omega_e, double volts_per_rad_s) noexcept;
    void set_current_loop_bandwidth(double bandwidth_rad_s) noexcept;
    void set_observer_config(const SMOConfig& config) noexcept;

    [[nodiscard]] const TelemetryFrame& telemetry() const noexcept;
    [[nodiscard]] const ObserverEstimate& observer_estimate() const noexcept;
    [[nodiscard]] std::uint32_t tick_count() const noexcept;
    [[nodiscard]] double velocity_integral_state() const noexcept;
    [[nodiscard]] double velocity_reference() const noexcept;

private:
    [[nodiscard]] double feedback_theta_e(double encoder_theta_e) const noexcept;
    [[nodiscard]] double feedback_omega_m(double encoder_omega_m) const noexcept;

    MotorParams motor_{};
    PIController id_controller_{};
    PIController iq_controller_{};
    PIController velocity_controller_{};
    SMOObserver observer_{};
    FeedbackSource feedback_source_{FeedbackSource::Encoder};
    ControlMode control_mode_{ControlMode::CurrentDQ};
    DQFrame current_reference_{};
    double velocity_reference_{0.0};
    double open_loop_omega_e_{0.0};
    double open_loop_theta_e_{0.0};
    double open_loop_volts_per_rad_s_{0.0};
    AlphaBeta last_voltage_ab_{};
    TelemetryFrame telemetry_{};
    std::uint32_t tick_count_{0U};
};

}  // namespace foc

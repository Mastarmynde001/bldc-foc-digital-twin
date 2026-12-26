#include "foc/foc_controller.hpp"

#include "foc/transforms.hpp"

#include <algorithm>
#include <cmath>

namespace foc {

FOCController::FOCController(MotorParams motor,
                             double current_loop_bandwidth_rad_s) noexcept
    : motor_{motor} {
    set_current_loop_bandwidth(current_loop_bandwidth_rad_s);
}

[[nodiscard]] DutyABC FOCController::step(double time_s,
                                          const PhaseABC& phase_currents,
                                          double encoder_theta_e,
                                          double encoder_omega_m,
                                          double dt) noexcept {
    if (!(dt > 0.0) || !motor_.is_valid()) {
        return telemetry_.duties_abc;
    }

    constexpr double velocity_loop_dt{500.0e-6};
    constexpr std::uint32_t velocity_loop_divider{10U};
    const AlphaBeta measured_ab{math::clarke(phase_currents)};
    const ObserverEstimate observer_estimate{
        observer_.step(last_voltage_ab_, measured_ab, motor_.R_s,
                       0.5 * (motor_.L_d + motor_.L_q), dt)};
    const double theta_e{control_mode_ == ControlMode::OpenLoopVF
                             ? math::wrap_angle_2pi(open_loop_theta_e_)
                             : feedback_theta_e(encoder_theta_e)};
    const double omega_m{feedback_omega_m(encoder_omega_m)};
    const double omega_e{feedback_source_ == FeedbackSource::Encoder
                             ? static_cast<double>(motor_.pole_pairs) * encoder_omega_m
                             : observer_estimate.omega_e};
    const DQFrame measured_dq{math::park(measured_ab, theta_e)};

    ++tick_count_;
    if (control_mode_ == ControlMode::Velocity &&
        tick_count_ % velocity_loop_divider == 0U) {
        current_reference_.q = velocity_controller_.step(
            velocity_reference_ - omega_m, velocity_loop_dt, -motor_.i_max,
            motor_.i_max);
    }

    DQFrame voltage_dq{};
    DQFrame reference_dq{current_reference_};
    if (control_mode_ == ControlMode::OpenLoopVF) {
        voltage_dq.q = open_loop_omega_e_ * open_loop_volts_per_rad_s_;
        reference_dq = DQFrame{};
    } else {
        if (control_mode_ == ControlMode::Velocity) {
            reference_dq.d = 0.0;
        }
        constexpr double inv_sqrt_three{0.57735026918962576451};
        const double voltage_limit{motor_.v_dc * inv_sqrt_three};
        const double v_d_pi{id_controller_.step(reference_dq.d - measured_dq.d, dt,
                                                -voltage_limit, voltage_limit)};
        const double v_q_pi{iq_controller_.step(reference_dq.q - measured_dq.q, dt,
                                                -voltage_limit, voltage_limit)};
        const double v_d_feedforward{-omega_e * motor_.L_q * measured_dq.q};
        const double v_q_feedforward{
            omega_e * (motor_.L_d * measured_dq.d + motor_.lambda_m)};
        voltage_dq = DQFrame{v_d_pi + v_d_feedforward,
                             v_q_pi + v_q_feedforward};
    }

    voltage_dq = math::saturate_dq_voltage(voltage_dq, motor_.v_dc);
    last_voltage_ab_ = math::inv_park(voltage_dq, theta_e);
    if (control_mode_ == ControlMode::OpenLoopVF) {
        open_loop_theta_e_ += open_loop_omega_e_ * dt;
    }
    telemetry_.timestamp_s = time_s;
    telemetry_.i_abc = phase_currents;
    telemetry_.i_dq = measured_dq;
    telemetry_.i_dq_ref = reference_dq;
    telemetry_.v_dq_cmd = voltage_dq;
    telemetry_.duties_abc = math::svpwm_modulate(last_voltage_ab_, motor_.v_dc);
    telemetry_.omega_m_true = encoder_omega_m;
    telemetry_.omega_m_est = observer_estimate.omega_e /
                              static_cast<double>(motor_.pole_pairs);
    telemetry_.theta_e_true = math::wrap_angle_2pi(encoder_theta_e);
    telemetry_.theta_e_est = observer_estimate.theta_e;
    constexpr double torque_factor{1.5};
    telemetry_.torque_e = torque_factor * static_cast<double>(motor_.pole_pairs) *
                          (motor_.lambda_m * measured_dq.q +
                           (motor_.L_d - motor_.L_q) * measured_dq.d * measured_dq.q);
    return telemetry_.duties_abc;
}

void FOCController::set_feedback_source(FeedbackSource source) noexcept {
    feedback_source_ = source;
}

void FOCController::set_control_mode(ControlMode mode) noexcept {
    control_mode_ = mode;
}

void FOCController::set_current_reference(const DQFrame& reference) noexcept {
    current_reference_.d = std::clamp(reference.d, -motor_.i_max, motor_.i_max);
    current_reference_.q = std::clamp(reference.q, -motor_.i_max, motor_.i_max);
}

void FOCController::set_velocity_reference(double omega_m_reference) noexcept {
    velocity_reference_ = omega_m_reference;
}

void FOCController::set_velocity_gains(double kp, double ki) noexcept {
    velocity_controller_.set_gains(kp, ki);
}

void FOCController::set_current_gains(double kp, double ki) noexcept {
    id_controller_.set_gains(kp, ki);
    iq_controller_.set_gains(kp, ki);
}

void FOCController::set_open_loop_vf(double omega_e,
                                     double volts_per_rad_s) noexcept {
    open_loop_omega_e_ = omega_e;
    open_loop_volts_per_rad_s_ = volts_per_rad_s;
}

void FOCController::set_current_loop_bandwidth(double bandwidth_rad_s) noexcept {
    if (!(bandwidth_rad_s > 0.0) || !motor_.is_valid()) {
        return;
    }
    id_controller_.set_gains(bandwidth_rad_s * motor_.L_d,
                             bandwidth_rad_s * motor_.R_s);
    iq_controller_.set_gains(bandwidth_rad_s * motor_.L_q,
                             bandwidth_rad_s * motor_.R_s);
}

void FOCController::set_observer_config(const SMOConfig& config) noexcept {
    observer_ = SMOObserver{config};
}

[[nodiscard]] const TelemetryFrame& FOCController::telemetry() const noexcept {
    return telemetry_;
}

[[nodiscard]] const ObserverEstimate& FOCController::observer_estimate() const noexcept {
    return observer_.estimate();
}

[[nodiscard]] std::uint32_t FOCController::tick_count() const noexcept {
    return tick_count_;
}

[[nodiscard]] double FOCController::velocity_integral_state() const noexcept {
    return velocity_controller_.integral_state();
}

[[nodiscard]] double FOCController::velocity_reference() const noexcept {
    return velocity_reference_;
}

[[nodiscard]] double FOCController::feedback_theta_e(double encoder_theta_e) const noexcept {
    return feedback_source_ == FeedbackSource::Encoder
               ? math::wrap_angle_2pi(encoder_theta_e)
               : observer_.estimate().theta_e;
}

[[nodiscard]] double FOCController::feedback_omega_m(double encoder_omega_m) const noexcept {
    return feedback_source_ == FeedbackSource::Encoder
               ? encoder_omega_m
               : observer_.estimate().omega_e /
                     static_cast<double>(motor_.pole_pairs);
}

}  // namespace foc

#include "foc/pmsm_plant.hpp"

#include "foc/transforms.hpp"

#include <cmath>

namespace foc {

PMSMPlant::PMSMPlant(MotorParams params) noexcept : params_{params} {}

[[nodiscard]] PMSMPlant::Derivative PMSMPlant::derivative(
    const MotorState& state, const DQFrame& voltage) const noexcept {
    const double electrical_speed{static_cast<double>(params_.pole_pairs) * state.omega_m};
    const double effective_resistance{params_.R_s * resistance_multiplier_};
    const double torque{torque_for(state)};
    return Derivative{
        (voltage.d - effective_resistance * state.i_d +
         electrical_speed * params_.L_q * state.i_q) / params_.L_d,
        (voltage.q - effective_resistance * state.i_q -
         electrical_speed * params_.L_d * state.i_d -
         electrical_speed * params_.lambda_m) / params_.L_q,
        (torque - params_.B * state.omega_m - load_torque_) / params_.J,
        state.omega_m};
}

[[nodiscard]] double PMSMPlant::torque_for(const MotorState& state) const noexcept {
    constexpr double torque_factor{1.5};
    return torque_factor * static_cast<double>(params_.pole_pairs) *
           (params_.lambda_m * state.i_q +
            (params_.L_d - params_.L_q) * state.i_d * state.i_q);
}

[[nodiscard]] PhaseABC PMSMPlant::step(double dt, const PhaseABC& v_abc) noexcept {
    const double electrical_angle{theta_e()};
    const AlphaBeta voltage_ab{math::clarke(v_abc)};
    const DQFrame voltage_dq{math::park(voltage_ab, electrical_angle)};

    if (!(dt > 0.0) || !params_.is_valid() || !(resistance_multiplier_ > 0.0)) {
        const DQFrame current_dq{state_.i_d, state_.i_q};
        return math::inv_clarke(math::inv_park(current_dq, electrical_angle));
    }

    const Derivative k1{derivative(state_, voltage_dq)};
    const MotorState state_k2{
        state_.i_d + 0.5 * dt * k1.i_d,
        state_.i_q + 0.5 * dt * k1.i_q,
        state_.omega_m + 0.5 * dt * k1.omega_m,
        state_.theta_m + 0.5 * dt * k1.theta_m};
    const Derivative k2{derivative(state_k2, voltage_dq)};
    const MotorState state_k3{
        state_.i_d + 0.5 * dt * k2.i_d,
        state_.i_q + 0.5 * dt * k2.i_q,
        state_.omega_m + 0.5 * dt * k2.omega_m,
        state_.theta_m + 0.5 * dt * k2.theta_m};
    const Derivative k3{derivative(state_k3, voltage_dq)};
    const MotorState state_k4{
        state_.i_d + dt * k3.i_d,
        state_.i_q + dt * k3.i_q,
        state_.omega_m + dt * k3.omega_m,
        state_.theta_m + dt * k3.theta_m};
    const Derivative k4{derivative(state_k4, voltage_dq)};

    constexpr double rk4_scale{1.0 / 6.0};
    state_.i_d += dt * rk4_scale * (k1.i_d + 2.0 * k2.i_d + 2.0 * k3.i_d + k4.i_d);
    state_.i_q += dt * rk4_scale * (k1.i_q + 2.0 * k2.i_q + 2.0 * k3.i_q + k4.i_q);
    state_.omega_m += dt * rk4_scale *
                      (k1.omega_m + 2.0 * k2.omega_m + 2.0 * k3.omega_m + k4.omega_m);
    state_.theta_m += dt * rk4_scale *
                      (k1.theta_m + 2.0 * k2.theta_m + 2.0 * k3.theta_m + k4.theta_m);

    const DQFrame current_dq{state_.i_d, state_.i_q};
    const double updated_electrical_angle{theta_e()};
    return math::inv_clarke(math::inv_park(current_dq, updated_electrical_angle));
}

void PMSMPlant::set_load_torque(double load_torque) noexcept {
    load_torque_ = load_torque;
}

void PMSMPlant::set_resistance_multiplier(double multiplier) noexcept {
    if (std::isfinite(multiplier) && multiplier > 0.0) {
        resistance_multiplier_ = multiplier;
    }
}

void PMSMPlant::reset(const MotorState& state) noexcept {
    state_ = state;
}

[[nodiscard]] const MotorState& PMSMPlant::state() const noexcept {
    return state_;
}

[[nodiscard]] double PMSMPlant::theta_e() const noexcept {
    return math::wrap_angle_2pi(static_cast<double>(params_.pole_pairs) * state_.theta_m);
}

[[nodiscard]] double PMSMPlant::omega_e() const noexcept {
    return static_cast<double>(params_.pole_pairs) * state_.omega_m;
}

[[nodiscard]] double PMSMPlant::torque_e() const noexcept {
    return torque_for(state_);
}

[[nodiscard]] const MotorParams& PMSMPlant::params() const noexcept {
    return params_;
}

}  // namespace foc

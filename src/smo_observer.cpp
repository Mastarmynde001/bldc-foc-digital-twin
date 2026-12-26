#include "foc/smo_observer.hpp"

#include "foc/transforms.hpp"

#include <algorithm>
#include <cmath>

namespace foc {

SMOObserver::SMOObserver(SMOConfig config) noexcept : config_{config} {
    pll_.set_gains(config_.pll_kp, config_.pll_ki);
}

[[nodiscard]] ObserverEstimate SMOObserver::step(
    const AlphaBeta& applied_voltage, const AlphaBeta& measured_current,
    double resistance, double inductance, double dt) noexcept {
    if (!(dt > 0.0) || !(inductance > 0.0) || !(config_.phi > 0.0) ||
        !(config_.omega_lpf > 0.0)) {
        return estimate_;
    }

    const AlphaBeta switching{
        config_.k_smo * std::tanh((current_estimate_.alpha - measured_current.alpha) /
                                  config_.phi),
        config_.k_smo * std::tanh((current_estimate_.beta - measured_current.beta) /
                                  config_.phi)};
    const double current_alpha_dot{
        (applied_voltage.alpha - resistance * current_estimate_.alpha - switching.alpha) /
        inductance};
    const double current_beta_dot{
        (applied_voltage.beta - resistance * current_estimate_.beta - switching.beta) /
        inductance};
    current_estimate_.alpha += dt * current_alpha_dot;
    current_estimate_.beta += dt * current_beta_dot;

    const double lpf_alpha{dt * config_.omega_lpf / (1.0 + dt * config_.omega_lpf)};
    switching_lpf_.alpha += lpf_alpha * (switching.alpha - switching_lpf_.alpha);
    switching_lpf_.beta += lpf_alpha * (switching.beta - switching_lpf_.beta);

    const double pll_error{
        -switching_lpf_.alpha * std::cos(theta_unwrapped_) -
        switching_lpf_.beta * std::sin(theta_unwrapped_)};
    estimate_.omega_e = pll_.step(pll_error, dt, -config_.omega_limit,
                                  config_.omega_limit);
    theta_unwrapped_ += estimate_.omega_e * dt;

    const double phase_compensation{std::atan2(estimate_.omega_e, config_.omega_lpf)};
    estimate_.theta_e = math::wrap_angle_2pi(theta_unwrapped_ + phase_compensation);
    estimate_.e_alpha = switching_lpf_.alpha;
    estimate_.e_beta = switching_lpf_.beta;
    return estimate_;
}

void SMOObserver::reset(double initial_angle) noexcept {
    current_estimate_ = AlphaBeta{};
    switching_lpf_ = AlphaBeta{};
    estimate_ = ObserverEstimate{};
    theta_unwrapped_ = initial_angle;
    pll_.reset();
}

[[nodiscard]] const ObserverEstimate& SMOObserver::estimate() const noexcept {
    return estimate_;
}

}  // namespace foc

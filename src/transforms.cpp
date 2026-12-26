#include "foc/transforms.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace foc::math {

[[nodiscard]] AlphaBeta clarke(const PhaseABC& phase_abc) noexcept {
    constexpr double inv_sqrt_three{0.57735026918962576451};
    return AlphaBeta{
        (2.0 * phase_abc.a - phase_abc.b - phase_abc.c) / 3.0,
        (phase_abc.b - phase_abc.c) * inv_sqrt_three};
}

[[nodiscard]] PhaseABC inv_clarke(const AlphaBeta& alpha_beta) noexcept {
    constexpr double sqrt_three_over_two{0.86602540378443864676};
    return PhaseABC{
        alpha_beta.alpha,
        -0.5 * alpha_beta.alpha + sqrt_three_over_two * alpha_beta.beta,
        -0.5 * alpha_beta.alpha - sqrt_three_over_two * alpha_beta.beta};
}

[[nodiscard]] DQFrame park(const AlphaBeta& alpha_beta, double theta_e) noexcept {
    const double cosine{std::cos(theta_e)};
    const double sine{std::sin(theta_e)};
    return DQFrame{
        alpha_beta.alpha * cosine + alpha_beta.beta * sine,
        -alpha_beta.alpha * sine + alpha_beta.beta * cosine};
}

[[nodiscard]] AlphaBeta inv_park(const DQFrame& dq, double theta_e) noexcept {
    const double cosine{std::cos(theta_e)};
    const double sine{std::sin(theta_e)};
    return AlphaBeta{dq.d * cosine - dq.q * sine,
                     dq.d * sine + dq.q * cosine};
}

[[nodiscard]] DutyABC svpwm_modulate(const AlphaBeta& v_ab, double v_dc) noexcept {
    if (!(v_dc > 0.0)) {
        return DutyABC{};
    }

    constexpr double sqrt_three_over_two{0.86602540378443864676};
    const double phase_a{v_ab.alpha};
    const double phase_b{-0.5 * v_ab.alpha + sqrt_three_over_two * v_ab.beta};
    const double phase_c{-0.5 * v_ab.alpha - sqrt_three_over_two * v_ab.beta};
    const double phase_max{std::max({phase_a, phase_b, phase_c})};
    const double phase_min{std::min({phase_a, phase_b, phase_c})};
    const double common_mode{-0.5 * (phase_max + phase_min)};
    const auto duty = [v_dc, common_mode](double phase_voltage) noexcept {
        return std::clamp(0.5 + (phase_voltage + common_mode) / v_dc, 0.0, 1.0);
    };
    return DutyABC{duty(phase_a), duty(phase_b), duty(phase_c)};
}

[[nodiscard]] DQFrame saturate_dq_voltage(const DQFrame& v_dq, double v_dc) noexcept {
    if (!(v_dc > 0.0)) {
        return DQFrame{};
    }

    constexpr double inv_sqrt_three{0.57735026918962576451};
    const double limit{v_dc * inv_sqrt_three};
    const double magnitude{std::hypot(v_dq.d, v_dq.q)};
    if (magnitude <= limit || magnitude == 0.0) {
        return v_dq;
    }
    const double scale{limit / magnitude};
    return DQFrame{v_dq.d * scale, v_dq.q * scale};
}

[[nodiscard]] double wrap_angle_2pi(double angle_rad) noexcept {
    constexpr double two_pi{2.0 * std::numbers::pi};
    double wrapped{std::fmod(angle_rad, two_pi)};
    if (wrapped < 0.0) {
        wrapped += two_pi;
    }
    return wrapped == two_pi ? 0.0 : wrapped;
}

}  // namespace foc::math

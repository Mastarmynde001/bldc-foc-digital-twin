#include "foc/inverter.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace foc {
namespace {

[[nodiscard]] double current_sign(double current) noexcept {
    if (current > 0.0) {
        return 1.0;
    }
    if (current < 0.0) {
        return -1.0;
    }
    return 0.0;
}

}  // namespace

Inverter::Inverter(double v_dc) noexcept
    : nominal_v_dc_{std::isfinite(v_dc) && v_dc > 0.0 ? v_dc : 24.0} {}

[[nodiscard]] double Inverter::dc_voltage(double time_s) const noexcept {
    constexpr double two_pi{2.0 * std::numbers::pi};
    const double ripple_phase{two_pi * ripple_frequency_hz_ * time_s};
    return std::max(0.0, nominal_v_dc_ + ripple_amplitude_v_ * std::sin(ripple_phase));
}

[[nodiscard]] PhaseABC Inverter::apply_pwm(double time_s, const DutyABC& duties,
                                           const PhaseABC& i_abc) const noexcept {
    const double bus_voltage{dc_voltage(time_s)};
    PhaseABC voltages{
        (duties.a - 0.5) * bus_voltage - dead_time_v_ * current_sign(i_abc.a),
        (duties.b - 0.5) * bus_voltage - dead_time_v_ * current_sign(i_abc.b),
        (duties.c - 0.5) * bus_voltage - dead_time_v_ * current_sign(i_abc.c)};
    if (phase_a_open_) {
        voltages.a = 0.0;
    }
    if (phase_b_open_) {
        voltages.b = 0.0;
    }
    if (phase_c_open_) {
        voltages.c = 0.0;
    }
    return voltages;
}

void Inverter::set_dc_ripple(double amplitude_v, double freq_hz) noexcept {
    if (std::isfinite(amplitude_v) && std::isfinite(freq_hz) && freq_hz >= 0.0) {
        ripple_amplitude_v_ = amplitude_v;
        ripple_frequency_hz_ = freq_hz;
    }
}

void Inverter::set_dead_time_volts(double v_dt) noexcept {
    if (std::isfinite(v_dt) && v_dt >= 0.0) {
        dead_time_v_ = v_dt;
    }
}

void Inverter::set_phase_open(std::uint8_t phase_idx, bool is_open) noexcept {
    switch (phase_idx) {
        case 0U:
            phase_a_open_ = is_open;
            break;
        case 1U:
            phase_b_open_ = is_open;
            break;
        case 2U:
            phase_c_open_ = is_open;
            break;
        default:
            break;
    }
}

}  // namespace foc

#pragma once

#include <cstdint>

#include "foc/types.hpp"

namespace foc {

class Inverter {
public:
    explicit Inverter(double v_dc) noexcept;

    [[nodiscard]] PhaseABC apply_pwm(double time_s, const DutyABC& duties,
                                     const PhaseABC& i_abc) const noexcept;
    void set_dc_ripple(double amplitude_v, double freq_hz) noexcept;
    void set_dead_time_volts(double v_dt) noexcept;
    void set_phase_open(std::uint8_t phase_idx, bool is_open) noexcept;
    [[nodiscard]] double dc_voltage(double time_s) const noexcept;

private:
    double nominal_v_dc_{24.0};
    double ripple_amplitude_v_{0.0};
    double ripple_frequency_hz_{0.0};
    double dead_time_v_{0.0};
    bool phase_a_open_{false};
    bool phase_b_open_{false};
    bool phase_c_open_{false};
};

}  // namespace foc

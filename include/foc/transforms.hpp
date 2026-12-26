#pragma once

#include "foc/types.hpp"

namespace foc::math {

[[nodiscard]] AlphaBeta clarke(const PhaseABC& phase_abc) noexcept;
[[nodiscard]] PhaseABC inv_clarke(const AlphaBeta& alpha_beta) noexcept;
[[nodiscard]] DQFrame park(const AlphaBeta& alpha_beta, double theta_e) noexcept;
[[nodiscard]] AlphaBeta inv_park(const DQFrame& dq, double theta_e) noexcept;
[[nodiscard]] DutyABC svpwm_modulate(const AlphaBeta& v_ab, double v_dc) noexcept;
[[nodiscard]] DQFrame saturate_dq_voltage(const DQFrame& v_dq, double v_dc) noexcept;
[[nodiscard]] double wrap_angle_2pi(double angle_rad) noexcept;

}  // namespace foc::math

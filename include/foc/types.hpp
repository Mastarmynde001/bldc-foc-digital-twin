#pragma once

#include <cstdint>

namespace foc {

struct PhaseABC {
    double a{0.0};
    double b{0.0};
    double c{0.0};
};

struct AlphaBeta {
    double alpha{0.0};
    double beta{0.0};
};

struct DQFrame {
    double d{0.0};
    double q{0.0};
};

struct DutyABC {
    double a{0.5};
    double b{0.5};
    double c{0.5};
};

struct MotorParams {
    double R_s{0.18};
    double L_d{0.00025};
    double L_q{0.00025};
    double lambda_m{0.014};
    std::uint8_t pole_pairs{7U};
    double J{1.2e-4};
    double B{1.5e-4};
    double v_dc{24.0};
    double i_max{15.0};

    [[nodiscard]] constexpr bool is_valid() const noexcept {
        return R_s > 0.0 && L_d > 0.0 && L_q > 0.0 && lambda_m > 0.0 &&
               pole_pairs > 0U && J > 0.0 && B >= 0.0 && v_dc > 0.0 &&
               i_max > 0.0;
    }
};

struct TelemetryFrame {
    double timestamp_s{0.0};
    PhaseABC i_abc{};
    DQFrame i_dq{};
    DQFrame i_dq_ref{};
    DQFrame v_dq_cmd{};
    DutyABC duties_abc{};
    double omega_m_true{0.0};
    double omega_m_est{0.0};
    double theta_e_true{0.0};
    double theta_e_est{0.0};
    double torque_e{0.0};
};

}  // namespace foc

#pragma once

#include "foc/pi_controller.hpp"
#include "foc/types.hpp"

namespace foc {

struct ObserverEstimate {
    double theta_e{0.0};
    double omega_e{0.0};
    double e_alpha{0.0};
    double e_beta{0.0};
};

struct SMOConfig {
    double k_smo{20.0};
    double phi{0.1};
    double omega_lpf{3141.592653589793};
    double pll_kp{30.0};
    double pll_ki{1000.0};
    double omega_limit{12566.370614359172};
};

class SMOObserver {
public:
    explicit SMOObserver(SMOConfig config = {}) noexcept;

    [[nodiscard]] ObserverEstimate step(const AlphaBeta& applied_voltage,
                                        const AlphaBeta& measured_current,
                                        double resistance, double inductance,
                                        double dt) noexcept;
    void reset(double initial_angle = 0.0) noexcept;
    [[nodiscard]] const ObserverEstimate& estimate() const noexcept;

private:
    SMOConfig config_{};
    PIController pll_{};
    AlphaBeta current_estimate_{};
    AlphaBeta switching_lpf_{};
    ObserverEstimate estimate_{};
    double theta_unwrapped_{0.0};
};

}  // namespace foc

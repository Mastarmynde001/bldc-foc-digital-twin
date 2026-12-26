#pragma once

#include "foc/types.hpp"

namespace foc {

struct MotorState {
    double i_d{0.0};
    double i_q{0.0};
    double omega_m{0.0};
    double theta_m{0.0};
};

class PMSMPlant {
public:
    explicit PMSMPlant(MotorParams params = {}) noexcept;

    [[nodiscard]] PhaseABC step(double dt, const PhaseABC& v_abc) noexcept;
    void set_load_torque(double load_torque) noexcept;
    void set_resistance_multiplier(double multiplier) noexcept;
    void reset(const MotorState& state = {}) noexcept;

    [[nodiscard]] const MotorState& state() const noexcept;
    [[nodiscard]] double theta_e() const noexcept;
    [[nodiscard]] double omega_e() const noexcept;
    [[nodiscard]] double torque_e() const noexcept;
    [[nodiscard]] const MotorParams& params() const noexcept;

private:
    struct Derivative {
        double i_d{0.0};
        double i_q{0.0};
        double omega_m{0.0};
        double theta_m{0.0};
    };

    [[nodiscard]] Derivative derivative(const MotorState& state,
                                        const DQFrame& voltage) const noexcept;
    [[nodiscard]] double torque_for(const MotorState& state) const noexcept;

    MotorParams params_{};
    MotorState state_{};
    double load_torque_{0.0};
    double resistance_multiplier_{1.0};
};

}  // namespace foc

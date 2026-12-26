#pragma once

#include "foc/types.hpp"

namespace foc {

class PIController {
public:
    explicit PIController(double kp = 0.0, double ki = 0.0) noexcept;

    void set_gains(double kp, double ki) noexcept;
    [[nodiscard]] double step(double error, double dt, double lower_limit,
                              double upper_limit) noexcept;
    void reset() noexcept;
    [[nodiscard]] double integral_state() const noexcept;
    [[nodiscard]] double kp() const noexcept;
    [[nodiscard]] double ki() const noexcept;

private:
    double kp_{0.0};
    double ki_{0.0};
    double integral_state_{0.0};
};

}  // namespace foc

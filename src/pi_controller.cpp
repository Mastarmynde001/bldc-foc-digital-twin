#include "foc/pi_controller.hpp"

#include <algorithm>
#include <cmath>

namespace foc {

PIController::PIController(double kp, double ki) noexcept : kp_{kp}, ki_{ki} {}

void PIController::set_gains(double kp, double ki) noexcept {
    kp_ = kp;
    ki_ = ki;
}

[[nodiscard]] double PIController::step(double error, double dt, double lower_limit,
                                        double upper_limit) noexcept {
    if (!(lower_limit <= upper_limit)) {
        return kp_ * error + integral_state_;
    }
    if (dt > 0.0) {
        const double candidate_integral{integral_state_ + ki_ * error * dt};
        const double candidate_output{kp_ * error + candidate_integral};
        const bool drives_further_high{candidate_output > upper_limit && error > 0.0};
        const bool drives_further_low{candidate_output < lower_limit && error < 0.0};
        if (!drives_further_high && !drives_further_low) {
            integral_state_ = candidate_integral;
        }
    }

    const double output{kp_ * error + integral_state_};
    if (std::isnan(output)) {
        return 0.0;
    }
    return std::clamp(output, lower_limit, upper_limit);
}

void PIController::reset() noexcept {
    integral_state_ = 0.0;
}

[[nodiscard]] double PIController::integral_state() const noexcept {
    return integral_state_;
}

[[nodiscard]] double PIController::kp() const noexcept {
    return kp_;
}

[[nodiscard]] double PIController::ki() const noexcept {
    return ki_;
}

}  // namespace foc

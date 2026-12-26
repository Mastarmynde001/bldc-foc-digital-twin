#include "foc/transforms.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>

namespace {

[[nodiscard]] bool check_reconstruction() {
    constexpr int sample_count{10000};
    constexpr double amplitude{0.73};
    constexpr double two_pi{2.0 * std::numbers::pi};
    double max_error{0.0};

    for (int i{0}; i < sample_count; ++i) {
        const double angle{two_pi * static_cast<double>(i) /
                           static_cast<double>(sample_count)};
        const foc::PhaseABC phase{
            amplitude * std::cos(angle),
            amplitude * std::cos(angle - two_pi / 3.0),
            amplitude * std::cos(angle + two_pi / 3.0)};
        const foc::AlphaBeta stationary{foc::math::clarke(phase)};
        const foc::DQFrame rotating{foc::math::park(stationary, angle)};
        const foc::AlphaBeta reconstructed_ab{foc::math::inv_park(rotating, angle)};
        const foc::PhaseABC reconstructed{foc::math::inv_clarke(reconstructed_ab)};
        max_error = std::max({max_error,
                              std::abs(reconstructed.a - phase.a),
                              std::abs(reconstructed.b - phase.b),
                              std::abs(reconstructed.c - phase.c)});
    }

    if (max_error >= 1.0e-12) {
        std::cerr << "VG-01 failed: maximum reconstruction error = " << max_error << '\n';
        return false;
    }
    std::cout << "VG-01 passed: maximum reconstruction error = " << max_error << '\n';
    return true;
}

[[nodiscard]] bool check_svpwm() {
    constexpr double dc_bus{24.0};
    constexpr int modulation_steps{230};
    constexpr int samples_per_sector{120};
    constexpr double modulation_max{1.15};
    constexpr double sector_width{std::numbers::pi / 3.0};
    constexpr double relative_tolerance{0.001};

    for (int modulation_step{0}; modulation_step <= modulation_steps;
         ++modulation_step) {
        const double modulation_index{
            modulation_max * static_cast<double>(modulation_step) /
            static_cast<double>(modulation_steps)};
        const double reference_magnitude{modulation_index * dc_bus / 2.0};

        for (int sector{0}; sector < 6; ++sector) {
            for (int sample{0}; sample < samples_per_sector; ++sample) {
                const double angle{static_cast<double>(sector) * sector_width +
                                   sector_width * static_cast<double>(sample) /
                                       static_cast<double>(samples_per_sector)};
                const foc::AlphaBeta reference{
                    reference_magnitude * std::cos(angle),
                    reference_magnitude * std::sin(angle)};
                const foc::DutyABC duties{foc::math::svpwm_modulate(reference, dc_bus)};
                if (duties.a < 0.0 || duties.a > 1.0 || duties.b < 0.0 ||
                    duties.b > 1.0 || duties.c < 0.0 || duties.c > 1.0) {
                    std::cerr << "VG-02 failed: duty outside [0, 1]\n";
                    return false;
                }

                const foc::PhaseABC phase_reference{foc::math::inv_clarke(reference)};
                const double line_ab_error{
                    std::abs((duties.a - duties.b) * dc_bus -
                             (phase_reference.a - phase_reference.b))};
                const double line_bc_error{
                    std::abs((duties.b - duties.c) * dc_bus -
                             (phase_reference.b - phase_reference.c))};
                const double line_ca_error{
                    std::abs((duties.c - duties.a) * dc_bus -
                             (phase_reference.c - phase_reference.a))};
                const double max_line_error{
                    std::max({line_ab_error, line_bc_error, line_ca_error})};
                const double tolerance{std::max(1.0e-12,
                                                relative_tolerance *
                                                    reference_magnitude)};
                if (max_line_error > tolerance) {
                    std::cerr << "VG-02 failed: line voltage error = "
                              << max_line_error << " V at modulation index "
                              << modulation_index << '\n';
                    return false;
                }
            }
        }
    }

    std::cout << "VG-02 passed: duty bounds and line voltages hold through m=1.15\n";
    return true;
}

[[nodiscard]] bool check_supporting_transforms() {
    constexpr double dc_bus{24.0};
    const foc::DQFrame saturated{
        foc::math::saturate_dq_voltage(foc::DQFrame{20.0, 20.0}, dc_bus)};
    const double voltage_limit{dc_bus / std::sqrt(3.0)};
    if (std::hypot(saturated.d, saturated.q) > voltage_limit + 1.0e-12) {
        std::cerr << "DQ voltage saturation exceeded the linear SVPWM limit\n";
        return false;
    }

    constexpr double two_pi{2.0 * std::numbers::pi};
    const double wrapped{foc::math::wrap_angle_2pi(-0.25 * two_pi)};
    if (wrapped < 0.0 || wrapped >= two_pi ||
        std::abs(wrapped - 0.75 * two_pi) > 1.0e-12) {
        std::cerr << "Angle wrapping failed\n";
        return false;
    }
    return true;
}

}  // namespace

int main() {
    const bool passed{check_reconstruction() && check_svpwm() &&
                      check_supporting_transforms()};
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}

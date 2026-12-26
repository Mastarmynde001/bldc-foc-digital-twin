#include "foc/inverter.hpp"
#include "foc/pmsm_plant.hpp"
#include "foc/transforms.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

[[nodiscard]] bool test_torque_constant() {
    foc::MotorParams params{};
    params.pole_pairs = 7U;
    params.L_d = 0.0002;
    params.L_q = 0.0003;
    foc::PMSMPlant plant{params};
    constexpr double iq{2.0};
    plant.reset(foc::MotorState{0.0, iq, 0.0, 0.0});
    const double measured_constant{plant.torque_e() / iq};
    const double expected_constant{1.5 * static_cast<double>(params.pole_pairs) *
                                   params.lambda_m};
    if (std::abs(measured_constant - expected_constant) >= 1.0e-12) {
        std::cerr << "Torque constant check failed\n";
        return false;
    }
    return true;
}

[[nodiscard]] bool test_free_spin_energy_balance() {
    foc::PMSMPlant plant{};
    constexpr double initial_speed{100.0};
    constexpr double dt{1.0e-6};
    plant.reset(foc::MotorState{0.0, 0.0, initial_speed, 0.0});
    const double initial_energy{0.5 * plant.params().J * initial_speed * initial_speed};
    const double electrical_speed{
        static_cast<double>(plant.params().pole_pairs) * initial_speed};
    const foc::DQFrame back_emf_voltage{
        0.0, electrical_speed * plant.params().lambda_m};
    const foc::AlphaBeta voltage_ab{
        foc::math::inv_park(back_emf_voltage, plant.theta_e())};
    const foc::PhaseABC phase_voltage{foc::math::inv_clarke(voltage_ab)};
    static_cast<void>(plant.step(dt, phase_voltage));
    const double final_speed{plant.state().omega_m};
    const double final_energy{0.5 * plant.params().J * final_speed * final_speed};
    const double expected_speed{initial_speed * std::exp(-plant.params().B * dt /
                                                         plant.params().J)};
    const double expected_energy{0.5 * plant.params().J * expected_speed * expected_speed};
    const double energy_error{std::abs((final_energy - initial_energy) -
                                       (expected_energy - initial_energy))};
    if (energy_error > 1.0e-12) {
        std::cerr << "Mechanical free-spin energy balance check failed\n";
        return false;
    }
    return true;
}

[[nodiscard]] bool test_open_phase_gating() {
    foc::Inverter inverter{24.0};
    const foc::DutyABC duties{0.8, 0.3, 0.6};
    const foc::PhaseABC currents{1.0, -1.0, 0.0};
    inverter.set_dead_time_volts(0.0);
    inverter.set_phase_open(1U, true);
    const foc::PhaseABC voltage{inverter.apply_pwm(0.0, duties, currents)};
    if (std::abs(voltage.b) > 1.0e-15 || std::abs(voltage.a - 7.2) > 1.0e-12 ||
        std::abs(voltage.c - 2.4) > 1.0e-12) {
        std::cerr << "Inverter open-phase gating check failed\n";
        return false;
    }
    return true;
}

}  // namespace

int main() {
    const bool passed{test_torque_constant() && test_free_spin_energy_balance() &&
                      test_open_phase_gating()};
    if (passed) {
        std::cout << "Plant and inverter tests passed\n";
    }
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}

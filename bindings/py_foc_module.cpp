#include "foc/transforms.hpp"
#include "foc/foc_controller.hpp"
#include "foc/inverter.hpp"
#include "foc/pmsm_plant.hpp"

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <cstdint>
#include <vector>

namespace py = pybind11;

namespace {

class FOCSimulator {
public:
    explicit FOCSimulator(foc::MotorParams motor = {})
        : motor_{motor}, controller_{motor}, plant_{motor}, inverter_{motor.v_dc} {}

    void set_control_mode(foc::ControlMode mode) noexcept {
        controller_.set_control_mode(mode);
    }

    void set_feedback_source(foc::FeedbackSource source) noexcept {
        controller_.set_feedback_source(source);
    }

    void set_current_reference(const foc::DQFrame& reference) noexcept {
        controller_.set_current_reference(reference);
    }

    void set_velocity_reference(double rpm) noexcept {
        constexpr double rpm_to_rad_s{0.10471975511965977};
        controller_.set_velocity_reference(rpm * rpm_to_rad_s);
    }

    void set_velocity_gains(double kp, double ki) noexcept {
        controller_.set_velocity_gains(kp, ki);
    }

    void set_observer_gains(double switching_gain, double boundary_layer,
                            double lpf_bandwidth, double pll_kp,
                            double pll_ki) noexcept {
        foc::SMOConfig config{};
        config.k_smo = switching_gain;
        config.phi = boundary_layer;
        config.omega_lpf = lpf_bandwidth;
        config.pll_kp = pll_kp;
        config.pll_ki = pll_ki;
        controller_.set_observer_config(config);
    }

    void set_open_loop_vf(double rpm, double volts_per_rad_s) noexcept {
        constexpr double rpm_to_rad_s{0.10471975511965977};
        const double omega_m{rpm * rpm_to_rad_s};
        controller_.set_open_loop_vf(
            omega_m * static_cast<double>(motor_.pole_pairs), volts_per_rad_s);
    }

    void set_load_torque(double torque) noexcept {
        plant_.set_load_torque(torque);
    }

    void set_resistance_multiplier(double multiplier) noexcept {
        plant_.set_resistance_multiplier(multiplier);
    }

    void set_dc_ripple(double amplitude_v, double frequency_hz) noexcept {
        inverter_.set_dc_ripple(amplitude_v, frequency_hz);
    }

    void set_phase_open(std::uint8_t phase_idx, bool is_open) noexcept {
        inverter_.set_phase_open(phase_idx, is_open);
    }

    [[nodiscard]] foc::TelemetryFrame step() {
        constexpr double controller_dt{50.0e-6};
        constexpr double plant_dt{10.0e-6};
        constexpr std::uint32_t substeps{5U};
        const double timestamp{elapsed_s_};
        const foc::DutyABC duties{controller_.step(
            timestamp, phase_currents_, plant_.theta_e(), plant_.state().omega_m,
            controller_dt)};
        for (std::uint32_t i{0U}; i < substeps; ++i) {
            const foc::PhaseABC voltage{inverter_.apply_pwm(
                elapsed_s_, duties, phase_currents_)};
            phase_currents_ = plant_.step(plant_dt, voltage);
            elapsed_s_ += plant_dt;
        }
        return controller_.telemetry();
    }

    [[nodiscard]] std::vector<foc::TelemetryFrame> run_simulation(double duration_s) {
        std::vector<foc::TelemetryFrame> frames{};
        if (!(duration_s > 0.0) || !std::isfinite(duration_s)) {
            return frames;
        }
        const double requested_ticks{duration_s / 50.0e-6};
        const auto tick_count{static_cast<std::uint64_t>(std::ceil(requested_ticks))};
        frames.reserve(static_cast<std::size_t>(tick_count));
        for (std::uint64_t i{0U}; i < tick_count; ++i) {
            frames.push_back(step());
        }
        return frames;
    }

    [[nodiscard]] double time_s() const noexcept {
        return elapsed_s_;
    }

    [[nodiscard]] double velocity_integral_state() const noexcept {
        return controller_.velocity_integral_state();
    }

    [[nodiscard]] foc::ObserverEstimate observer_estimate() const noexcept {
        return controller_.observer_estimate();
    }

private:
    foc::MotorParams motor_{};
    foc::FOCController controller_;
    foc::PMSMPlant plant_;
    foc::Inverter inverter_;
    foc::PhaseABC phase_currents_{};
    double elapsed_s_{0.0};
};

}  // namespace

PYBIND11_MODULE(foc_sim, module) {
    module.doc() = "Python bindings for the BLDC FOC digital twin core";

    py::class_<foc::PhaseABC>(module, "PhaseABC")
        .def(py::init<>())
        .def_readwrite("a", &foc::PhaseABC::a)
        .def_readwrite("b", &foc::PhaseABC::b)
        .def_readwrite("c", &foc::PhaseABC::c);
    py::class_<foc::AlphaBeta>(module, "AlphaBeta")
        .def(py::init<>())
        .def_readwrite("alpha", &foc::AlphaBeta::alpha)
        .def_readwrite("beta", &foc::AlphaBeta::beta);
    py::class_<foc::DQFrame>(module, "DQFrame")
        .def(py::init<>())
        .def(py::init<double, double>(), py::arg("d"), py::arg("q"))
        .def_readwrite("d", &foc::DQFrame::d)
        .def_readwrite("q", &foc::DQFrame::q);
    py::class_<foc::DutyABC>(module, "DutyABC")
        .def(py::init<>())
        .def_readwrite("a", &foc::DutyABC::a)
        .def_readwrite("b", &foc::DutyABC::b)
        .def_readwrite("c", &foc::DutyABC::c);
    py::class_<foc::MotorParams>(module, "MotorParams")
        .def(py::init<>())
        .def_readwrite("R_s", &foc::MotorParams::R_s)
        .def_readwrite("L_d", &foc::MotorParams::L_d)
        .def_readwrite("L_q", &foc::MotorParams::L_q)
        .def_readwrite("lambda_m", &foc::MotorParams::lambda_m)
        .def_readwrite("pole_pairs", &foc::MotorParams::pole_pairs)
        .def_readwrite("J", &foc::MotorParams::J)
        .def_readwrite("B", &foc::MotorParams::B)
        .def_readwrite("v_dc", &foc::MotorParams::v_dc)
        .def_readwrite("i_max", &foc::MotorParams::i_max);
    py::class_<foc::TelemetryFrame>(module, "TelemetryFrame")
        .def(py::init<>())
        .def_readonly("timestamp_s", &foc::TelemetryFrame::timestamp_s)
        .def_readonly("i_abc", &foc::TelemetryFrame::i_abc)
        .def_readonly("i_dq", &foc::TelemetryFrame::i_dq)
        .def_readonly("i_dq_ref", &foc::TelemetryFrame::i_dq_ref)
        .def_readonly("v_dq_cmd", &foc::TelemetryFrame::v_dq_cmd)
        .def_readonly("duties_abc", &foc::TelemetryFrame::duties_abc)
        .def_readonly("omega_m_true", &foc::TelemetryFrame::omega_m_true)
        .def_readonly("omega_m_est", &foc::TelemetryFrame::omega_m_est)
        .def_readonly("theta_e_true", &foc::TelemetryFrame::theta_e_true)
        .def_readonly("theta_e_est", &foc::TelemetryFrame::theta_e_est)
        .def_readonly("torque_e", &foc::TelemetryFrame::torque_e);
    py::class_<foc::ObserverEstimate>(module, "ObserverEstimate")
        .def_readonly("theta_e", &foc::ObserverEstimate::theta_e)
        .def_readonly("omega_e", &foc::ObserverEstimate::omega_e)
        .def_readonly("e_alpha", &foc::ObserverEstimate::e_alpha)
        .def_readonly("e_beta", &foc::ObserverEstimate::e_beta);
    py::enum_<foc::FeedbackSource>(module, "FeedbackSource")
        .value("Encoder", foc::FeedbackSource::Encoder)
        .value("SensorlessSMO", foc::FeedbackSource::SensorlessSMO);
    py::enum_<foc::ControlMode>(module, "ControlMode")
        .value("OpenLoopVF", foc::ControlMode::OpenLoopVF)
        .value("CurrentDQ", foc::ControlMode::CurrentDQ)
        .value("Velocity", foc::ControlMode::Velocity);
    py::class_<FOCSimulator>(module, "FOCSimulator")
        .def(py::init<foc::MotorParams>(), py::arg("motor") = foc::MotorParams{})
        .def("set_control_mode", &FOCSimulator::set_control_mode)
        .def("set_feedback_source", &FOCSimulator::set_feedback_source)
        .def("set_current_reference", &FOCSimulator::set_current_reference)
        .def("set_velocity_reference", &FOCSimulator::set_velocity_reference)
        .def("set_velocity_gains", &FOCSimulator::set_velocity_gains)
        .def("set_observer_gains", &FOCSimulator::set_observer_gains)
        .def("set_open_loop_vf", &FOCSimulator::set_open_loop_vf)
        .def("set_load_torque", &FOCSimulator::set_load_torque)
        .def("set_resistance_multiplier", &FOCSimulator::set_resistance_multiplier)
        .def("set_dc_ripple", &FOCSimulator::set_dc_ripple)
        .def("set_phase_open", &FOCSimulator::set_phase_open)
        .def("step", &FOCSimulator::step)
        .def("run_simulation", &FOCSimulator::run_simulation)
        .def_property_readonly("time_s", &FOCSimulator::time_s)
        .def_property_readonly("velocity_integral_state",
                               &FOCSimulator::velocity_integral_state)
        .def_property_readonly("observer_estimate", &FOCSimulator::observer_estimate);
    py::class_<foc::FOCController>(module, "FOCController")
        .def(py::init<foc::MotorParams, double>(), py::arg("motor") = foc::MotorParams{},
             py::arg("current_loop_bandwidth_rad_s") = 6283.185307179586)
        .def("step", &foc::FOCController::step, py::arg("time_s"),
             py::arg("phase_currents"), py::arg("encoder_theta_e"),
             py::arg("encoder_omega_m"), py::arg("dt") = 50.0e-6)
        .def("set_feedback_source", &foc::FOCController::set_feedback_source)
        .def("set_control_mode", &foc::FOCController::set_control_mode)
        .def("set_current_reference", &foc::FOCController::set_current_reference)
        .def("set_velocity_reference", &foc::FOCController::set_velocity_reference)
        .def("set_velocity_gains", &foc::FOCController::set_velocity_gains)
        .def("set_open_loop_vf", &foc::FOCController::set_open_loop_vf)
        .def("telemetry", &foc::FOCController::telemetry);

    module.def("clarke", &foc::math::clarke);
    module.def("inv_clarke", &foc::math::inv_clarke);
    module.def("park", &foc::math::park);
    module.def("inv_park", &foc::math::inv_park);
    module.def("svpwm_modulate", &foc::math::svpwm_modulate);
    module.def("wrap_angle_2pi", &foc::math::wrap_angle_2pi);
}

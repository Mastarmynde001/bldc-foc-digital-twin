#include "foc/foc_controller.hpp"
#include "foc/inverter.hpp"
#include "foc/pmsm_plant.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace {

struct FocWasmTelemetry {
    double t{0.0};
    double omega_mech{0.0};
    double omega_ref{0.0};
    double theta_e{0.0};
    double theta_hat{0.0};
    double i_d{0.0};
    double i_q{0.0};
    double i_a{0.0};
    double i_b{0.0};
    double i_c{0.0};
    double v_d{0.0};
    double v_q{0.0};
    double torque_e{0.0};
    double load_torque{0.0};
    double smo_enabled{0.0};
};

static_assert(std::is_standard_layout_v<FocWasmTelemetry>);
static_assert(std::is_trivially_copyable_v<FocWasmTelemetry>);
static_assert(sizeof(FocWasmTelemetry) == 15U * sizeof(double));

class FocWasmSim {
public:
    explicit FocWasmSim(foc::MotorParams motor = {}) noexcept
        : motor_{motor}, controller_{motor}, plant_{motor}, inverter_{motor.v_dc} {
        update_telemetry();
    }

    void reset() noexcept {
        controller_ = foc::FOCController{motor_};
        plant_.reset(foc::MotorState{});
        plant_.set_load_torque(0.0);
        load_torque_ = 0.0;
        inverter_.set_dc_ripple(0.0, 0.0);
        inverter_.set_dead_time_volts(0.0);
        inverter_.set_phase_open(0U, false);
        inverter_.set_phase_open(1U, false);
        inverter_.set_phase_open(2U, false);
        phase_currents_ = foc::PhaseABC{};
        duty_ = foc::DutyABC{};
        elapsed_s_ = 0.0;
        plant_step_count_ = 0U;
        sensorless_enabled_ = false;
        update_telemetry();
    }

    void set_speed_ref(double omega_ref) noexcept {
        controller_.set_velocity_reference(omega_ref);
        controller_.set_control_mode(foc::ControlMode::Velocity);
    }

    void set_load_torque(double torque_l) noexcept {
        load_torque_ = torque_l;
        plant_.set_load_torque(torque_l);
    }

    void set_pi_gains(double kp_i, double ki_i, double kp_w,
                      double ki_w) noexcept {
        controller_.set_current_gains(kp_i, ki_i);
        controller_.set_velocity_gains(kp_w, ki_w);
    }

    void set_sensorless_mode(bool enabled) noexcept {
        sensorless_enabled_ = enabled;
        controller_.set_feedback_source(
            enabled ? foc::FeedbackSource::SensorlessSMO
                    : foc::FeedbackSource::Encoder);
    }

    [[nodiscard]] int step_batch(int substeps, double dt) noexcept {
        if (substeps <= 0 || !(dt > 0.0) || !std::isfinite(dt)) {
            return 0;
        }

        constexpr std::uint32_t controller_divider{5U};
        constexpr double controller_period_scale{5.0};
        for (int i{0}; i < substeps; ++i) {
            if (plant_step_count_ % controller_divider == 0U) {
                duty_ = controller_.step(
                    elapsed_s_, phase_currents_, plant_.theta_e(),
                    plant_.state().omega_m, dt * controller_period_scale);
            }

            const foc::PhaseABC voltage{
                inverter_.apply_pwm(elapsed_s_, duty_, phase_currents_)};
            phase_currents_ = plant_.step(dt, voltage);
            elapsed_s_ += dt;
            ++plant_step_count_;
        }
        update_telemetry();
        return substeps;
    }

    [[nodiscard]] const FocWasmTelemetry* telemetry() const noexcept {
        return &telemetry_;
    }

private:
    void update_telemetry() noexcept {
        const foc::MotorState& state{plant_.state()};
        const foc::TelemetryFrame& control{controller_.telemetry()};
        telemetry_.t = elapsed_s_;
        telemetry_.omega_mech = state.omega_m;
        telemetry_.omega_ref = controller_.velocity_reference();
        telemetry_.theta_e = plant_.theta_e();
        telemetry_.theta_hat = controller_.observer_estimate().theta_e;
        telemetry_.i_d = state.i_d;
        telemetry_.i_q = state.i_q;
        telemetry_.i_a = phase_currents_.a;
        telemetry_.i_b = phase_currents_.b;
        telemetry_.i_c = phase_currents_.c;
        telemetry_.v_d = control.v_dq_cmd.d;
        telemetry_.v_q = control.v_dq_cmd.q;
        telemetry_.torque_e = plant_.torque_e();
        telemetry_.load_torque = load_torque_;
        telemetry_.smo_enabled = sensorless_enabled_ ? 1.0 : 0.0;
    }

    foc::MotorParams motor_{};
    foc::FOCController controller_;
    foc::PMSMPlant plant_;
    foc::Inverter inverter_;
    foc::PhaseABC phase_currents_{};
    foc::DutyABC duty_{};
    FocWasmTelemetry telemetry_{};
    double elapsed_s_{0.0};
    double load_torque_{0.0};
    std::uint32_t plant_step_count_{0U};
    bool sensorless_enabled_{false};
};

}  // namespace

extern "C" {

[[nodiscard]] FocWasmSim* foc_wasm_create() noexcept {
    return new FocWasmSim{};
}

void foc_wasm_destroy(FocWasmSim* simulator) noexcept {
    delete simulator;
}

void foc_wasm_reset(FocWasmSim* simulator) noexcept {
    if (simulator != nullptr) {
        simulator->reset();
    }
}

void foc_wasm_set_speed_ref(FocWasmSim* simulator, double omega_ref) noexcept {
    if (simulator != nullptr) {
        simulator->set_speed_ref(omega_ref);
    }
}

void foc_wasm_set_load_torque(FocWasmSim* simulator, double torque_l) noexcept {
    if (simulator != nullptr) {
        simulator->set_load_torque(torque_l);
    }
}

void foc_wasm_set_pi_gains(FocWasmSim* simulator, double kp_i, double ki_i,
                           double kp_w, double ki_w) noexcept {
    if (simulator != nullptr) {
        simulator->set_pi_gains(kp_i, ki_i, kp_w, ki_w);
    }
}

void foc_wasm_set_sensorless_mode(FocWasmSim* simulator, bool enabled) noexcept {
    if (simulator != nullptr) {
        simulator->set_sensorless_mode(enabled);
    }
}

[[nodiscard]] int foc_wasm_step_batch(FocWasmSim* simulator, int substeps,
                                      double dt) noexcept {
    return simulator != nullptr ? simulator->step_batch(substeps, dt) : 0;
}

[[nodiscard]] const double* foc_wasm_telemetry_ptr(
    const FocWasmSim* simulator) noexcept {
    return simulator != nullptr
               ? reinterpret_cast<const double*>(simulator->telemetry())
               : nullptr;
}

[[nodiscard]] std::size_t foc_wasm_telemetry_size() noexcept {
    return sizeof(FocWasmTelemetry) / sizeof(double);
}

}  // extern "C"

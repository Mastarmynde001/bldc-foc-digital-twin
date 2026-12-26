"""Run headless FOC benchmarks and save telemetry plots under docs/assets."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "build"))
import foc_sim


ASSETS = ROOT / "docs" / "assets"
RPM_PER_RAD_S = 60.0 / (2.0 * math.pi)


def records_to_arrays(records: list[foc_sim.TelemetryFrame]) -> dict[str, np.ndarray]:
    return {
        "time": np.asarray([frame.timestamp_s for frame in records]),
        "ia": np.asarray([frame.i_abc.a for frame in records]),
        "ib": np.asarray([frame.i_abc.b for frame in records]),
        "ic": np.asarray([frame.i_abc.c for frame in records]),
        "id": np.asarray([frame.i_dq.d for frame in records]),
        "iq": np.asarray([frame.i_dq.q for frame in records]),
        "id_ref": np.asarray([frame.i_dq_ref.d for frame in records]),
        "iq_ref": np.asarray([frame.i_dq_ref.q for frame in records]),
        "rpm": np.asarray([frame.omega_m_true for frame in records]) * RPM_PER_RAD_S,
        "theta_true": np.asarray([frame.theta_e_true for frame in records]),
        "theta_est": np.asarray([frame.theta_e_est for frame in records]),
        "da": np.asarray([frame.duties_abc.a for frame in records]),
        "db": np.asarray([frame.duties_abc.b for frame in records]),
        "dc": np.asarray([frame.duties_abc.c for frame in records]),
    }


def plotting_motor() -> foc_sim.MotorParams:
    motor = foc_sim.MotorParams()
    motor.v_dc = 48.0
    return motor


def run_step_and_load() -> dict[str, np.ndarray]:
    simulator = foc_sim.FOCSimulator(plotting_motor())
    simulator.set_control_mode(foc_sim.ControlMode.CurrentDQ)
    simulator.set_current_reference(foc_sim.DQFrame())
    simulator.run_simulation(0.01)
    simulator.set_current_reference(foc_sim.DQFrame(d=0.0, q=5.0))
    current_step = simulator.run_simulation(0.03)

    simulator.set_velocity_gains(0.5, 50.0)
    simulator.set_control_mode(foc_sim.ControlMode.Velocity)
    simulator.set_velocity_reference(1500.0)
    speed_ramp = simulator.run_simulation(0.20)
    simulator.set_load_torque(0.5)
    loaded = simulator.run_simulation(0.12)

    start_load_time = loaded[0].timestamp_s if loaded else simulator.time_s
    merged = current_step + speed_ramp + loaded
    arrays = records_to_arrays(merged)
    arrays["load_step_time"] = np.asarray([start_load_time])
    return arrays


def run_sensorless_handoff() -> dict[str, np.ndarray]:
    simulator = foc_sim.FOCSimulator(plotting_motor())
    simulator.set_feedback_source(foc_sim.FeedbackSource.Encoder)
    simulator.set_control_mode(foc_sim.ControlMode.OpenLoopVF)
    simulator.set_open_loop_vf(400.0, 0.0145)
    simulator.run_simulation(0.10)
    simulator.set_feedback_source(foc_sim.FeedbackSource.SensorlessSMO)
    simulator.set_control_mode(foc_sim.ControlMode.Velocity)
    simulator.set_velocity_gains(0.006, 0.12)
    simulator.set_velocity_reference(400.0)
    return records_to_arrays(simulator.run_simulation(0.35))


def save_step_and_load_plot(data: dict[str, np.ndarray]) -> None:
    fig, axes = plt.subplots(4, 1, figsize=(12, 12), sharex=True)
    axes[0].plot(data["time"], data["ia"], label="Ia")
    axes[0].plot(data["time"], data["ib"], label="Ib")
    axes[0].plot(data["time"], data["ic"], label="Ic")
    axes[0].set_ylabel("Current (A)")
    axes[0].legend(ncol=3)

    axes[1].plot(data["time"], data["id"], label="Id")
    axes[1].plot(data["time"], data["iq"], label="Iq")
    axes[1].plot(data["time"], data["id_ref"], "--", label="Id ref")
    axes[1].plot(data["time"], data["iq_ref"], "--", label="Iq ref")
    axes[1].set_ylabel("DQ current (A)")
    axes[1].legend(ncol=4)

    axes[2].plot(data["time"], data["rpm"], color="tab:green")
    axes[2].axvline(float(data["load_step_time"][0]), color="tab:red", linestyle="--",
                    label="0.5 N·m load step")
    axes[2].set_ylabel("Speed (RPM)")
    axes[2].legend()

    axes[3].plot(data["time"], data["da"], label="da")
    axes[3].plot(data["time"], data["db"], label="db")
    axes[3].plot(data["time"], data["dc"], label="dc")
    axes[3].set_ylabel("Duty")
    axes[3].set_xlabel("Time (s)")
    axes[3].legend(ncol=3)
    fig.suptitle("FOC current step and load disturbance")
    fig.tight_layout()
    fig.savefig(ASSETS / "foc_step_and_load.png", dpi=220)
    plt.close(fig)


def save_sensorless_plot(data: dict[str, np.ndarray]) -> None:
    angle_error = (data["theta_est"] - data["theta_true"] + math.pi) % (
        2.0 * math.pi
    ) - math.pi
    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True)
    axes[0].plot(data["time"], data["rpm"], label="Rotor speed")
    axes[0].axhline(400.0, color="tab:green", linestyle="--", label="400 RPM target")
    axes[0].set_ylabel("Speed (RPM)")
    axes[0].legend()

    axes[1].plot(data["time"], data["theta_true"], label="True θe")
    axes[1].plot(data["time"], data["theta_est"], label="Estimated θe", alpha=0.8)
    axes[1].set_ylabel("Angle (rad)")
    axes[1].legend()

    axes[2].plot(data["time"], np.rad2deg(angle_error), label="Angle error")
    axes[2].axhline(3.0, color="tab:red", linestyle="--", label="±3° gate")
    axes[2].axhline(-3.0, color="tab:red", linestyle="--")
    axes[2].set_ylabel("Error (degrees)")
    axes[2].set_xlabel("Time (s)")
    axes[2].legend()
    fig.suptitle("Sensorless SMO handoff")
    fig.tight_layout()
    fig.savefig(ASSETS / "smo_sensorless_handoff.png", dpi=220)
    plt.close(fig)


def main() -> None:
    ASSETS.mkdir(parents=True, exist_ok=True)
    save_step_and_load_plot(run_step_and_load())
    save_sensorless_plot(run_sensorless_handoff())
    print(f"Saved benchmark plots to {ASSETS}")


if __name__ == "__main__":
    main()

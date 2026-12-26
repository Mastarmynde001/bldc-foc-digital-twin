"""Closed-loop acceptance tests VG-03 through VG-06."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "build"))

import foc_sim


RPM_PER_RAD_S = 60.0 / (2.0 * math.pi)


def _rpm(frames: list[foc_sim.TelemetryFrame]) -> np.ndarray:
    return np.asarray([frame.omega_m_true for frame in frames]) * RPM_PER_RAD_S


def _high_voltage_motor() -> foc_sim.MotorParams:
    motor = foc_sim.MotorParams()
    motor.v_dc = 48.0
    return motor


def test_vg03_locked_rotor_current_step() -> None:
    motor = foc_sim.MotorParams()
    motor.J = 1.0e6
    simulator = foc_sim.FOCSimulator(motor)
    simulator.set_control_mode(foc_sim.ControlMode.CurrentDQ)
    simulator.set_current_reference(foc_sim.DQFrame(0.0, 0.0))
    simulator.run_simulation(0.005)

    step_time = simulator.time_s
    simulator.set_current_reference(foc_sim.DQFrame(0.0, 5.0))
    response = simulator.run_simulation(0.008)
    iq = np.asarray([frame.i_dq.q for frame in response])
    elapsed = np.asarray([frame.timestamp_s for frame in response]) - step_time

    rise_indices = np.flatnonzero(iq >= 4.75)
    assert rise_indices.size > 0, "Iq did not reach 95% of its 5 A reference"
    assert elapsed[rise_indices[0]] < 1.5e-3
    assert np.max(iq) <= 5.25, "Current overshoot exceeded 5%"
    assert abs(float(np.mean(iq[-100:])) - 5.0) < 0.01


def test_vg04_velocity_load_step_recovery() -> None:
    simulator = foc_sim.FOCSimulator(_high_voltage_motor())
    simulator.set_control_mode(foc_sim.ControlMode.Velocity)
    simulator.set_velocity_gains(0.5, 50.0)
    simulator.set_velocity_reference(1500.0)
    simulator.run_simulation(0.20)

    simulator.set_load_torque(0.5)
    step_time = simulator.time_s
    recovery = simulator.run_simulation(0.040)
    speed = _rpm(recovery)
    minimum_index = int(np.argmin(speed))
    assert speed[minimum_index] < 1485.0, "Load step did not produce a speed disturbance"
    within_band = np.flatnonzero(
        (np.arange(speed.size) > minimum_index) & (np.abs(speed - 1500.0) <= 15.0)
    )
    assert within_band.size > 0, "Speed did not recover to ±1% within 40 ms"
    assert recovery[int(within_band[0])].timestamp_s - step_time < 0.040
    assert max(abs(frame.i_dq.d) for frame in recovery) < 0.05


def test_vg05_sensorless_smo_lock_in() -> None:
    simulator = foc_sim.FOCSimulator(_high_voltage_motor())
    simulator.set_feedback_source(foc_sim.FeedbackSource.Encoder)
    simulator.set_control_mode(foc_sim.ControlMode.OpenLoopVF)

    for rpm in np.linspace(0.0, 400.0, 41):
        simulator.set_open_loop_vf(float(rpm), 0.0145)
        simulator.run_simulation(0.010)

    simulator.set_feedback_source(foc_sim.FeedbackSource.SensorlessSMO)
    simulator.set_control_mode(foc_sim.ControlMode.Velocity)
    simulator.set_velocity_gains(0.006, 0.12)
    simulator.set_velocity_reference(400.0)
    handoff = simulator.run_simulation(0.350)
    true_angle = np.asarray([frame.theta_e_true for frame in handoff])
    estimated_angle = np.asarray([frame.theta_e_est for frame in handoff])
    angle_error = (estimated_angle - true_angle + math.pi) % (2.0 * math.pi) - math.pi
    steady_error = float(np.max(np.abs(angle_error[-100:])))
    assert steady_error < math.radians(3.0)


def test_vg06_resistance_and_bus_ripple_resilience() -> None:
    simulator = foc_sim.FOCSimulator(_high_voltage_motor())
    simulator.set_control_mode(foc_sim.ControlMode.Velocity)
    simulator.set_velocity_gains(0.08, 2.0)
    simulator.set_velocity_reference(1500.0)
    simulator.set_load_torque(0.3)
    simulator.set_resistance_multiplier(1.3)
    simulator.set_dc_ripple(1.2, 100.0)
    response = simulator.run_simulation(0.50)

    steady_speed = _rpm(response[-200:])
    assert np.all(np.isfinite(steady_speed))
    assert np.max(np.abs(steady_speed - 1500.0)) <= 22.5
    assert math.isfinite(simulator.velocity_integral_state)
    assert abs(simulator.velocity_integral_state) < 100.0

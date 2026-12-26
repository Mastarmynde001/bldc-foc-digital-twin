# BLDC FOC Digital Twin

A C++20 digital twin for a surface and interior PMSM, three phase inverter, and field oriented control loop. The library provides Clarke/Park transforms, SVPWM, an RK4 motor plant, inverter nonidealities, PI control, and a sigmoid sliding mode observer with PLL angle estimation.

## Architecture and timing

```text
FOCSimulator (Python harness)
  ├── FOCController: current PI at 20 kHz (50 μs)
  │     └── velocity PI every tenth tick at 2 kHz (500 μs)
  └── 5 × inverter + RK4 PMSM plant substeps at 100 kHz (10 μs)
```

The plant integrates the electrical and mechanical equations in the rotating frame:

```text
di_d/dt = (v_d − R_s i_d + ω_e L_q i_q) / L_d
di_q/dt = (v_q − R_s i_q − ω_e L_d i_d − ω_e λ_m) / L_q
T_e     = 3/2 p [λ_m i_q + (L_d − L_q) i_d i_q]
dω_m/dt = (T_e − B ω_m − T_load) / J
dθ_m/dt = ω_m,  ω_e = p ω_m
```

## Build and run

```bash
uv venv
uv pip install pybind11 pytest numpy matplotlib
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_PYTHON_BINDINGS=ON \
  -Dpybind11_DIR="$(uv run python -m pybind11 --cmakedir)"
cmake --build build --parallel
uv run python scripts/plot_telemetry.py
```

The Python extension is named `foc_sim`. Plot generation uses Matplotlib's `Agg` backend and writes high resolution PNGs to `docs/assets/`.

## Verification gates

| Gate | Check | Status |
|---|---|---|
| VG-01 | Clarke/Park round trip error below `1e-12` | Native CTest |
| VG-02 | SVPWM duty limits and line voltage sweep | Native CTest |
| VG-03 | Current step rise, overshoot, steady state | Pass |
| VG-04 | Velocity recovery after load step | Pass |
| VG-05 | Sensorless SMO angle lock-in | Pass |
| VG-06 | Resistance drift and DC ripple resilience | Pass |

Run native tests with `ctest --test-dir build --output-on-failure`; run the Python gates with `uv run pytest -v`.

## Running the Live WebAssembly Simulator

With the Emscripten SDK active, build the browser module from the repository root:

```bash
emcmake cmake -B build-wasm && cmake --build build-wasm
```

Serve the `web/` directory locally, then open <http://localhost:8000>:

```bash
python3 -m http.server 8000 -d web
```

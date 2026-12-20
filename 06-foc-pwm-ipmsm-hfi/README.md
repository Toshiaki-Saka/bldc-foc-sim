# 06 - IPMSM Sensorless Startup from Standstill (HFI)

Starts a salient motor (IPMSM, `Ld != Lq`) from standstill at an unknown rotor
angle, runs it up to speed and back to zero, all without a position sensor.

Models `04` / `05` receive the true rotor angle for the first 250 ms. Here the
drive (`SensorlessDrive`) gets the phase currents and nothing else.

Theory: [English](../docs_en/theory/ipmsm-hfi.md) | [日本語](../docs_ja/theory/ipmsm-hfi.md)

## Startup sequence

| Time | State | What happens |
|------|-------|--------------|
| 0–20 ms | `PROBE` | Injects 1 kHz and computes the angle from the mirror component |
| 20–70 ms | `TRACK` | Closes the tracking loop; the angle may still be off by 180° |
| 70–101 ms | `POLARITY` | Two opposite voltage pulses; the larger current marks the N pole |
| 101 ms– | `RUN` | Speed control; HFI at low speed, extended back-EMF at high speed |

If `Lq/Ld` is below 1.1, or the pulses differ by less than 5 %, the drive reports
`state=FAILED`, keeps its output at zero, and the program exits with code 1.

## Build, run, test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./BrushlessDCMotor --theta0 200
ctest --test-dir build -C Release --output-on-failure

pip install -r scripts/requirements.txt
python scripts/plot_startup.py
```

On Windows, `build.ps1` and `run.ps1` do the same as in the other models.

## Options

| Option | Meaning | Default |
|--------|---------|---------|
| `--theta0 <deg>` | Initial electrical angle, unknown to the drive | 120 |
| `--speed <rad/s>` | Top mechanical speed; the sign sets the direction | 150 |
| `--tload <Nm>` | Load step applied at 0.5 s | 1.0 |
| `--noise <A>` | Phase current noise (standard deviation) | 0.1 |
| `--ld <H>` / `--lq <H>` | Inductances, for both motor and controller | 1e-4 / 2e-4 |
| `--ld_sat <x>` | Saturated / unsaturated `Ld`; 1 disables saturation | 0.5 |
| `--vdc <V>` | DC link voltage | 48 |
| `--span <s>` | Simulated time | 2.2 |
| `--csv_out <path>` / `--no_csv` / `--quiet` | Output control | `data/sim_output.csv` |

The options differ from models `01`–`05` because this model is speed controlled
(`--iq_ref`, `--midpoint` and `--decoupling` do not exist; the latter two are
always on).

## Results

Angle errors are electrical degrees, true minus estimated, during `RUN`.

| Condition | Worst error |
|-----------|-------------|
| Default, 24 initial angles | 9.5° |
| `--tload 2` | 19° |
| `--tload 3` | 32° |
| `--tload 4` | 52° |

The worst error occurs right after the load step: the bare rotor inertia is small,
so a 1 Nm step briefly pushes the speed from +5 to about -50 rad/s. The estimator
bandwidth limits how fast it can follow. Treat about 2 Nm as the practical
limit for a sudden load with the default tuning.

## Source files

| File | Role |
|------|------|
| `src/frame.hpp` | dq transform wrappers, mirror matrix |
| `src/ipmsm_model.*` | Motor: saliency, cross-coupling, reluctance torque, saturation |
| `src/rotor_estimator.*` | HFI and extended back-EMF detectors, tracking observer |
| `src/sensorless_drive.*` | Startup sequence, MTPA, speed and current control |
| `src/scenario.hpp` | Test scenario, shared by `main.cpp` and the tests |
| `src/motor_vector_conv.*` | Shared with all models (kept identical) |
| `tests/test_ipmsm_hfi.cpp` | Mirror matrix, motor physics, startup from any angle |

## Limits

`Lq` and the saturation curve are illustrative assumptions, not datasheet values.
Cross-saturation, spatial harmonics and dead time are not modeled, so errors on
real hardware will be larger. The rotor must stand still until `RUN` begins.

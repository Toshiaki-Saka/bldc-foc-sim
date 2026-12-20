# 07 - Sensorless EPS with High-Frequency Injection

Electric power steering without a rotor position sensor. It joins the steering
mechanism and assist map of `05` with the IPMSM and the estimator of `06`.

In `05`, `--sensorless` loses the rotor: during steering the motor turns so slowly
that there is almost no back-EMF. Here the estimator reads the rotor's saliency
instead, which works at any speed including standstill.

Theory: [English](../docs_en/theory/ipmsm-hfi.md) | [日本語](../docs_ja/theory/ipmsm-hfi.md)

## Scenario

1. 0–0.1 s: the drive finds the rotor angle (see the startup sequence in [`06`](../06-foc-pwm-ipmsm-hfi/)).
2. From 0.2 s: the driver torque ramps to +5 Nm and holds.
3. The driver reverses to -5 Nm and holds.

The drive receives the phase currents and the torque command of the assist map.
The steering torque sensor remains; only the rotor position sensor is gone.

## Build, run, test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./EpsGearboxSim
ctest --test-dir build -C Release --output-on-failure

pip install -r scripts/requirements.txt
python scripts/plot_eps.py
```

On Windows, `build.ps1` and `run.ps1` do the same as in the other models.

| Option | Meaning | Default |
|--------|---------|---------|
| `--theta0 <deg>` | Initial electrical angle, unknown to the drive | 120 |
| `--tmax <Nm>` | Driver torque | 5.0 |
| `--ramp <s>` | Ramp time of the driver torque | 1.0 |
| `--steer_start <s>` | Time at which the driver starts steering | 0.2 |
| `--noise <A>` | Phase current noise (standard deviation) | 0.1 |
| `--span <s>` | Simulated time | 5.0 |
| `--csv_out <path>` / `--no_csv` / `--quiet` | Output control | `data/eps_output.csv` |

## Results

Angle errors are electrical degrees during `RUN`.

| Condition | Worst angle error | Assist |
|-----------|-------------------|--------|
| Default, 12 initial angles | 2.1° | within 2 % of the command |
| `--ramp 0.1` (fast steering) | 10° | within 2 % |
| `--tmax 8 --ramp 0.05` (motor up to 128 rad/s) | 17° | correct direction throughout |
| Inductances off by 10 % | 2.0° | within 4 % |
| `--steer_start 0 --ramp 0.1` | 62° at the start, then recovers | briefly up to 0.7 Nm the wrong way |

The last row is the weak spot: the angle is held while the polarity pulses are
applied, so the rotor must not turn during the first 0.1 s.

The inductance error shows up in the torque because about 30 % of the torque at
full assist is reluctance torque, proportional to `Lq - Ld`.

## Source files

| File | Origin |
|------|--------|
| `src/frame.hpp`, `src/ipmsm_model.*`, `src/rotor_estimator.*` | Identical to `06` (checked in CI) |
| `src/sensorless_drive.*` | `06`, with a torque command instead of speed control |
| `src/eps_gearbox_model.*`, `src/eps_controller.*`, `src/eps_sim_params.hpp` | `05` |
| `src/eps_scenario.hpp`, `src/eps_main.cpp` | New: couples everything |
| `tests/test_eps_hfi.cpp` | Assist from unknown angles, reversal, parameter errors |

## Limits

The limits of `06` apply: `Lq` and the saturation curve are illustrative, and
cross-saturation, spatial harmonics and dead time are not modeled
([`08`](../08-foc-pwm-eps-inverter-errors/) adds dead time, [`09`](../09-foc-pwm-eps-fault-detection/) monitoring). The 1 kHz
injection would also be audible in a real vehicle. This is teaching material, not
a safety concept: a real EPS needs monitoring and a safe state for a wrong angle.

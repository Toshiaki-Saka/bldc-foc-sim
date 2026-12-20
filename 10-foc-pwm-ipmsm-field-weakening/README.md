# 10 - Sensorless IPMSM with Field Weakening

Near 640 rad/s the motor of `06` runs out of voltage: its back-EMF uses up what the
48 V supply can deliver. A negative d-axis current weakens the magnet field and lets
it run on, here to 1099 rad/s, still without a position sensor.

Theory: [English](../docs_en/theory/field-weakening.md) | [日本語](../docs_ja/theory/field-weakening.md)

## Build, run, test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./BrushlessDCMotor
./BrushlessDCMotor --no_fw
ctest --test-dir build -C Release --output-on-failure

pip install -r scripts/requirements.txt
python scripts/compare_field_weakening.py
```

On Windows, `build.ps1` and `run.ps1` do the same as in the other models.

| Option | Meaning | Default |
|--------|---------|---------|
| `--speed <rad/s>` | Top speed, sign = direction | 1000 |
| `--tload <Nm>` | Load torque on top of the viscous damping | 0.2 |
| `--no_fw` | Use the controller of `06` | off |
| `--vdc <V>` | DC link voltage | 48 |
| `--psi_error <%>` | Magnet flux of the motor against the controller's value | 0 |

The other options are those of `06`.

## Results

Highest speed, compared with the limit computed from the motor equations for the same
voltage margin and a current of 90 A:

| Load | Reached | Limit |
|------|---------|-------|
| 0.2 Nm | 1099 rad/s (10,500 rpm) | 1108 rad/s |
| 1.0 Nm | 889 rad/s | 894 rad/s |
| 2.0 Nm | 691 rad/s | 692 rad/s |

The controller of `06` stops at about 640 rad/s with 0.2 Nm. At 1000 rad/s the drive
uses 65.9 A, which equals the shortest current vector that can hold this point.

The worst angle error is 2° at 0.2 Nm, 9° at 1 Nm and 18° at 2 Nm. With inductances
or magnet flux off by ±20 % the drive still reaches 1000 rad/s and stops on command.

## What it takes

Adding a negative `id` alone was not enough. Four more changes were needed:

| Problem | Symptom | Remedy |
|---------|---------|--------|
| Both axes shrunk by the same factor at the voltage limit | Stuck at 906 rad/s | Give the d axis the voltage first |
| Current averaged over 1 ms | Current exceeds its limit near 1000 rad/s | Use the instantaneous current while the injection is off |
| Observer too slow for a large negative `id` | Rotor lost near 1030 rad/s | Observer pole 300 instead of 150 rad/s |
| Integrators stopped in both directions, no voltage left for the q axis | Keeps running at speed command zero if the motor data are wrong | Reserve voltage for the q axis, let the integrators unwind |

## Source files

| File | Origin |
|------|--------|
| `src/sensorless_drive.*` | `06`, with the voltage loop and the new voltage limiter |
| `src/scenario.hpp`, `src/main.cpp`, `src/sim_params.hpp` | `06`, adapted |
| `tests/test_field_weakening.cpp` | Operating points and highest speed against theory |
| Everything else | `06` |

## Limits

- At 1099 rad/s the magnet alone induces 68 V between the phases, more than the 48 V
  supply. If the inverter switches off at that speed, its diodes conduct and the motor
  brakes while feeding the supply. The safe state of [`09`](../09-foc-pwm-eps-fault-detection/)
  can therefore not be reused here. The program prints this voltage as `emf_line`, but
  the event itself is not simulated.
- Iron losses, demagnetization of the magnet, dead time and cross-saturation are not
  modeled. `Lq` and the saturation curve are illustrative.

# 08 - Sensorless EPS with Dead Time and Current Sensor Errors

Model `07` assumes a perfect inverter and perfect current sensors. This model
breaks both, shows what happens, and repairs it.

Theory: [English](../docs_en/theory/ipmsm-hfi.md) | [日本語](../docs_ja/theory/ipmsm-hfi.md) (section 8)

## What is imperfect

| Error | Default | Remedy |
|-------|---------|--------|
| Inverter dead time | 1.0 µs, i.e. 1.92 V per phase at 48 V and 40 kHz | Add the lost voltage, chosen by the sign of the current |
| Current sensor offset | +2 / -1.5 / +1 A | Average the sensors for 10 ms at power-up, before any voltage is applied |
| Current sensor gain | +2 / -2 / +1 % | None |
| Resolution and noise | 12 bit over ±150 A, 0.1 A | None |

The injected voltage is only 4 V, so losing 1.92 V is not a small error.

## Build, run, test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./EpsGearboxSim
./EpsGearboxSim --no_dead_time_comp
ctest --test-dir build -C Release --output-on-failure

pip install -r scripts/requirements.txt
python scripts/compare_compensation.py
```

On Windows, `build.ps1` and `run.ps1` do the same as in the other models. The
program returns 1 when the startup is refused (`state=FAILED`).

| Option | Meaning | Default |
|--------|---------|---------|
| `--dead_time <us>` | Dead time of the inverter | 1.0 |
| `--comp_dead_time <us>` | Dead time assumed by the controller | as `--dead_time` |
| `--offset <x>` / `--gain_err <x>` | Scale the sensor errors of the table above | 1.0 |
| `--no_dead_time_comp` / `--no_offset_comp` | Switch a remedy off | on |

The options of `07` remain available.

## Results

Twelve initial rotor angles each, default steering. Angle errors are electrical degrees.

| Condition | Startup refused | Rotor lost | Worst angle error of the others |
|-----------|-----------------|------------|---------------------------------|
| Ideal hardware | 0 | 0 | 2.1° |
| **All errors, compensated** | 0 | 0 | **4.7°** |
| All errors, no offset correction | 0 | 0 | 24° |
| All errors, no dead time compensation | 7 | 5 | - |
| Dead time alone, 0.5 µs, uncompensated | 2 | 0 | 11° |
| Dead time alone, 1.0 µs, uncompensated | 8 | 4 | - |
| Assumed dead time 20 % off | 0 | 0 | 5.1° |
| Assumed dead time 50 % too large | 2 | 0 | 7.4° |

Dead time is the dominant error. Without compensation this drive fails at every angle.

## Source files

| File | Origin |
|------|--------|
| `src/power_stage.hpp` | New: dead time and current sensors |
| `src/sensorless_drive.*` | `07`, with offset calibration and dead time compensation |
| `src/eps_scenario.hpp`, `src/eps_main.cpp` | `07`, extended |
| `tests/test_inverter_errors.cpp` | With and without compensation |
| Everything else | `07` |

## Limits

Voltages are averages over a PWM period, so dead time is modeled as a voltage error
and not as switching edges. The smooth transition around zero current (±1 A) is an
assumption, and the controller uses the same curve as the plant; real hardware will
compensate less well. Device voltage drops are not modeled.

# 09 - Fault Detection and Safe State

A wrong rotor angle can make the assist push against the driver. This model injects
faults into the sensorless EPS of `08`, detects them, and switches the assist off.

Theory: [HFI, section 9](../docs_en/theory/ipmsm-hfi.md), [functional safety](../docs_en/theory/functional-safety.md) |
日本語: [HFI 第 9 節](../docs_ja/theory/ipmsm-hfi.md)、[機能安全](../docs_ja/theory/functional-safety.md)

## Safety goal

[`functional-safety.md`](../docs_en/theory/functional-safety.md) allows 100 ms (FTTI) for
unintended steering torque. Here the hazard is an uninterrupted assist of more than
1 Nm against the steering direction, and it must end within that time.

Safe state: all inverter switches off, latched. Manual steering remains.

## Checks

| Check | Catches | Limit | Debounce |
|-------|---------|-------|----------|
| Sum of the phase currents | Sensor faults | 8 A | 1 ms |
| Saliency seen by the injection, relative to startup | Wrong angle, including 180° | 0.85 to 1.15 | 10 ms |
| Back-EMF against speed, while the injection is off | Wrong angle at high speed | 0.5 to 1.5 | 5 ms |

A 180° error is the difficult one: the saliency looks the same at N and S. The drive
therefore adds a demagnetizing current of 30 A as soon as torque is requested. If the
angle is reversed, that current magnetizes instead, the iron saturates, and the
response rises. The reference value is learned under the same current at startup.
The price is extra copper loss at small torque.

## Build, run, test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
./EpsGearboxSim --fault angle_flip
./EpsGearboxSim --fault angle_flip --no_monitor
ctest --test-dir build -C Release --output-on-failure

pip install -r scripts/requirements.txt
python scripts/compare_monitor.py --fault angle_flip
```

| Option | Meaning | Default |
|--------|---------|---------|
| `--fault <name>` | `none`, `angle_flip` (180°), `angle_jump` (90°), `frozen`, `sensor_zero`, `sensor_offset` | `none` |
| `--fault_time <s>` | Time of the fault | 1.8 |
| `--no_monitor` | Switch the monitor off | on |

The options of `08` remain available.

## Results

Longest wrong-way assist over 3 rotor angles and 5 fault times:

| Fault | Monitor off | Monitor on | Detected |
|-------|-------------|------------|----------|
| Angle +180° | 263 ms | 14 ms | 15 of 15 |
| Angle +90° | 264 ms | 24 ms | 12 of 15 |
| Estimator frozen | 763 ms | 0 ms | 15 of 15 |
| Sensor reads zero | 68 ms | 16 ms | 15 of 15 |
| Sensor offset 30 A | 66 ms | 0 ms | 15 of 15 |

In the three undetected cases the estimator found the correct angle again by itself.

No false alarm occurred in 60 healthy runs with inductance and flux ±10 %, resistance
-20 / +40 %, assumed dead time ±20 % and fast steering. The limits were chosen on other
rotor angles and noise seeds than these.

The weak spot of `07`, steering hard right after power-up (`--steer_start 0 --ramp 0.1`),
also improves: the worst angle error drops from 72° without the monitor to 8.5° with
it, and the assist no longer opposes its command.

## Source files

| File | Origin |
|------|--------|
| `src/safety_monitor.hpp` | New: the three checks |
| `src/sensorless_drive.*` | `08`, with the learning phase, the bias current and the safe state |
| `src/eps_scenario.hpp`, `src/eps_main.cpp` | `08`, with fault injection |
| `tests/test_fault_detection.cpp` | Reaction time and false alarms |
| Everything else | `08` |

## Limits

- This is teaching material, not a safety concept. The monitor runs on the same
  controller as the function it monitors, and the steering torque sensor is trusted.
- The 180° check needs an iron core that saturates; the saturation curve is illustrative.
- The assist drops to zero at once. A real system would ramp it down or keep a reduced assist.
- Switching off is safe here because the motor turns slowly. At high speed the magnet
  would push current back into the supply, see [`10`](../10-foc-pwm-ipmsm-field-weakening/).

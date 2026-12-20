# Sensorless Startup from Standstill — Mirror Matrix and High-Frequency Injection (HFI)

Theory behind model [`06-foc-pwm-ipmsm-hfi`](https://github.com/Toshiaki-Saka/bldc-foc-sim/tree/master/06-foc-pwm-ipmsm-hfi).

---

## 1. The problem

The [back-EMF observer](sensorless.md) finds the angle from the voltage that the rotating magnet induces. At standstill there is no such voltage, so models 04 / 05 supply the true rotor angle for the first 250 ms.

Model 06 removes that shortcut by using the rotor's **saliency**: the inductance depends on direction ($`L_d \neq L_q`$).

| Speed range | Clue | Method |
|-------------|------|--------|
| Standstill, low speed | Saliency | High-frequency injection (HFI) |
| Medium, high speed | Back-EMF | Extended back-EMF (EEMF) |

---

## 2. Mirror matrix

Seen from a frame that is $`\theta`$ away from the d axis, the inductance splits into two parts.

```math
L(\theta) = L_i I + L_m Q(\theta), \qquad
Q(\theta) = \begin{bmatrix} \cos 2\theta & \sin 2\theta \cr \sin 2\theta & -\cos 2\theta \end{bmatrix}
```

```math
L_i = \frac{L_d + L_q}{2}, \qquad L_m = \frac{L_d - L_q}{2}
```

$`Q(\theta)`$ moves a vector at angle $`\phi`$ to angle $`2\theta - \phi`$: a **reflection with the d axis as the mirror**. The rotor position appears only in the term $`L_m Q(\theta)`$, so isolating that term reveals the angle.

For a surface-magnet motor $`L_d \approx L_q`$, hence $`L_m \approx 0`$. The mirror image vanishes and the method cannot be used.

---

## 3. High-frequency injection

A voltage $`V_h \cos \omega_h t`$ is applied on the estimated d axis. Let $`\Delta = \theta - \hat{\theta}`$ be the estimation error. Resistance matters little at high frequency, so $`L^{-1}`$ determines the current.

```math
L^{-1}(\Delta) = \frac{L_i I - L_m Q(\Delta)}{L_d L_q}
```

```math
\begin{bmatrix} i_{dh} \cr i_{qh} \end{bmatrix}
= \frac{V_h}{\omega_h L_d L_q}
\begin{bmatrix} L_i - L_m \cos 2\Delta \cr -L_m \sin 2\Delta \end{bmatrix} \sin \omega_h t
```

If the estimate is right ($`\Delta = 0`$), no high-frequency current appears on the q axis. Whatever does appear there measures the angle error.

- **At power-up**: both axes are read and $`\Delta = \frac{1}{2} \mathrm{atan2}(\sin 2\Delta, \cos 2\Delta)`$ is computed directly. One measurement works for any initial angle.
- **Afterwards**: the estimate tracks the rotor by driving the q-axis $`\sin 2\Delta`$ to zero.

The injection runs at 1 kHz with a 50 µs control period (20 samples per cycle). A moving average over one cycle separates the fundamental from the carrier.

### A pitfall at high load current

If the current is averaged as seen from the estimated frame, any ripple of the estimated angle $`\hat{\theta}`$ also looks like a high-frequency current, scaled by the large load current. Once this leaks into the HFI signal, the loop **oscillates at half the injection frequency (500 Hz)**. In this model it started at about 55 A.

The remedy is to store past currents in the stationary frame and to subtract their average as seen from a frame that turns smoothly at the estimated speed. Ripple of the estimate then no longer affects the separation, and the oscillation disappears.

---

## 4. Telling N from S

$`\sin 2\Delta`$ repeats every 180°, so it cannot distinguish N from S. Magnetic saturation can.

Two short voltage pulses of equal size are applied along the positive and negative estimated d axis. Magnetizing in the direction of the magnet saturates the iron, which lowers the inductance and raises the current. **The larger current marks the N pole.** If the difference is below 5 percent, the direction is undecided and the startup is aborted.

---

## 5. Extended back-EMF

With $`L_d \neq L_q`$ the observer of model 04 no longer applies as is. Rearranging the voltage equation collects the position information in the last term.

```math
\begin{bmatrix} v_d \cr v_q \end{bmatrix}
= \begin{bmatrix} R + p L_d & -\omega_e L_q \cr \omega_e L_q & R + p L_d \end{bmatrix}
\begin{bmatrix} i_d \cr i_q \end{bmatrix}
+ \begin{bmatrix} 0 \cr E \end{bmatrix}
```

```math
E = \omega_e \left( (L_d - L_q) i_d + \psi \right) - (L_d - L_q) \thinspace p i_q
```

Here $`p`$ is the differential operator. In the estimated frame the term appears as $`(-E \sin \Delta, \thickspace E \cos \Delta)`$, so the ratio of the two components gives $`\Delta`$.

---

## 6. Hand-over

The two error signals are mixed linearly between 200 and 350 rad/s (electrical) and fed to **one tracking observer**. Because only one state holds the angle, the hand-over cannot make it jump.

The observer is third order (angle, speed, load disturbance) with all three poles at 150 rad/s. The motor's own torque, computed from the current, is fed forward.

---

## 7. Application to EPS (model 07)

The motor of an [electric power steering system](eps.md) turns at only a few to a few tens of rad/s while steering, and almost stops while the driver holds the wheel. The back-EMF is so small that `--sensorless` in model 05 loses the rotor.

Model [`07-foc-pwm-eps-hfi`](https://github.com/Toshiaki-Saka/bldc-foc-sim/tree/master/07-foc-pwm-eps-hfi) uses the estimator of this chapter with the same steering mechanism. Starting from an unknown angle and including a reversal from one side to the other, the angle error stays within about 2° in the default scenario.

The estimate is held while the polarity is determined (about 30 ms), so steering quickly right after power-up causes a large temporary error.

---

## 8. Dead time and current sensor errors (model 08)

A real inverter inserts a short pause (dead time) so that the upper and lower switches never conduct together. The output voltage is then off by $`\Delta V = V_{dc} \thinspace t_d \thinspace f_{sw}`$ with a sign that follows the current (see [`foc.md`](foc.md)). At 48 V, 1 µs and 40 kHz this is 1.92 V.

The HFI voltage is only 4 V, so this error matters. Results of model [`08-foc-pwm-eps-inverter-errors`](https://github.com/Toshiaki-Saka/bldc-foc-sim/tree/master/08-foc-pwm-eps-inverter-errors) for 12 initial angles:

| Condition | Startup refused | Rotor lost | Worst angle error of the others |
|---|---|---|---|
| Ideal | 0 | 0 | 2.1° |
| Errors, no dead time compensation | 7 | 5 | - |
| Errors, no offset correction | 0 | 0 | 24° |
| Errors, both compensated | 0 | 0 | 4.7° |

- **Dead time compensation** adds the lost voltage in advance, based on the sign of the current. The injected current changes sign quickly, so the current is extrapolated to the middle of the next period.
- **Offset correction** averages the sensors before any voltage is applied, when the true current is zero.

The drive tolerates a 20 % error of the assumed dead time. With a value 50 % too large, 2 of 12 startups were refused.

---

## 9. Fault detection and safe state (model 09)

With a badly wrong angle the assist pushes against the driver. [`functional-safety.md`](functional-safety.md) allows 100 ms (FTTI) for unintended steering torque. Model [`09-foc-pwm-eps-fault-detection`](https://github.com/Toshiaki-Saka/bldc-foc-sim/tree/master/09-foc-pwm-eps-fault-detection) runs three checks:

| Check | Detects |
|---|---|
| Do the phase currents add up to zero? | Current sensor faults |
| Is the d-axis response to the injection the same as at startup? | Wrong angle |
| Does the back-EMF match the speed (injection off)? | Wrong angle at high speed |

A **180° error** is hard to see, because the mirror matrix is a function of $`2\theta`$ and looks the same at N and S. The drive therefore always adds a demagnetizing current (-30 A) when it makes torque. With a reversed angle this current magnetizes instead, the iron saturates, and the d-axis response rises. In effect, the polarity detection of section 4 continues during operation.

The reference value is learned at startup **with the same current flowing**. Learning without current caused false alarms and missed faults, because what remains of the dead time error is then different.

The limits were set by measuring both the healthy spread and the faults. Over five kinds of faults, the longest wrong-way assist dropped from 763 ms to 24 ms. There were no false alarms in 60 healthy runs with detuned motor data.

---

## 10. Limits of the model

- $`L_q`$ and the saturation curve are illustrative assumptions, not data of a particular motor.
- The rotor is assumed to stand still during the startup sequence.
- Saturation by q-axis current (cross-saturation) and spatial harmonics are not modeled; dead time is included only in models 08 and 09. On real hardware each of them adds HFI error.
- Voltages are averages over a PWM period; the PWM waveform itself is not generated.

---

## Related documents

- [`sensorless.md`](sensorless.md) — back-EMF observer (models 04 / 05)
- [`motor-model.md`](motor-model.md) — voltage equations of the SPMSM
- [`foc.md`](foc.md) — MTPA
- [`field-weakening.md`](field-weakening.md) — field weakening (model 10)
- [`functional-safety.md`](functional-safety.md) — FTTI and safe states

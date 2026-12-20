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

## 8. Limits of the model

- $`L_q`$ and the saturation curve are illustrative assumptions, not data of a particular motor.
- The rotor is assumed to stand still during the startup sequence.
- Saturation by q-axis current (cross-saturation), spatial harmonics and dead time are not modeled. On real hardware each of them adds HFI error.
- Voltages are averages over a PWM period; the PWM waveform itself is not generated.

---

## Related documents

- [`sensorless.md`](sensorless.md) — back-EMF observer (models 04 / 05)
- [`motor-model.md`](motor-model.md) — voltage equations of the SPMSM
- [`foc.md`](foc.md) — MTPA and field weakening

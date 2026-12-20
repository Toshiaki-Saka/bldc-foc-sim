# Field Weakening and Sensorless Control

Theory behind model [`10-foc-pwm-ipmsm-field-weakening`](https://github.com/Toshiaki-Saka/bldc-foc-sim/tree/master/10-foc-pwm-ipmsm-field-weakening). It builds on the motor model and the estimator of [`ipmsm-hfi.md`](ipmsm-hfi.md).

---

## 1. Why the speed is limited

In steady state the dq voltages are

```math
v_d = R i_d - \omega_e L_q i_q, \qquad v_q = R i_q + \omega_e (L_d i_d + \psi)
```

The inverter can deliver at most $`V_{max}`$. As the speed $`\omega_e`$ rises, so do the right-hand sides, until $`\sqrt{v_d^2 + v_q^2} = V_{max}`$.

A negative $`i_d`$ reduces $`L_d i_d + \psi`$: the current cancels part of the magnet flux, and the same voltage allows a higher speed. The price is current that produces no magnet torque, and therefore more copper loss.

Two limits apply to $`i_d`$:

- **Current limit**: $`i_d^2 + i_q^2 \le I_{max}^2`$
- **Zero flux**: $`i_d = -\psi / L_d`$ (-89 A in this model). Beyond it the voltage rises again.

---

## 2. Voltage feedback

The model watches the voltage $`|v|`$ that the current controller asks for and moves $`i_d`$ accordingly:

```math
\Delta i_d = \int \frac{\alpha}{\omega_e L_d} \left( 0.96 \thinspace V_{max} - |v| \right) dt \le 0
```

- With voltage to spare, $`\Delta i_d`$ stays at 0 and the drive runs at MTPA.
- When the voltage runs out, $`i_d`$ moves to the negative side until the demand fits.
- $`\omega_e L_d`$ is the voltage change per ampere of $`i_d`$. Dividing by it keeps the bandwidth $`\alpha`$ the same at every speed.

No base speed and no motor map are needed. Once $`i_d`$ reaches its limit, the rest of the correction lowers the limit of $`i_q`$.

---

## 3. Sharing the voltage when it runs out

If $`v_d`$ and $`v_q`$ are shrunk by the same factor, $`i_d`$ does not reach its reference. The field is then not weakened further, the voltage stays insufficient, and the drive settles in that state (at 906 rad/s in this model).

The remedy is to **give the d axis the voltage first**. Two rules prevent another lock-up:

1. **Always leave a share for the q axis.** If the d axis takes everything, $`v_q`$ cannot move and the torque cannot be reduced. The model limits the d axis to 95 %, which still leaves the q axis $`\sqrt{1 - 0.95^2} = 0.31`$, about 31 % of the limit.
2. **Stop an integrator only in the direction that deepens the saturation.** If it also stops on the way back, a value caused by wrong motor data can never unwind.

A prototype without these rules **kept running at 1114 rad/s with the speed command at zero** when the magnet flux was 10 % below the assumed value.

---

## 4. A negative d current amplifies the angle error

Field weakening brings a problem that is specific to sensorless control.

Let the estimate lag the true angle by $`\delta`$. The controller holds the current constant in the estimated frame, so the true q current becomes

```math
i_q \approx \hat{i}_q - \hat{i}_d \thinspace \delta = \hat{i}_q + |\hat{i}_d| \thinspace \delta
```

The further the estimate lags, the more torque the motor makes, and the further the rotor runs ahead. The error drives itself, like a spring with negative stiffness:

```math
K = \frac{p}{J} \cdot \frac{3}{2} p \left( \psi + (L_d - L_q) i_d \right) |i_d|
```

The characteristic equation of the angle observer (triple pole $`\lambda`$) changes to

```math
s^3 + 3\lambda s^2 + (3\lambda^2 - K) s + \lambda^3 = 0
```

and the Routh-Hurwitz criterion demands

```math
K < \frac{8}{3} \lambda^2
```

At $`i_d = -85.5`$ A, $`K \approx 1.0 \times 10^5`$, hence $`\lambda > 196`$ rad/s. The value 150 of model 06 is not enough.

| $`\lambda`$ [rad/s] | Simulation (load 0.2 / 1 / 2 Nm) |
|---|---|
| 150 | Rotor lost at 0.2 Nm and 1 Nm |
| 160 | Rotor kept, top speed up to about 1 % lower |
| 170 | Rotor kept |
| **300 (used)** | Rotor kept |
| 600 | Rotor lost in all cases |

The real boundary lies between 150 and 160, below the value of the formula, probably because the formula ignores the lag of the current control, among other things. Treat it as an **estimate on the safe side**, not as the exact boundary. A larger $`\lambda`$ is not always better either.

At low speed, where HFI is used, the signal delay is larger. The model therefore keeps $`\lambda = 150`$ there and uses 300 only where the angle comes from the back-EMF.

---

## 5. Comparison with the theoretical limit

The test searches the best operating point by brute force from the equations of section 1 and the two limits, and compares it with the simulation.

| Load | Reached | Theoretical limit |
|---|---|---|
| 0.2 Nm | 1099 rad/s | 1108 rad/s |
| 1.0 Nm | 889 rad/s | 894 rad/s |
| 2.0 Nm | 691 rad/s | 692 rad/s |

The controller of model 06, without field weakening, stops at about 640 rad/s with 0.2 Nm.

---

## 6. Switching off at high speed

At 1099 rad/s the magnet alone induces 68 V between the phases. This exceeds the 48 V supply, so current flows through the diodes even when the inverter is switched off, and the motor brakes as a generator.

For a slow EPS motor, switching off is a safe state (model 09). In the field-weakening range it cannot simply be reused; another one, such as a three-phase short circuit, has to be considered. This event is not simulated in the model.

---

## Related documents

- [`ipmsm-hfi.md`](ipmsm-hfi.md) — IPMSM model and angle estimator
- [`foc.md`](foc.md) — base speed, MTPA
- [`functional-safety.md`](functional-safety.md) — safe states

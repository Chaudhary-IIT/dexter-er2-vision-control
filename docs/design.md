# Controller design

The same steps were used twice: on a simulated arm with all five joints, and on the three joints of the real arm that the camera can see.

## 1. Models

Each joint is a servo with its own saturated position loop. In the simulation it is

$$
\tau_m\dot\omega = \omega_{nl}\,\mathrm{sat}\big(k\,\mathrm{dz}(u_d-\theta)\big)-\omega+g(\theta)+\sum_j K_{ij}\,\omega_j+d,\qquad \dot\theta=\omega
$$

with a 0.25° deadband, 280 to 360 °/s slew speed, gravity, coupling between joints, 30 ms transport delay, 0.1° command steps and 0.15° sensor noise.

Three candidate models were fitted to ±6° step tests and checked on separate ±10° tests:

| Model | Transfer function | Validation fit |
|---|---|---:|
| M0 | $K e^{-Ls}$ | 85 to 90 % |
| M1 | $\dfrac{K e^{-Ls}}{\tau s+1}$ | 89 to 95 % |
| M2 | $\dfrac{K\omega_n^2 e^{-Ls}}{s^2+2\zeta\omega_n s+\omega_n^2}$ | **96 to 97 %** |

M2 also has the lowest AIC on every joint and is used for the design. The delay stays in the model: it is discretised exactly together with the zero-order hold.

On the real arm, step tests seen by the camera at 30 frames per second fit a first-order model with dead time:

| Joint | $K$ | Dead time | $\tau$ | Fit | Gear hysteresis |
|---|---:|---:|---:|---:|---:|
| Shoulder | 1.21 | 232 ms | 80 ms | 88 % | 5.7° |
| Elbow | 1.03 | 216 ms | 90 ms | 91 % | 4.7° |
| Wrist pitch | 1.05 | 192 ms | 86 ms | 88 % | 4.4° |

The relative gain array of the simulated arm has diagonal elements within 0.12 % of 1 up to 10 rad/s, so five separate loops are enough.

## 2. Structure

One controller for every joint, only the numbers change:

$$
\begin{aligned}
e_f[k] &= \alpha\,e_f[k-1]+(1-\alpha)(r[k]-y[k])\\
u[k] &= u_{ff}[k]+K_p e_f[k]+x[k]+K_d\,\frac{e_f[k]-e_f[k-1]}{T_s}\\
v[k] &= \mathrm{sat}\big(v[k-1]+\mathrm{clip}_{\pm RT_s}(u[k]-v[k-1])\big)\\
x[k+1] &= x[k]+T_s\Big(K_i e_f[k]+\frac{v[k]-u[k]}{T_t}\Big)
\end{aligned}
$$

The feedforward inverts the identified model on a reference that is read ahead by the loop delay, so the joint does not have to wait for an error before it moves.

## 3. Tuning

A load step $d$ leaves an integrated error of $d/K_i$. So $K_i$ is made as large as possible, subject to

- sensitivity peak $M_s\le 1.4$ and phase margin at least 55° on the identified model,
- $M_s\le 2$ on five perturbed models (slower servo, less damping, doubled delay, 20 % more gain, and a mix),
- command noise below 0.05°, half the command resolution. This decides how much derivative action is allowed.

![Integral gain and command noise against the derivative gain](images/kd_tradeoff.png)

| Joint | $K_p$ | $K_i$ (1/s) | $K_d$ (s) | PM | GM | $M_s$ | Delay margin |
|---|---:|---:|---:|---:|---:|---:|---:|
| Base | 0.16 | 4.2 | 0.0050 | 73° | 12.8 dB | 1.39 | 307 ms |
| Shoulder | 0.12 | 3.7 | 0.0075 | 70° | 14.1 dB | 1.40 | 301 ms |
| Elbow | 0.20 | 4.4 | 0.0050 | 71° | 13.1 dB | 1.39 | 261 ms |
| Wrist pitch | 0.22 | 5.4 | 0.0025 | 69° | 12.6 dB | 1.39 | 212 ms |
| Wrist roll | 0.26 | 5.7 | 0 | 71° | 12.1 dB | 1.40 | 209 ms |

![Open-loop frequency response of the final design](images/bode.png)

The starting point for comparison is a PI tuned with the SIMC rules. It has 59 to 63° of phase margin, but its sensitivity peak reaches 11.6 when the delay doubles.

For the real arm the rule is the same with $T_s=0.1$ s and no derivative:

| Joint | $K_p$ | $K_i$ (1/s) | PM | GM | $M_s$ |
|---|---:|---:|---:|---:|---:|
| Shoulder | 0.20 | 1.2 | 70° | 12.2 dB | 1.40 |
| Elbow | 0.22 | 1.4 | 69° | 12.5 dB | 1.39 |
| Wrist pitch | 0.24 | 1.5 | 70° | 12.4 dB | 1.39 |

## 4. What the real arm added

The linear design predicts 1.4° of overshoot on the shoulder. The first hardware run gave 10.3°, because the model knows nothing about gear play and the integrator keeps charging for 0.23 s before the camera sees anything move. Three small additions fixed the gap:

| Addition | Reason |
|---|---|
| Integrator frozen while the reference moves and 0.5 s after | wind-up during the dead time |
| Dead zone of 0.5° on the integrator input | the servo cannot act on errors smaller than its play |
| Command latched once the joint has settled | the loop otherwise hunts back and forth through the play |

Overshoot dropped to 2.1° on the shoulder, 4.1° on the elbow and 2.9° on the wrist, and to 3.0° on the shoulder with 50 g in the gripper.

## 5. Checks

**Simulink.** `er2_build_simulink` assembles the same loop from native blocks. Fed with the same references, loads and noise, the largest difference in any joint angle is 3.6·10⁻¹⁵ degrees.

![Simulink model](images/simulink_model.png)

<details>
<summary>Inside the controller and the arm subsystem</summary>

![Controller of the shoulder joint](images/simulink_controller.png)
![Arm subsystem](images/simulink_plant.png)

</details>

**Changed plant.** With the gains fixed, the tool-tip error on the pick-and-place path stays between 5.2 and 7.8 mm for each single change and reaches 9.9 mm when everything changes at once. Extra delay hurts most.

![Tool-tip error for changed plant parameters](images/robustness.png)

**Python.** `python/er2` is a second implementation of the identification, design and simulation. Its tests compare every number with the MATLAB tables.

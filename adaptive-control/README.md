# Adaptive disturbance rejection on a wheeled mobile manipulator

Adaptive feedback linearization for a differential-drive mobile manipulator with two actuated wheels and a three-joint arm. The objective is to track a prescribed offline reference despite matched actuator disturbances.

Both controllers use the same plant, reference and feedback gains. The nominal controller applies feedback linearization; the adaptive controller additionally estimates and compensates for the disturbance online. This is online disturbance adaptation, not online trajectory replanning.

## Corrected benchmark

![Comparison of nominal and adaptive axle paths and reduced-coordinate tracking errors](comparison.png)

*High asymmetric torque disturbance: the adaptive controller follows the reference more closely and substantially reduces the tracking-error norm.*

| Matched torque disturbance | Nominal RMS error (rad) | Adaptive RMS error (rad) | Reduction |
| --- | ---: | ---: | ---: |
| Moderate constant | 0.754 | 0.041 | 94.53% |
| High asymmetric constant | 3.045 | 0.137 | 95.52% |
| Sinusoidal, five frequencies | 0.956 | 0.213 | 77.77% |

The high case applies a matched disturbance of [0.9, 0.1, 0.1, 0.1, 0.1] N·m to the two wheels and three arm joints.

| High-disturbance metric | Nominal | Adaptive |
| --- | ---: | ---: |
| RMS commanded torque norm (N·m) | 12.26 | 13.64 |
| Net signed actuator work (J) | 96.72 | 96.47 |

The reduction in tracking error comes with increased RMS control effort. Net signed work allows braking work to offset positive work; it is not electrical energy consumption. See [full numerical results](results.csv).

## Animation

<p align="center">
  <img src="nominal-vs-adaptive.gif" alt="Original coursework simulation of nominal and adaptive mobile-manipulator tracking" width="680">
</p>

*Original May 2026 coursework simulation (slide 11): black dashed — reference; blue — nominal feedback linearization; red — adaptive feedback linearization.*

This animation uses the earlier model and mount-path visualization, not the corrected axle-centered benchmark. The earlier high-disturbance experiment reported a 92.71% RMS tracking-error reduction (2.50076 to 0.182203 rad). The corrected benchmark reports 95.52% for its own high-disturbance case; the two numbers are not a controlled comparison of model versions.

## Original coursework diagnostics

These plots from the original SCE 527 presentation illustrate the adaptive mechanism and its control-effort trade-off. They are historical results, separate from the corrected benchmark above.

### Disturbance estimation

![Applied matched disturbance and estimated disturbance for the five actuators](original-coursework/disturbance-estimate.png)

The adaptive estimates evolve online in response to tracking error. Several channels retain estimation error, so improved tracking does not imply exact disturbance identification.

### Control effort and mechanical work

![Original nominal and adaptive commanded torque norms and cumulative mechanical work](original-coursework/control-effort.png)

The original experiment illustrates the tracking–effort trade-off. The cumulative mechanical-energy plot is retained under its original label; it is not a measurement of electrical energy consumption.

Additional historical plots: [base path](original-coursework/base-path.png) · [tracking error](original-coursework/tracking-error.png) · [arm joint tracking](original-coursework/arm-tracking.png).

## Run the comparison

From the repository root, run the following in MATLAB (tested with R2025a Update 1).

```matlab
cd('adaptive-control')
results = run_demo();
```

Each invocation checks the model, runs six ten-second simulations, and writes the results table and comparison figure under the repository's ignored `results/` folder.

Use `run_demo(true)` to replay the corrected high-disturbance trajectories in 3D. To export the corrected animation separately:

```matlab
run_demo(true, fullfile(pwd,'nominal-vs-adaptive-local.gif'));
```

The local animation requires an interactive MATLAB graphics session. The separate filename preserves the original coursework GIF.

## From robot geometry to torque

The state uses the axle midpoint and yaw, two wheel angles, and three arm angles. The mount lies 0.27 m ahead of the axle. Equal and opposite wheel speeds turn the robot around the axle midpoint. The mount follows an arc. The reference joins two mount poses through axle rotation, straight translation, and a final rotation. A single quintic per segment supplies wheel position, velocity, and acceleration analytically. Arm motion uses the same quintic timing over ten seconds. [Reference generator](reference.m)

Write $u=\dot\eta$ for the wheel and arm rates and $\dot q=R(q)u$. Forward speed is $r(u_r+u_l)/2$, yaw rate is $r(u_r-u_l)/(2L)$, and axle lateral speed is zero. For each body, $J_i$ maps $u$ to world center-of-mass velocity. Projecting its translational acceleration gives $m_iJ_i^T(J_i\dot u+\dot J_i u)$. The model adds the course modelâ€™s constant effective rotational inertias and diagonal viscous damping. Upward height gives $U=\sum_i m_i g z_i$. Wheel and joint torques enter through the identity matrix. [Model](robot_model.m) Â· [SI parameters](parameters.json)

$$M\dot u+c+Du+G=\tau+d.$$

For $e=\eta-\eta_d$, define $s=\dot e+\Lambda e$. The controller uses

$$\tau=M(\ddot\eta_d-\Lambda\dot e-K_s s)+c+Du+G-\hat d.$$

The nominal baseline holds the estimate at zero. The adaptive update uses the projected velocity $\Gamma M^{-T}s-\sigma\hat d$. Outward updates stop at componentwise estimate bounds. Both controllers use the same diagonal gains with $K_s=\Lambda$. [Controller and case definitions](run_demo.m)

For exact cancellation, constant matched disturbance, zero leakage, inactive projection, and unsaturated torque, let $\tilde d=d-\hat d$. Then $\dot s=-K_s s+M^{-1}\tilde d$. With $V=(s^Ts+\tilde d^T\Gamma^{-1}\tilde d)/2$, substitution gives $\dot V=-s^TK_s s$. For bounded $M^{-1}$ on a forward-complete trajectory, $s$ is bounded and square-integrable with bounded derivative, giving $s\to0$. The stable filter $\dot e=-\Lambda e+s$ gives angular tracking. The numerical cases include leakage. For bounded differentiable $d$, their continuous-time Lyapunov derivative gains the term $-\sigma\|\tilde d\|_{\Gamma^{-1}}^2+\tilde d^T\Gamma^{-1}(\dot d+\sigma d)$. This yields an ultimate bound under exact cancellation and diagonal projection with the true disturbance inside the box.

## What the checks cover

At 32 deterministic configurations the checks verify rolling constraints, positive-definite symmetric inertia, kinetic power balance, and agreement with a separately computed full-coordinate Eulerâ€“Lagrange force projected into wheel and arm coordinates. They also check gravity holding torque at the horizontal arm pose, pure rotation about the axle, and derivatives of the reference. [Validation code](verify_model.m)

ODE45 uses relative tolerance 1e-6, absolute tolerance 1e-8, and maximum internal step 0.02 s. The two controllers share a 0.01 s output grid. RMS values use trapezoidal integration over time. The error norm weights each of the five angular coordinates equally.

## Scope and provenance

This corrected benchmark develops Muhammed Elyamaniâ€™s SCE 527 adaptive feedback-linearization project on the earlier mobile-manipulator planning and tracking framework credited to Muhammed Elyamani, Ali Attyatullah Mohammed AlBeladi, and Brahim Brahmi. The original reports and historical figures document earlier model versions. This release uses the offline reference, a matched actuator disturbance, exact model knowledge, and unrestricted commanded torque. The 3-D replay visualizes simulation. Hardware validation, online replanning, and physical parameter identification are outside the benchmark. [Earlier framework and attribution](../README.md)

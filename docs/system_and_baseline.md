# System Plant, Controller & Deterministic C++20 Baseline

[← Back to Main README](../README.md)

---

## 1. Physical Plant & Control Architecture

![System Plant & Multi-Rate Cascaded Control Architecture](../01_Diagnostic_Boundaries/figure/system_block_diagram.png)

### Physical Plant (`3DoFarm.xml`, MuJoCo `5 kHz` Physics)
- **4-DoF Compliant Manipulator** modeled in MuJoCo (`4.2 m` reach, four torque-limited hinge actuators at `±500 Nm`: base yaw `joint1` + coplanar pitch joints `joint2`, `joint3`, `joint4`).
- **Unmodeled Gearbox Compliance:** Between the Joint 2 motor rotor and the shoulder link sits a passive elastic flexure (`joint2_flex`, nominal stiffness `50,000 Nm/rad`, damping `10 N·m·s/rad`), introducing real-world plant–model mismatch against the rigid-body controller.
- **Noisy Sensing & Injected Hardware Fault:** Encoders measure joint positions and velocities with additive Gaussian noise (`σ_q = 3.0 mrad`, `σ_dq = 0.01 rad/s`), while a persistent `6.0 Hz`, `1.8 Nm` sinusoidal torque ripple is injected on Joint 2 to simulate a mechanical transmission/ballscrew defect.

### Control, Estimation & Diagnostic Goals
1. **End-Effector Trajectory Tracking:** Track a moving 3D Cartesian target generated from a continuous sinusoidal shoulder sweep (`0.2 Hz`, sweeping `~2 m`), while respecting joint limits (`±3.14 rad`) and staying within the `±500 Nm` actuator torque envelope.
2. **Noise-Rejecting State Estimation (UKF):** Fuse noisy position/velocity measurements through a zero-allocation 8-state Unscented Kalman Filter `(q, dq)` to recover clean joint states below the `3.0 mrad` raw encoder noise floor.
3. **Feedback-Linearized NMPC + Inverse Dynamics:** An SQP/OSQP nonlinear MPC plans optimal joint accelerations `u* = q̈_cmd` over horizon `N` using a double-integrator model and analytical Jacobian `J(q)` for Cartesian tracking; MuJoCo inverse dynamics (`mj_inverse`) then computes `τ = M(q) q̈_cmd + C(q, q̇) q̇ + g(q)` to cancel nonlinear inertia, Coriolis, and gravity coupling.
4. **Online Fault Isolation:** Project acceleration residuals through the joint-space inertia matrix (`τ_res = M(q) · acc_res`) and evaluate a Hann-windowed `6.0 Hz` DFT to isolate the Joint 2 defect cleanly—overcoming inertial cross-coupling that otherwise amplifies the signature onto Joint 3 in acceleration space.

---

## 2. Deterministic C++20 Baseline (`arm_rt_sim`, Single-Rate 50 Hz)

All four tasks run sequentially at `50 Hz` (`T = 20.0 ms`) with `5 kHz` MuJoCo physics (`dt = 0.2 ms`), zero per-tick heap allocations, and persistent OSQP KKT factorization updated in-place via shifted primal/dual warm-starts.

### Measured Release-Mode Execution Profile (`N = 10`, `15 s` run)

| Task | Linux Mean / P99 / WCET (ms) | Linux Util (`WCET / 20 ms`) | Windows Dev WCET (ms) | Windows Util |
|---|---:|---:|---:|---:|
| UKF (State Estimation) | 0.0017 / 0.0021 / **0.0073** | 0.04% | 0.0426 | 0.21% |
| NMPC (C++20 / OSQP) | 0.0697 / 0.0893 / **0.1074** | 0.54% | 0.1840 | 0.92% |
| Inverse Dynamics (`mj_inverse`) | 0.0051 / 0.0054 / **0.0197** | 0.10% | 0.0395 | 0.20% |
| Online Diagnostics (`M(q)` + torque residual) | 0.0002 / 0.0003 / **0.0008** | 0.00% | 0.0032 | 0.02% |
| **Total Worst-Case Sum** | **0.1351 ms** | **0.68%** | **0.2693 ms** | **1.35%** |

*Linux target: Ubuntu 24.04 (`Linux 6.8.0`, AMD EPYC-Milan, `g++ -O3`). Windows dev host: 12-core Intel laptop (MSVC Release).*

### Baseline Control & Fault-Isolation Performance (`t >= 3.0 s`)
- **End-Effector Tracking RMSE:** `166.4 mm` on Linux (`166.8 mm` on Windows; phase-lag dominated on a `4.2 m` arm sweeping `~2 m`)
- **UKF Position RMSE:** `2.51 mrad` (below the `3.0 mrad` raw encoder noise floor)
- **Peak Applied Torque:** `426.9 Nm` on Linux (`432.7 Nm` on Windows; `< 500 Nm` limit)
- **Fault Isolation (`6.0 Hz`):** Cleanly isolated on Joint 2 via torque residuals (`1.776–1.817 Nm` recovered vs. `1.80 Nm` injected) while reproducing the acceleration-domain amplification trap on Joint 3.

---

**Next:** [Multi-Rate RMS Architecture & Rate Selection →](multirate_architecture.md)

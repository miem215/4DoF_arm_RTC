# Multi-Rate RMS Architecture & Period Selection (`arm_rt_sched`)

[← Back to Main README](../README.md) · [← System & Baseline](system_and_baseline.md)

---

## 1. Multi-Rate Rate-Monotonic Scheduler & Lock-Free IPC

`arm_rt_sched` splits the single-rate loop into **3 concurrent Rate-Monotonic periodic threads** (`T1 <= T2 <= T3`) communicating strictly over **lock-free buffers** (a lock-free `SeqLockBuffer` with a wait-free writer for `T1 ↔ T2`, and a wait-free `SpscRingBuffer` for `T1 → T3`), eliminating mutexes and priority inversion on the real-time control path:

```text
  [T1: 500 Hz, High Prio] ── SeqLockBuffer (StateSnapshot) ──▶ [T2: 50 Hz, Medium Prio]
  Sensor + UKF + mj_inverse                                    SQP/OSQP NMPC Optimizer
  + MuJoCo step (2 ms)    ◀── SeqLockBuffer (ControlCommand) ──┘
         │
         └── SpscRingBuffer (DiagnosticSample, 4096-slot) ──▶ [T3: 10 Hz, Low Prio]
                                                               Online M(q) Torque Residuals
                                                               & Sliding-Window 6 Hz DFT
```

- **Cross-platform RT layer (`rt_platform.hpp`):**
  - **Linux:** `SCHED_FIFO` priorities (`80 / 60 / 40`), `pthread_setaffinity_np`, `mlockall(MCL_CURRENT | MCL_FUTURE)`, and `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`.
  - **Windows:** `SetThreadPriority` (`TIME_CRITICAL / ABOVE_NORMAL / BELOW_NORMAL`), `SetThreadAffinityMask`, `timeBeginPeriod(1)`, and high-resolution waitable timers (`CREATE_WAITABLE_TIMER_HIGH_RESOLUTION`), plus optional hybrid `--spin-wait` timers.
- **Real-time profiling & schedulability (`rt_profiler.hpp`):**
  - Records per-job **release jitter**, **execution time (WCET)**, **response time (WCRT)**, **deadline misses**, **fresh NMPC end-to-end sensor-to-actuator latency**, and **ZOH command age**.
  - Runs **Liu–Layland utilization bound** and exact **Fixed-Priority Response-Time Analysis (RTA)** against measured WCETs and compares theoretical single-core RTA WCRT vs. measured WCRT. *(Because classical single-core RTA omits static WCET bounds, release jitter, cache-related preemption delay, and shared memory-bus contention, the measured WCRT and tail-latency CCDFs in [Co-Design & Benchmarks](codesign_benchmarks.md) serve as the empirical cross-check.)*
- **Scheduling & contention modes:**
  - `--pin-mode multicore` — pins `T1`, `T2`, `T3` to separate dedicated cores with RMS priorities.
  - `--pin-mode single` — pins all three tasks onto one core to test uniprocessor RMS preemption and RTA.
  - `--pin-mode unpinned` — OS default scheduler (no affinity, normal priority) as an unscheduled baseline.
  - `--stress-threads <K>` (with optional `--stress-shared`) — spawns background CPU + `4 MB/thread` L2/L3 cache-striding workers to quantify multi-core interference.
  - `--inject-delay-ms <ms>` — injects synthetic compute delay into the NMPC thread for controlled latency–tracking sweeps.

---

## 2. Control–Timing Coupling (`T1` Inner Servo vs. `T2` NMPC Horizon)

In a cascaded multi-rate controller, the inner-loop rate (`1 / T1`) and the outer-loop prediction horizon (`H = N · T2`) govern closed-loop performance in fundamentally different ways (see the full summary table in [`rate_experiment_results.md`](../01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md)):

![Multi-Rate Scaling & Hybrid Spin-Wait Timer Results](../01_Diagnostic_Boundaries/figure/rate_scaling_results.png)

- **Inner-loop rate (`T1`) drives estimation & feedback-linearization fidelity:** Increasing UKF + `mj_inverse` execution from `50 Hz` (`arm_rt_sim`) to `500 Hz` and `1 kHz` (`arm_rt_sched`) reduces discretization lag in nonlinear gravity/Coriolis/inertia cancellation (`τ = M(q) q̈_cmd + C(q, q̇) q̇ + g(q)`), improving steady-state EE tracking RMSE (`166.8 → 136.7 → ~128 mm`) and cutting peak torque (`432.7 → 305.4 → 279.2 Nm`).
- **Outer-loop rate (`T2`) cannot be decoupled from the prediction horizon (`H = N · T2`):** Increasing the NMPC rate only improves tracking when horizon steps `N` are scaled proportionally to preserve the prediction horizon (`H >= 200 ms`, e.g. `50 Hz, N = 10` → `100 Hz, N = 20` improves RMSE from `136.7` to `127.5–129.9 mm`). Shrinking `T2` to `0.5 ms` (`2 kHz`) at fixed `N = 10` collapses the prediction horizon to `5 ms` and drives EE RMSE to `1,775 mm`—demonstrating that sub-microsecond timing determinism (`< 0.001 ms` jitter, `0.074 ms` P99 response) cannot rescue a myopic controller.
- **Plant inertia masks moderate `T1` jitter in mean error:** At `1 kHz / 100 Hz`, OS waitable timers suffer a `6.81%` `T1` deadline miss rate (`407 / 5,975`), yet average EE RMSE (`127.54 mm`) appears nearly unchanged relative to hybrid `--spin-wait` (`129.94 mm`, `0.02%` misses). Because manipulator inertia low-pass-filters isolated `~1 ms` jitter in position tracking, average control metrics can conceal eroding real-time safety margins—whereas `--spin-wait` cuts `T1` deadline misses by `400×`, reduces P99 response time `6×` (`1.366 → 0.227 ms`), and smooths peak torque (`286.2 → 279.2 Nm`).
- **Why `500 / 50 / 10 Hz` remains the practical Pareto-optimal default:** On the Windows development host, `1k / 100 Hz` requires `--spin-wait` busy-spinning to clear the `~1 ms` OS timer floor; on Linux `SCHED_FIFO` + `clock_nanosleep(TIMER_ABSTIME)`, both `500 / 50 / 10 Hz` (`N = 10`, `0 / 3,000` misses, `0.021 ms` P99 jitter) and `1000 / 100 / 20 Hz` (`N = 20`, `0 / 6,000` misses, `0.061 ms` P99 jitter, `0.339 ms` WCRT) meet every deadline without busy-spinning (see [Co-Design & Benchmarks](codesign_benchmarks.md#1-linux-sched_fifo--mlockall-co-design-sweeps--stress-ng-ccdfs)). Even on Linux, however, doubling the rates at fixed `200 ms` prediction horizon (`N = 10 → 20`) yields only a modest tracking/torque improvement while halving `T2`'s deadline (`20 → 10 ms`) and raising worst-case CPU utilization from **`6.87%`** to **`36.57%`** (`U_LL(3) = 77.98%`). `500 / 50 / 10 Hz` (`N = 10`, `200 ms` prediction horizon) therefore remains the Pareto-optimal default with maximum schedulability headroom under contention.

### Mathematical Origin of the Collapsed-Horizon Failure ($\mathcal{O}(H^2)$ Gain Collapse)

The arm's reference trajectory sweeps Joint 2 sinusoidally at $f_{\text{traj}} = 0.2\text{ Hz}$ ($T_{\text{traj}} = 5.0\text{ s}$) with a $6.0\text{ Hz}$ torque fault ($T_{\text{fault}} = 167\text{ ms}$). At $H = 200\text{ ms}$, the MPC sees `4%` of the sweep cycle ($>1$ fault cycle), whereas at $H = 5\text{ ms}$ it sees only `0.1%`—far shorter than the arm's mechanical braking time $t_{\text{stop}} = |\dot{q}| / u_{\max}$.

Unrolling the NMPC discrete double-integrator dynamics ($q_{k+1} = q_k + T_2 \dot{q}_k$, $\dot{q}_{k+1} = \dot{q}_k + T_2 u_k$) over $N$ steps for a constant acceleration $u$ gives:

$$q_N = q_0 + H\,\dot{q}_0 + \frac{N(N-1)}{2}\,T_2^2\,u \;\approx\; q_0 + H\,\dot{q}_0 + \frac{1}{2}\,H^2\,u$$

- **At $T_2 = 20\text{ ms},\; N = 10$ ($H = 200\text{ ms}$):** $\frac{N(N-1)}{2} T_2^2 = 0.018\text{ s}^2$; an acceleration $u = 10\text{ rad/s}^2$ shifts the end-effector by $\sim 360\text{ mm}$ within the horizon.
- **At $T_2 = 0.5\text{ ms},\; N = 10$ ($H = 5\text{ ms}$):** $\frac{N(N-1)}{2} T_2^2 = 1.125 \times 10^{-5}\text{ s}^2$ (**$40^2 = 1{,}600\times$ smaller**); the same $u = 10\text{ rad/s}^2$ moves the end-effector by only $\sim 0.22\text{ mm}$ before the horizon ends.

Minimizing the MPC objective $J_{\text{MPC}}(u) \approx w_{\text{eff}}(e - \alpha H^2 u)^2 + N w_u u^2$ with fixed weights ($w_{\text{track}} = 500$, $w_{\text{term}} = 1000$, $w_u = 0.2$) yields the effective proportional gain:

$$u^* = \underbrace{\frac{w_{\text{eff}}\,\alpha\,H^2}{w_{\text{eff}}\,\alpha^2 H^4 + N w_u}}_{K_p(H)}\,e \quad\Longrightarrow\quad K_p(H) \approx \frac{w_{\text{eff}}\,\alpha}{N w_u}\,H^2 \propto (N T_2)^2 \quad (\text{for } w_{\text{eff}}\alpha^2 H^4 \ll N w_u)$$

At $H = 5\text{ ms}$, the tracking gradient is $\sim 10^6\times$ smaller than the control penalty $N w_u$, so the optimizer withholds torque (`305 → 271 Nm`) even as tracking RMSE collapses to `1,775 mm`. Holding $H = N \cdot T_2$ constant as $f_2 = 1/T_2$ increases therefore forces $N \propto 1/T_2$, directly coupling real-time outer-loop rate selection to $\mathcal{O}(N)$ QP complexity and CPU utilization.

---

**Next:** [Co-Design Sweeps, Tail Latency & Benchmarks →](codesign_benchmarks.md)

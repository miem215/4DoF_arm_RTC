# Multi-Rate RMS Architecture & Period Selection (`arm_rt_sched`)

[← Back to Main README](../README.md) · [← System & Baseline](system_and_baseline.md)

---

## 1. Multi-Rate Rate-Monotonic Scheduler & Lock-Free IPC

`arm_rt_sched` splits the single-rate loop into **3 concurrent Rate-Monotonic periodic threads** (`T1 <= T2 <= T3`) communicating strictly over **lock-free, zero-allocation buffers** (no mutexes and no priority inversion on the real-time control path):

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
  - Runs **Liu–Layland utilization bound** and exact **Fixed-Priority Response-Time Analysis (RTA)** against measured WCETs and compares theoretical RTA WCRT vs. measured WCRT.
- **Scheduling & contention modes:**
  - `--pin-mode multicore` — pins `T1`, `T2`, `T3` to separate dedicated cores with RMS priorities.
  - `--pin-mode single` — pins all three tasks onto one core to test uniprocessor RMS preemption and RTA.
  - `--pin-mode unpinned` — OS default scheduler (no affinity, normal priority) as an unscheduled baseline.
  - `--stress-threads <K>` (with optional `--stress-shared`) — spawns background CPU + `4 MB/thread` L2/L3 cache-striding workers to quantify multi-core interference.
  - `--inject-delay-ms <ms>` — injects synthetic compute delay into the NMPC thread for controlled latency–tracking sweeps.

---

## 2. Control–Timing Coupling (`T1` Inner Servo vs. `T2` NMPC Horizon)

In a cascaded multi-rate controller, the inner-loop rate (`1 / T1`) and the outer-loop physical prediction horizon (`H = N · T2`) govern closed-loop performance in fundamentally different ways (see the full summary table in [`rate_experiment_results.md`](../01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md)):

![Multi-Rate Scaling & Hybrid Spin-Wait Timer Results](../01_Diagnostic_Boundaries/figure/rate_scaling_results.png)

- **Inner-loop rate (`T1`) drives estimation & feedback-linearization fidelity:** Increasing UKF + `mj_inverse` execution from `50 Hz` (`arm_rt_sim`) to `500 Hz` and `1 kHz` (`arm_rt_sched`) reduces discretization lag in nonlinear gravity/Coriolis/inertia cancellation (`τ = M(q) q̈_cmd + C(q, q̇) q̇ + g(q)`), improving steady-state EE tracking RMSE (`166.8 → 136.7 → ~128 mm`) and cutting peak torque (`432.7 → 305.4 → 279.2 Nm`).
- **Outer-loop rate (`T2`) cannot be decoupled from physical lookahead (`N · T2`):** Increasing the NMPC rate only improves tracking when horizon steps `N` are scaled proportionally to preserve lookahead (`H >= 200 ms`, e.g. `50 Hz, N = 10` → `100 Hz, N = 20` improves RMSE from `136.7` to `127.5–129.9 mm`). Shrinking `T2` to `0.5 ms` (`2 kHz`) at fixed `N = 10` collapses the preview window to `5 ms` and drives EE RMSE to `1,775 mm`—demonstrating that sub-microsecond timing determinism (`< 0.001 ms` jitter, `0.074 ms` P99 response) cannot rescue a myopic controller.
- **Plant inertia masks moderate `T1` jitter in mean error:** At `1 kHz / 100 Hz`, OS waitable timers suffer a `6.81%` `T1` deadline miss rate (`407 / 5,975`), yet average EE RMSE (`127.54 mm`) appears nearly unchanged relative to hybrid `--spin-wait` (`129.94 mm`, `0.02%` misses). Because manipulator inertia low-pass-filters isolated `~1 ms` jitter in position tracking, average control metrics can conceal eroding real-time safety margins—whereas `--spin-wait` cuts `T1` deadline misses by `400×`, reduces P99 response time `6×` (`1.366 → 0.227 ms`), and smooths peak torque (`286.2 → 279.2 Nm`).
- **Why `500 / 50 / 10 Hz` remains the practical Pareto-optimal default:** Although `1k / 100 Hz` with `--spin-wait` trims unloaded multicore RMSE by `~6.8 mm` (~`0.3%` of the `2 m` sweep) and peak torque by `~26 Nm`, it requires dedicated busy-spinning CPU cores, halves `T2`'s deadline (`20 → 10 ms`), and raises NMPC compute load `~3–4×` (twice the rate at `N = 20`). In contrast, `500 / 50 / 10 Hz` (`N = 10`, `200 ms` lookahead) achieves **`0.00%` `T1` misses (`0 / 2,975`) under standard OS waitable timers** with zero spin-wait CPU burn, strong schedulability headroom under contention, and `124.4 mm` RMSE (`0 / 3,000` misses) in single-core RMS.

---

**Next:** [Co-Design Sweeps, Tail Latency & Benchmarks →](codesign_benchmarks.md)

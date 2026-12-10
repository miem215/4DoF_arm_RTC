# 4DoF_arm_RTC — Real-Time Control & Multi-Rate Scheduling Testbed

A real-time control, estimation, and fault-diagnostics testbed for a **4-DoF compliant robotic arm** (MuJoCo physics with an unmodeled elastic flexure on Joint 2), migrated from a Python research prototype (CasADi/IPOPT) to a **zero-allocation C++20** implementation (Eigen, OSQP, MuJoCo C SDK) and extended with **multi-rate Rate-Monotonic Scheduling (RMS)**, **lock-free IPC**, and **real-time timing profiling**.

Built to investigate the boundary between **control theory and real-time control**: how multi-rate task partitioning, OS scheduling priorities, CPU core pinning, and multi-core cache/memory contention govern Worst-Case Response Time (WCRT), end-to-end latency, closed-loop tracking, and online fault diagnosability.

---

## Table of Contents

- [Repository Structure](#repository-structure)
- [System Architecture](#system-architecture)
  - [0. System Plant & Controller](#0-system-plant--controller)
  - [1. Deterministic C++20 Baseline (`arm_rt_sim`, Single-Rate 50 Hz)](#1-deterministic-c20-baseline-arm_rt_sim-single-rate-50-hz)
    - [Control–Timing Coupling (`T1` Inner Servo vs. `T2` NMPC Horizon)](#controltiming-coupling-t1-inner-servo-vs-t2-nmpc-horizon)
  - [2. Multi-Rate Rate-Monotonic Scheduler & Profiler (`arm_rt_sched`)](#2-multi-rate-rate-monotonic-scheduler--profiler-arm_rt_sched)
- [Control–Computing Co-Design & Tail-Latency Results](#controlcomputing-co-design--tail-latency-results)
  - [Key Co-Design Findings](#key-co-design-findings)
- [Multi-Rate Scheduling Benchmark Table](#multi-rate-scheduling-benchmark-table)
- [Build & Run](#build--run)
  - [Prerequisites](#prerequisites)
  - [Windows (MSVC)](#windows-msvc)
  - [Linux (`g++` / POSIX `SCHED_FIFO`)](#linux-g--posix-sched_fifo)
- [Next Step](#next-step)

---

## Repository Structure

```text
4DoF_arm_RTC/
└── 01_Diagnostic_Boundaries/
    ├── python_rt_sim/               # Original Python prototype (CasADi/IPOPT NMPC, UKF, MuJoCo, diagnostics)
    ├── figure/                      # Diagnostic boundary, co-design Pareto & tail-latency CCDF plots
    └── cpp_port/
        ├── CMakeLists.txt           # Cross-platform CMake (Windows MSVC & Linux g++)
        ├── plot_results.py          # 8-panel control, estimation, torque & fault-residual plotter
        ├── codesign_sweep.py        # Automated horizon/latency/contention sweep & Pareto/CCDF plotter
        └── src/
            ├── kinematics.{hpp,cpp} # Analytical FK & geometric Jacobian
            ├── filter.{hpp,cpp}     # Zero-allocation 8-state Unscented Kalman Filter (UKF)
            ├── nmpc_controller.{hpp,cpp} # Persistent warm-started SQP/OSQP NMPC (<0.2 ms WCET)
            ├── diagnostics.{hpp,cpp}# Online M(q) torque residuals & Hann-windowed spectral fault isolation
            ├── main.cpp             # Single-rate 50 Hz cyclic-executive baseline (arm_rt_sim)
            ├── rt_platform.hpp      # Cross-platform RT primitives (Linux SCHED_FIFO/mlockall/clock_nanosleep & Win32)
            ├── lockfree_buffer.hpp  # Wait-free SeqLockBuffer & cache-line-padded SpscRingBuffer
            ├── rt_profiler.hpp      # Per-job jitter/WCET/WCRT profiler + Liu–Layland & exact RTA
            └── rt_scheduler_main.cpp# Multi-rate 3-thread RMS scheduler & stress benchmark (arm_rt_sched)
```

---

## System Architecture

### 0. System Plant & Controller

![System Plant & Multi-Rate Cascaded Control Architecture](01_Diagnostic_Boundaries/figure/system_block_diagram.png)

#### Physical Plant (`3DoFarm.xml`, MuJoCo `5 kHz` Physics)
- **4-DoF Compliant Manipulator modeled in MuJoCo.
- **Unmodeled Gearbox Compliance:** Between the Joint 2 motor rotor and the shoulder link sits a passive elastic flexure (`joint2_flex`, nominal stiffness `50,000 Nm/rad`, damping `10 N·m·s/rad`), introducing real-world plant–model mismatch against the rigid-body controller.
- **Noisy Sensing & Injected Hardware Fault:** Encoders measure joint positions and velocities with additive Gaussian noise, while a persistent `6.0 Hz`, `1.8 Nm` sinusoidal torque ripple is injected on Joint 2 to simulate a mechanical transmission/ballscrew defect.

#### Control, Estimation & Diagnostic Goals
1. **End-Effector Trajectory Tracking:** Track a moving 3D Cartesian target generated from a continuous sinusoidal shoulder sweep, while respecting joint limits and staying within the actuator torque envelope.
2. **Noise-Rejecting State Estimation (UKF):** Fuse noisy position/velocity measurements through a zero-allocation 8-state Unscented Kalman Filter `(q, dq)` to recover clean joint states below the raw encoder noise floor.
3. **Feedback-Linearized NMPC + Inverse Dynamics:** An SQP/OSQP nonlinear MPC plans optimal joint accelerations over horizon using a double-integrator model and analytical Jacobian for Cartesian tracking; MuJoCo inverse dynamics then computes `τ = M(q) q̈_cmd + C(q, q̇) q̇ + g(q)` to cancel nonlinear inertia, Coriolis, and gravity coupling.
4. **Online Fault Isolation:** Project acceleration residuals through the joint-space inertia matrix (`τ_res = M(q) · acc_res`) and evaluate a Hann-windowed DFT to isolate the Joint 2 defect cleanly—overcoming inertial cross-coupling that otherwise amplifies the signature onto Joint 3 in acceleration space.

---

### 1. Deterministic C++20 Baseline (`arm_rt_sim`, Single-Rate 50 Hz)
All four tasks run sequentially at `50 Hz` (`T = 20.0 ms`) with `5 kHz` MuJoCo physics (`dt = 0.2 ms`), zero per-tick heap allocations, and persistent OSQP KKT factorization updated in-place via shifted primal/dual warm-starts.

Measured Release-mode execution profile (`N = 10`, `15 s` run):

| Task | Mean (ms) | P99 (ms) | WCET (ms) | Utilization (`WCET / 20 ms`) |
|---|---:|---:|---:|---:|
| UKF (State Estimation) | 0.0052 | 0.0084 | 0.0426 | 0.21% |
| NMPC (C++20 / OSQP) | 0.0997 | 0.1285 | 0.1840 | 0.92% |
| Inverse Dynamics (`mj_inverse`) | 0.0175 | 0.0289 | 0.0395 | 0.20% |
| Online Diagnostics (`M(q)` + torque residual) | 0.0013 | 0.0026 | 0.0032 | 0.02% |
| **Total Worst-Case Sum** | — | — | **0.2693** | **1.35%** |

*Control & fault isolation (`t >= 3.0 s`):* EE tracking RMSE `166.8 mm` (phase-lag dominated on a 4.2 m arm sweeping ~2 m), UKF position RMSE `2.51 mrad` (below `3.0 mrad` raw encoder noise), peak torque `432.7 Nm` (`< 500 Nm` limit), and `6.0 Hz` Joint 2 fault cleanly isolated via torque residuals (`1.817 Nm` recovered vs. `1.80 Nm` injected) while reproducing the acceleration-domain amplification trap on Joint 3.

#### Control–Timing Coupling (`T1` Inner Servo vs. `T2` NMPC Horizon)
In a cascaded multi-rate controller, the inner-loop rate (`1 / T1`) and the outer-loop physical prediction horizon (`H = N · T2`) govern closed-loop performance in fundamentally different ways (see full multi-rate scaling measurements in [`rate_experiment_results.md`](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md)):

- **Inner-loop rate (`T1`) drives estimation & feedback-linearization fidelity:** Increasing UKF + `mj_inverse` execution from `50 Hz` (`arm_rt_sim`) to `500 Hz` and `1 kHz` (`arm_rt_sched`) reduces discretization lag in nonlinear gravity/Coriolis/inertia cancellation (`τ = M(q) q̈_cmd + C(q, q̇) q̇ + g(q)`), improving steady-state EE tracking RMSE (`166.8 → 136.7 → ~128 mm`) and cutting peak torque (`432.7 → 305.4 → 279.2 Nm`).
- **Outer-loop rate (`T2`) cannot be decoupled from physical lookahead (`N · T2`):** Increasing the NMPC rate only improves tracking when horizon steps `N` are scaled proportionally to preserve lookahead (`H >= 200 ms`, e.g. `50 Hz, N = 10` → `100 Hz, N = 20` improves RMSE from `136.7` to `127.5–129.9 mm`). Shrinking `T2` to `0.5 ms` (`2 kHz`) at fixed `N = 10` collapses the preview window to `5 ms` and drives EE RMSE to `1,775 mm`—demonstrating that sub-microsecond timing determinism (`< 0.001 ms` jitter, `0.074 ms` P99 response) cannot rescue a myopic controller.
- **Plant inertia masks moderate `T1` jitter in mean error:** At `1 kHz / 100 Hz`, OS waitable timers suffer a `6.81%` `T1` deadline miss rate (`407 / 5,975`), yet average EE RMSE (`127.54 mm`) appears nearly unchanged relative to hybrid `--spin-wait` (`129.94 mm`, `0.02%` misses). Because manipulator inertia low-pass-filters isolated `~1 ms` jitter in position tracking, average control metrics can conceal eroding real-time safety margins—whereas `--spin-wait` cuts `T1` deadline misses by `400×`, reduces P99 response time `6×` (`1.366 → 0.227 ms`), and smooths peak torque (`286.2 → 279.2 Nm`).
- **Why `500 / 50 / 10 Hz` remains the practical Pareto-optimal default:** Although `1k / 100 Hz` with `--spin-wait` trims unloaded multicore RMSE by `~6.8 mm` (~`0.3%` of the `2 m` sweep) and peak torque by `~26 Nm`, it requires dedicated busy-spinning CPU cores, halves `T2`'s deadline (`20 → 10 ms`), and raises NMPC compute load `~3–4×` (twice the rate at `N = 20`). In contrast, `500 / 50 / 10 Hz` (`N = 10`, `200 ms` lookahead) achieves **`0.00%` `T1` misses (`0 / 2,975`) under standard OS waitable timers** with zero spin-wait CPU burn, strong schedulability headroom under contention, and `124.4 mm` RMSE (`0 / 3,000` misses) in single-core RMS.

---

### 2. Multi-Rate Rate-Monotonic Scheduler & Profiler (`arm_rt_sched`)

Splits the cyclic loop into **3 concurrent Rate-Monotonic periodic threads** communicating strictly over **lock-free, zero-allocation buffers** (no mutexes and no priority inversion on the real-time control path):

```text
  [T1: 500 Hz, High Prio] ── SeqLockBuffer (StateSnapshot) ──▶ [T2: 50 Hz, Medium Prio]
  Sensor + UKF + mj_inverse                                    SQP/OSQP NMPC Optimizer
  + MuJoCo step (2 ms)    ◀── SeqLockBuffer (ControlCommand) ──┘
         │
         └── SpscRingBuffer (DiagnosticSample, 1024-slot) ──▶ [T3: 10 Hz, Low Prio]
                                                               Online M(q) Torque Residuals
                                                               & Sliding-Window 6 Hz DFT
```

- **Cross-platform RT layer (`rt_platform.hpp`):**
  - **Linux:** `SCHED_FIFO` priorities (`80 / 60 / 40`), `pthread_setaffinity_np`, `mlockall(MCL_CURRENT | MCL_FUTURE)`, and `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`.
  - **Windows:** `SetThreadPriority` (`TIME_CRITICAL / ABOVE_NORMAL / BELOW_NORMAL`), `SetThreadAffinityMask`, `timeBeginPeriod(1)`, and high-resolution waitable timers (`CREATE_WAITABLE_TIMER_HIGH_RESOLUTION`).
- **Real-time profiling & schedulability (`rt_profiler.hpp`):**
  - Records per-job **release jitter**, **execution time (WCET)**, **response time (WCRT)**, **deadline misses**, **fresh NMPC end-to-end sensor-to-actuator latency**, and **ZOH command age**.
  - Runs **Liu–Layland utilization bound** and exact **Fixed-Priority Response-Time Analysis (RTA)** against measured WCETs and compares theoretical RTA WCRT vs. measured WCRT.
- **Scheduling & contention modes:**
  - `--pin-mode multicore` — pins `T1`, `T2`, `T3` to separate dedicated cores with RMS priorities.
  - `--pin-mode single` — pins all three tasks onto one core to test uniprocessor RMS preemption and RTA.
  - `--pin-mode unpinned` — OS default scheduler (no affinity, normal priority) as an unscheduled baseline.
  - `--stress-threads <K>` (with optional `--stress-shared`) — spawns background CPU + 4 MB/thread L2/L3 cache-striding workers to quantify multi-core interference.
  - `--inject-delay-ms <ms>` — injects synthetic compute delay into the NMPC thread for controlled latency–tracking sweeps.

---

## Control–Computing Co-Design & Tail-Latency Results

Generated sequentially via `python codesign_sweep.py` on a 12-logical-core Windows laptop (`6.0 s` per configuration, `stiffness = 50000 Nm/rad`; desktop Windows imposes an OS timer jitter floor relative to bare-metal Linux `PREEMPT_RT`):

![Control-Computing Co-Design Trade-Offs](01_Diagnostic_Boundaries/figure/codesign_pareto.png)

![Real-Time Tail-Latency CCDF](01_Diagnostic_Boundaries/figure/rt_tail_latency_ccdf.png)

### Key Co-Design Findings
1. **Horizon Pareto Frontier (`(a)`):** At `N = 5`, insufficient lookahead degrades EE tracking RMSE to `401.6 mm`. Increasing to `N = 15` reaches the **Pareto knee** (`126.3 mm` RMSE at `0.198 ms` mean NMPC compute); pushing to `N = 20..30` adds ~50% more solve time (`0.243–0.303 ms`) for negligible tracking gain (`124.6–125.7 mm`).
2. **Real-Time Deadline Overrun Cliff (`(b)`):** Under injected NMPC compute latency (`N = 10`, `T2 = 20 ms`), tracking remains flat (`124–129 mm`) up to `15 ms` compute time, begins degrading at `18 ms` (`137.4 mm`, `7` misses), and jumps sharply once compute crosses the `20 ms` deadline (`22 ms` → `100%` T2 deadline misses, effective NMPC rate halves from `50 Hz` to `25 Hz`, max ZOH command age jumps from `48 ms` to `142.5 ms`, and RMSE rises to `163.8 mm`, reaching `173.4 mm` at `30 ms`).
3. **Scheduling & Multi-Core Contention (`(c)`, `(d)` & CCDF):**
   - Under `8` system-wide cache-thrashing stress threads (`32 MB` LLC working set), **Multicore RMS** cuts T1 (`500 Hz`) deadline miss rate by **3.7×** (`3.1%` vs. `11.6%` under unpinned OS scheduling).
   - Under **shared-core stress (`single + 4 shared stress threads`)**, RMS priority isolation keeps T1 at **0 / 3000 misses** (`WCRT = 1.36 ms < 2.0 ms`) and T2 at **0 misses** (`WCRT = 1.18 ms < 20 ms`), while low-priority T3 sheds diagnostic frames gracefully via the wait-free SPSC ring without blocking control.
   - Co-locating `T1` and `T2` on a single P-core (`Single-Core RMS`) yields the lowest fresh NMPC E2E P99 latency (`2.3–6.5 ms`) across loads due to shared L1/L2 cache locality on `SeqLockBuffer` and avoidance of cross-core OS wake-up overhead.

---

## Multi-Rate Scheduling Benchmark Table

Representative standalone runs (`N = 10`, `stiffness = 50000 Nm/rad`):

| Mode & Load | T1 (500 Hz) Jitter P99 | T1 WCRT (`T = 2 ms`) | T1 Misses | T2 (50 Hz) WCRT (`T = 20 ms`) | T2 Misses | Fresh NMPC E2E P99 | EE RMSE | Online 6 Hz Isol. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `single` (1-core RMS), unloaded | 1.07 ms | 1.92 ms | **0 / 3000** | 1.63 ms | 0 | 2.99 ms | 124.4 mm | 100% |
| `single` + 4 shared-core stress threads | 0.57 ms | 1.36 ms | **0 / 3000** | 1.18 ms | 0 | 2.31 ms | 124.4 mm | 100% |
| `multicore`, unloaded | 0.93 ms | 2.59 ms | 5 / 3000 | 20.33 ms | 1 | 4.61 ms | 131.6 mm | 100% |
| `multicore` + 8 LLC stress threads | 4.01 ms | 14.06 ms | 94 / 3000 | 28.37 ms | 6 | 13.40 ms | 136.2 mm | 100% |
| `unpinned` (OS default) + 8 LLC stress threads | 1.38 ms | 4.90 ms | **348 / 3000** | 3.59 ms | 0 | 6.84 ms | **140.9 mm** | 100% |

*Note: Moving UKF + `mj_inverse` from 50 Hz (`arm_rt_sim`) to the 500 Hz inner loop (`arm_rt_sched`) also improved steady-state EE tracking RMSE from `166.8 mm` to `~124–132 mm` and reduced peak torque from `433 Nm` to `~300–353 Nm`.*

---

## Build & Run

### Prerequisites
- CMake `>= 3.25`, C++20 compiler (MSVC 2022 on Windows, `g++`/`clang++` on Linux)
- [MuJoCo C SDK](https://github.com/google-deepmind/mujoco/releases) (`MUJOCO_DIR` pointing to the SDK root containing `include/` and `lib/`)
- Eigen 3.4.0 and OSQP v1.0.0 are fetched automatically via CMake `FetchContent`.

### Windows (MSVC)
```powershell
cd 01_Diagnostic_Boundaries/cpp_port
cmake -S . -B build -DMUJOCO_DIR="D:/MuJoCo"
cmake --build build --config Release --target arm_rt_sim arm_rt_sched

# 1. Single-rate 50 Hz baseline + control plot
.\build\Release\arm_rt_sim.exe
python plot_results.py sim_log.csv

# 2. Multi-rate RMS scheduler (multicore / single / unpinned + optional contention)
.\build\Release\arm_rt_sched.exe --duration 10 --pin-mode multicore --csv-timing timing.csv --csv-control ctrl.csv
.\build\Release\arm_rt_sched.exe --duration 10 --pin-mode single --stress-threads 4 --stress-shared

# 3. Full control-computing co-design sweep & Pareto / CCDF plots
python codesign_sweep.py --duration 6.0
```

### Linux (`g++` / POSIX `SCHED_FIFO`)
```bash
cd 01_Diagnostic_Boundaries/cpp_port
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMUJOCO_DIR="$HOME/mujoco"
cmake --build build -j --target arm_rt_sim arm_rt_sched

# Run with SCHED_FIFO real-time priorities & mlockall (requires sudo or CAP_SYS_NICE)
sudo ./build/arm_rt_sched --duration 10 --pin-mode multicore --csv-timing timing_linux.csv
sudo python3 codesign_sweep.py --duration 6.0
```

---

## Next Step
- **Linux `SCHED_FIFO` + `stress-ng` Benchmark:** Run `codesign_sweep.py` on Linux (WSL2 / Ubuntu Live USB) to compare POSIX `SCHED_FIFO` + `mlockall` tail-latency CCDFs against the Windows baseline above.

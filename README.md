# 4DoF_arm_RTC — Real-Time Control & Multi-Rate Scheduling Testbed

A real-time control, estimation, and fault-diagnostics testbed for a **4-DoF compliant robotic arm** (MuJoCo physics with an unmodeled elastic flexure on Joint 2), migrated from a Python research prototype (CasADi/IPOPT) to a **zero-allocation C++20** implementation (Eigen, OSQP, MuJoCo C SDK) and extended with **multi-rate Rate-Monotonic Scheduling (RMS)**, **lock-free IPC**, and **real-time timing profiling**.

Built to investigate the boundary between **control theory and computational platforms**: how multi-rate task partitioning, OS scheduling priorities, CPU core pinning, and multi-core cache/memory contention govern Worst-Case Response Time (WCRT), end-to-end latency, closed-loop tracking, and online fault diagnosability.

---

## Repository Structure

```text
4DoF_arm_RTC/
└── 01_Diagnostic_Boundaries/
    ├── python_rt_sim/               # Original Python prototype (CasADi/IPOPT NMPC, UKF, MuJoCo, diagnostics)
    ├── figure/                      # Diagnostic boundary & sensitivity analysis plots
    └── cpp_port/
        ├── CMakeLists.txt           # Cross-platform CMake (Windows MSVC & Linux g++)
        ├── plot_results.py          # 8-panel control, estimation, torque & fault-residual plotter
        └── src/
            ├── kinematics.{hpp,cpp} # Analytical FK & geometric Jacobian
            ├── filter.{hpp,cpp}     # Zero-allocation 8-state Unscented Kalman Filter (UKF)
            ├── nmpc_controller.{hpp,cpp} # Persistent warm-started SQP/OSQP NMPC (<0.2 ms WCET)
            ├── main.cpp             # Single-rate 50 Hz cyclic-executive baseline (arm_rt_sim)
            ├── rt_platform.hpp      # Cross-platform RT primitives (Linux SCHED_FIFO/mlockall/clock_nanosleep & Win32)
            ├── lockfree_buffer.hpp  # Wait-free SeqLockBuffer & cache-line-padded SpscRingBuffer
            ├── rt_profiler.hpp      # Per-job jitter/WCET/WCRT profiler + Liu–Layland & exact RTA
            └── rt_scheduler_main.cpp# Multi-rate 3-thread RMS scheduler & stress benchmark (arm_rt_sched)
```

---

## System Architecture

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

## Preliminary Multi-Rate Profiling Results

Measured in Release mode on a 12-logical-core Windows laptop (`N = 10`, `stiffness = 50000 Nm/rad`; desktop Windows imposes an OS timer jitter floor relative to bare-metal Linux `PREEMPT_RT`):

| Mode & Load | T1 (500 Hz) Jitter P99 | T1 WCRT (`T = 2 ms`) | T1 Misses | T2 (50 Hz) WCRT (`T = 20 ms`) | T2 Misses | Fresh NMPC E2E P99 | EE RMSE | Online 6 Hz Isol. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `multicore`, unloaded | 0.97 ms | 2.34 ms | 1 / 4000 | 2.59 ms | 0 | 4.39 ms | 133.4 mm | 100% |
| `single` (1-core RMS), unloaded | 1.06 ms | 2.47 ms | 3 / 3000 | 1.97 ms | 0 | 2.64 ms | 126.0 mm | 100% |
| `single` + 4 shared-core stress threads | 0.57 ms | 1.57 ms | **0 / 3000** | 1.26 ms | 0 | 2.36 ms | 124.4 mm | 100% *(269 T3 drops)* |
| `multicore` + 8 LLC stress threads | 4.19 ms | 13.85 ms | 204 / 3000 | 24.23 ms | 1 | 12.11 ms | 126.1 mm | 100% |
| `unpinned` (OS default) + 8 LLC stress threads | **5.29 ms** | **33.17 ms** | **851 / 3000** | **70.08 ms** | **9** | **26.65 ms** | 129.7 mm | 100% |

Key observations from Step 1 profiling:
1. **Multi-rate 500 Hz inner loop improves control fidelity:** Updating UKF and `mj_inverse` at 500 Hz (while NMPC remains at 50 Hz) reduced steady-state EE tracking RMSE from `166.8 mm` to `126–133 mm` and peak torque from `433 Nm` to `~325 Nm`.
2. **Priority isolation & graceful degradation under overload:** Under shared-core contention (`single + 4 shared stress threads`), RMS priorities preserved `0` deadline misses on T1 and T2 while low-priority T3 shed samples cleanly via the wait-free SPSC ring without blocking the control loops.
3. **Multi-core cache/memory interference vs. OS default scheduling:** Under 8 cache-thrashing threads (`32 MB` total working set), T1's average execution time rose ~3.7× due to shared LLC/memory-bus contention, while RMS priority + core pinning still cut T1 deadline misses by **4.2×** (`204` vs. `851`) and T2 WCRT by **2.9×** (`24.2 ms` vs. `70.1 ms`) compared to `unpinned` OS scheduling.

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
```

### Linux (`g++` / POSIX `SCHED_FIFO`)
```bash
cd 01_Diagnostic_Boundaries/cpp_port
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMUJOCO_DIR="$HOME/mujoco"
cmake --build build -j --target arm_rt_sim arm_rt_sched

# Run with SCHED_FIFO real-time priorities & mlockall (requires sudo or CAP_SYS_NICE)
sudo ./build/arm_rt_sched --duration 10 --pin-mode multicore --csv-timing timing_linux.csv
```

---

## Next Milestones (In Progress)
- **Control–Computing Co-Design Sweep & Pareto Plots:** Automated sweeps over NMPC horizon `N ∈ {5, 10, 20, 30}`, `max_iter`, injected compute delay, and multi-core load, plotting tail-latency CCDFs and `WCET / P99 Jitter` vs. `EE Tracking RMSE` & `6 Hz Fault SNR`.
- **Linux `SCHED_FIFO` + `stress-ng` Verification:** Collect and publish native/WSL2 Linux timing tables alongside the Windows results above.

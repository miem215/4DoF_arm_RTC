# C++20 Real-Time Implementation Notes (`cpp_port`)

[← Back to Main README](../../README.md) · [Build & Run Guide](../../docs/build_and_run.md)

This document explains the low-level C++20, numerical-solver, and OS-level design choices used inside `cpp_port/` to keep per-tick execution deterministic and microsecond-fast (`0.135 ms` total single-rate WCET on Linux).

---

## 1. Source Map

| File | Responsibility |
|---|---|
| [`src/rt_scheduler_main.cpp`](src/rt_scheduler_main.cpp) | Multi-rate 3-thread RMS runtime (`T1` Servo+UKF+ID, `T2` NMPC, `T3` Diagnostics), CLI, and CSV exporters (`arm_rt_sched`) |
| [`src/main.cpp`](src/main.cpp) | Sequential single-rate `50 Hz` WCET baseline (`arm_rt_sim`) |
| [`src/rt_platform.hpp`](src/rt_platform.hpp) | OS RT primitives: Linux `SCHED_FIFO`, `pthread_setaffinity_np`, `mlockall`, `clock_nanosleep` (plus Win32 dev fallback) |
| [`src/lockfree_buffer.hpp`](src/lockfree_buffer.hpp) | Lock-free `SeqLockBuffer<T>` (wait-free writer) and cache-line-padded wait-free `SpscRingBuffer<T, N>` |
| [`src/rt_profiler.hpp`](src/rt_profiler.hpp) | Pre-allocated per-job profiler, percentile stats, Liu–Layland bound, and exact RTA solver |
| [`src/nmpc_controller.cpp`](src/nmpc_controller.cpp) | Real-Time Iteration (RTI) SQP controller backed by OSQP v1.0.0 |
| [`src/filter.cpp`](src/filter.cpp) | Fixed-size Eigen 8-state Unscented Kalman Filter (UKF) |
| [`src/kinematics.cpp`](src/kinematics.cpp) | Analytical 4-DoF forward kinematics and `3×4` geometric Jacobian |
| [`src/diagnostics.cpp`](src/diagnostics.cpp) | MuJoCo inertia extraction (`mj_fullM`), torque-residual projection, and Hann-windowed `6 Hz` DFT |
| [`run_linux_benchmark.sh`](run_linux_benchmark.sh) | Turnkey Ubuntu build & `SCHED_FIFO` + `stress-ng` benchmark runner |
| [`codesign_sweep.py`](codesign_sweep.py) | Automated horizon, delay, contention, and `stress-ng` sweep & plotting script |

---

## 2. Deterministic Memory Discipline (Zero Per-Tick Heap Allocations)

Dynamic memory allocation (`malloc` / `new` / growing `std::vector`) inside a real-time loop acquires global allocator locks and can trigger OS page faults, producing millisecond-scale latency spikes.

- **Pre-allocation at startup:** All solver matrices (`A_`, `P_`, `c_`, `l_`, `u_`, warm-start vectors), UKF fixed-size Eigen matrices (`Matrix<double, 8, 17>`), telemetry logs, and `TaskProfiler` record vectors are sized and reserved **once before the real-time threads release**.
- **Page locking on Linux (`mlockall`):** `rt::ProcessRtGuard` in [`src/rt_platform.hpp`](src/rt_platform.hpp) calls `mlockall(MCL_CURRENT | MCL_FUTURE)` so the kernel pins all current and future process pages in RAM, preventing minor/major page-fault stalls during control execution. *(On bare-metal deployments, zero post-warmup allocations and page faults can be audited directly via `mallinfo2()` and `getrusage(RUSAGE_SELF)`.)*

---

## 3. Fast SQP / OSQP Solver Design (`src/nmpc_controller.cpp`)

Each `T2` tick linearizes the kinematics around the current trajectory and solves a convex Quadratic Program (QP):
$$\min_z \; \frac{1}{2} z^\top P z + c^\top z \quad \text{s.t.} \quad l \le A z \le u$$
where $z = [x_0, \dots, x_N, u_0, \dots, u_{N-1}]^\top$ stacks the horizon states and joint acceleration commands.

Two implementation techniques keep mean solve time around **`0.07 ms`** (`< 0.11 ms` WCET):

### a) Persistent OSQP Workspace & In-Place KKT Updates
- Inside OSQP (ADMM), each iteration solves a sparse KKT linear system using an $LDL^\top$ factorization (via QDLDL):
  $$\begin{bmatrix} P + \sigma I & A^\top \\ A & -\rho^{-1} I \end{bmatrix} \begin{bmatrix} \tilde{z} \\ \nu \end{bmatrix} = \text{rhs}$$
- Because the **sparsity pattern** of $P$ (block-diagonal $4\times 4$ Gauss–Newton Hessians $J(q)^\top J(q)$) and $A$ (double-integrator dynamics) never changes across ticks, `NMPCController` builds the compressed sparse column (CSC) pattern **once in the constructor** (`initCostMatrixPattern()` / `initSolver()`).
- On every tick, `updateCostMatrices()` overwrites `P_.valuePtr()` and `c_.data()` directly and pushes only the updated numerical values via `osqp_update_data_mat()` and `osqp_update_data_vec()`. OSQP keeps the same workspace and symbolic elimination tree alive without reallocation.

### b) Time-Shifted Primal / Dual Warm-Starts
- **Primal variables ($z$):** optimal states and controls $[x_0^*, \dots, x_N^*, u_0^*, \dots, u_{N-1}^*]$ from the previous solve.
- **Dual variables ($y$):** Lagrange multipliers on the dynamics and joint-limit constraints $l \le A z \le u$.
- Since one control period $\Delta t$ has elapsed between ticks, last tick's prediction for step $k+1$ is an accurate initial guess for step $k$ now:
  $$x^{\text{warm}}_k \leftarrow x^{*,\text{prev}}_{k+1}, \qquad u^{\text{warm}}_k \leftarrow u^{*,\text{prev}}_{k+1}, \qquad y^{\text{warm}}_k \leftarrow y^{*,\text{prev}}_{k+1}$$
- Passing `(z_warm_, y_warm_)` to `osqp_warm_start()` reduces ADMM iterations from ~100+ (cold start) down to **~18–20 iterations per tick**. If a solve ever fails, `osqp_cold_start()` resets solver state and a PD fallback protects the arm.

---

## 4. Lock-Free Inter-Thread Communication (`src/lockfree_buffer.hpp`)

Standard mutexes between threads of different priorities (`T1 > T2 > T3`) risk **priority inversion** (a low-priority thread holding a lock blocks a high-priority control loop). All inter-thread payloads are trivially copyable structs exchanged without locks:

- **`SeqLockBuffer<T>` (`T1 ↔ T2`):** Single-writer, multi-reader latest-value snapshot buffer using a monotonic atomic sequence counter with explicit acquire/release fences (`memory_order_acquire` / `memory_order_release`) so payload writes remain ordered between the odd/even sequence increments even on weakly-ordered architectures (`aarch64`). Writers never block (`wait-free`); readers are `lock-free` and retry only if a write overlaps the copy.
- **`SpscRingBuffer<T, 4096>` (`T1 → T3`):** Power-of-two single-producer, single-consumer bounded ring buffer with `alignas(64)` cache-line padding on `head_`, `tail_`, and `dropped_` to eliminate cross-core false sharing. Under severe overload, low-priority diagnostics drop frames cleanly instead of stalling `T1`.

---

## 5. OS Real-Time Primitives & CMake Linking

- **Linux (`__linux__`):**
  - Thread priorities: `pthread_setschedparam(th, SCHED_FIFO, ...)` (`80 / 60 / 40` for `T1 / T2 / T3`).
  - Core affinity: `pthread_setaffinity_np` pinning `T1/T2/T3` to cores `1/2/3` (leaving core `0` for OS housekeeping) in `multicore` mode, or sharing core `1` in `single` mode.
  - Periodic wake-up: absolute monotonic sleep `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` (eliminates cumulative timer drift).
  - Shared-library linking under `sudo`: [`CMakeLists.txt`](CMakeLists.txt) embeds `BUILD_RPATH` pointing to `libmujoco.so` so `sudo ./build_linux/arm_rt_sched` resolves MuJoCo even when `sudo` strips `LD_LIBRARY_PATH`.
- **Windows (`_WIN32`, development host):** `SetThreadPriority`, `SetThreadAffinityMask`, `timeBeginPeriod(1)`, and `CreateWaitableTimerExW(CREATE_WAITABLE_TIMER_HIGH_RESOLUTION)`, plus an optional hybrid `--spin-wait` mode for sub-millisecond release precision.

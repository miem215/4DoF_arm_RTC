# 4DoF_arm_RTC — Real-Time Control & Multi-Rate Scheduling Testbed

A **zero-allocation C++20** real-time control, state-estimation, and fault-diagnostics testbed (Eigen, OSQP, MuJoCo C SDK) for a **4-DoF compliant robotic arm** with an unmodeled elastic flexure on Joint 2 and an injected `6.0 Hz` torque fault.

**Research focus:** Quantifying the boundary between **control theory and real-time computing**—how multi-rate task partitioning (`T1 / T2 / T3`), MPC prediction horizon (`N · T2`), OS scheduling priorities (RMS), CPU core pinning, and cache contention govern Worst-Case Response Time (WCRT), end-to-end latency, tracking accuracy, and online fault diagnosability.

---

## Key Results at a Glance

| Dimension | Headline Result | Deep Dive |
|---|---|---|
| **Deterministic C++20 Port** | Single-rate `50 Hz` total WCET **`0.269 ms`** (`1.35%` util; NMPC `< 0.19 ms`) | [System & Baseline](docs/system_and_baseline.md) |
| **Multi-Rate Partitioning** | Moving UKF + `mj_inverse` to `500 Hz` cuts EE RMSE **`166.8 → 124.4 mm`** & peak torque **`433 → 305 Nm`** | [Multi-Rate Architecture](docs/multirate_architecture.md) |
| **Rate vs. Horizon (`N · T2`)** | `500 / 50 / 10 Hz` (`N = 10`, `200 ms`) is Pareto-optimal (**`0%` misses** on OS timers); collapsing `N · T2` to `5 ms` at `10k / 2k Hz` blows RMSE to **`1,775 mm`** | [Rate Scaling Results](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md) |
| **Deadline Overrun Cliff** | Crossing `T2 = 20 ms` flips NMPC from `50 Hz → 25 Hz`, spiking max command age **`48 → 142.5 ms`** & RMSE **`127 → 164 mm`** | [Co-Design & Benchmarks](docs/codesign_benchmarks.md) |
| **Scheduling & Contention** | Multicore RMS cuts `T1` misses **`3.7×`** under 8 LLC stress threads; single-core RMS holds **`0 / 3000` misses** under 4 shared stress threads | [Co-Design & Benchmarks](docs/codesign_benchmarks.md) |
| **Failure Isolation** | `M(q)` torque-residual DFT keeps **`100%`** `6.0 Hz` Joint 2 fault isolation across all 24 latency & contention sweeps | [System & Baseline](docs/system_and_baseline.md) |

---

## Visual Overview

### 1. System Plant & Multi-Rate Cascaded Architecture
The physical plant is a 4-DoF compliant robotic arm simulated in MuJoCo at `5 kHz` (`dt = 0.2 ms`) with an unmodeled elastic gearbox flexure on Joint 2 (`50,000 Nm/rad`), noisy joint encoders, and a persistent `6.0 Hz` sinusoidal torque fault. The closed-loop system is decomposed into four distinct tasks: 8-state UKF estimation, SQP/OSQP NMPC planning, inverse dynamics (`mj_inverse`), and online spectral fault diagnostics (`M(q)` torque residuals + `6 Hz` DFT). We first run these tasks sequentially in a [deterministic single-rate `50 Hz` C++20 baseline (`main.cpp` / `arm_rt_sim`)](docs/system_and_baseline.md) to measure each task's execution time and WCET. Guided by those per-task timings—rather than throttling fast estimation and inverse dynamics to the `50 Hz` NMPC—we split execution into a [three-thread **Rate-Monotonic (RMS)** multi-rate architecture](docs/multirate_architecture.md) (`T1: 500 Hz` UKF + `mj_inverse`, `T2: 50 Hz` OSQP NMPC, `T3: 10 Hz` online `6 Hz` DFT) communicating strictly via wait-free `SeqLockBuffer` and `SpscRingBuffer` to eliminate mutexes and priority inversion.

![System Plant & Multi-Rate Cascaded Control Architecture](01_Diagnostic_Boundaries/figure/system_block_diagram.png)

---

### 2. Multi-Rate Period Scaling & MPC Horizon Coupling (`T1` vs. `T2`)
Because the single-rate C++20 tasks finish in microseconds, a natural question is how fast `T1`, `T2`, and `T3` *should* run—and whether pushing rates to `1 kHz` or `10 kHz` improves closed-loop control. In our [multi-rate scaling & `--spin-wait` experiments](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md), we compare `500 / 50 / 10 Hz`, `1k / 100 / 20 Hz`, and `10k / 2k / 100 Hz` under standard OS waitable timers vs. a hybrid `--spin-wait` timer (see the full [control–timing coupling analysis](docs/multirate_architecture.md#2-controltiming-coupling-t1-inner-servo-vs-t2-nmpc-horizon)). Two key findings stand out: shrinking `T2` to `0.5 ms` at fixed `N = 10` collapses the physical preview horizon (`H = N · T2 = 5 ms`) and drives RMSE to `1,775 mm` despite sub-microsecond jitter, whereas `500 / 50 / 10 Hz` (`N = 10`, `200 ms`) achieves **`0.00%` misses** on standard OS timers without burning dedicated busy-spin cores.

![Multi-Rate Scaling & Hybrid Spin-Wait Timer Results](01_Diagnostic_Boundaries/figure/rate_scaling_results.png)

---

### 3. Control–Computing Co-Design Trade-Offs
With `500 / 50 / 10 Hz` fixed as the operating baseline, our [control–computing co-design sweeps](docs/codesign_benchmarks.md) map the boundary between algorithmic complexity, compute latency, OS contention, and physical tracking accuracy. Panels `(a)`–`(d)` vary the NMPC horizon (`N = 5..30`), synthetic NMPC compute delay (`0..30 ms`), and background LLC cache-thrashing stress threads (`0..8`), exposing the **`N = 15` Pareto knee**, the sharp **`20 ms` deadline overrun cliff** (where missing `T2` halves the effective NMPC rate from `50 Hz` to `25 Hz`), and the end-to-end latency advantage of L1/L2 cache locality under `Single-Core RMS`.

![Control-Computing Co-Design Trade-Offs](01_Diagnostic_Boundaries/figure/codesign_pareto.png)

---

### 4. Real-Time Tail-Latency CCDF
Average execution time hides the rare worst-case stalls that trigger real-time deadline misses. The log-scale complementary CDF `P(Response Time >= x)` below plots the full response-time tails (wake-up jitter + compute + preemption) of `T1` (`2.0 ms` deadline, red dashed line) and `T2` (`20.0 ms` deadline) across `Single-Core RMS`, `Multicore RMS`, and `Unpinned` OS scheduling under shared-core and `32 MB` LLC contention (see the [full scheduling benchmark table](docs/codesign_benchmarks.md#2-multi-rate-scheduling-benchmark-table)). Curves that drop steeply to the left of the red dashed line remain deterministic (`0%` misses); any tail crossing to the right directly reads out the deadline miss rate.

![Real-Time Tail-Latency CCDF](01_Diagnostic_Boundaries/figure/rt_tail_latency_ccdf.png)

---

## Documentation & Repository Map

| Section | Document | Contents |
|---|---|---|
| **1. Plant & Baseline** | [`docs/system_and_baseline.md`](docs/system_and_baseline.md) | MuJoCo compliant arm model, UKF/NMPC/fault-isolation goals, single-rate `50 Hz` C++20 WCET table |
| **2. Multi-Rate RMS & Rates** | [`docs/multirate_architecture.md`](docs/multirate_architecture.md) | 3-thread RMS design, lock-free IPC, RTA profiler, `T1`/`T2` horizon coupling & `500/50/10 Hz` rationale |
| **3. Rate Scaling Data** | [`01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md`](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md) | `500/50` vs. `1k/100` (OS & `--spin-wait`) vs. `10k/2k` measured summary table |
| **4. Co-Design & Benchmarks** | [`docs/codesign_benchmarks.md`](docs/codesign_benchmarks.md) | Horizon Pareto, `20 ms` deadline cliff, LLC contention analysis, and full scheduling benchmark table |
| **5. Build & Run** | [`docs/build_and_run.md`](docs/build_and_run.md) | Prerequisites, Windows MSVC & Linux `SCHED_FIFO` build/run commands, and next steps |

```text
4DoF_arm_RTC/
├── README.md                          # Visual executive overview (this file)
├── docs/                              # Detailed architecture, co-design, benchmark & build docs
└── 01_Diagnostic_Boundaries/
    ├── python_rt_sim/                 # Original Python/CasADi/IPOPT prototype & 3DoFarm.xml
    ├── figure/                        # Architecture, rate-scaling, Pareto & CCDF figures
    └── cpp_port/                      # Zero-allocation C++20 port (arm_rt_sim, arm_rt_sched, sweeps)
```

---

## Quick Start

```powershell
cd 01_Diagnostic_Boundaries/cpp_port
cmake -S . -B build -DMUJOCO_DIR="D:/MuJoCo"
cmake --build build --config Release --target arm_rt_sim arm_rt_sched
.\build\Release\arm_rt_sched.exe --duration 10 --pin-mode multicore
```

→ Full Windows (MSVC) and Linux (`g++` / POSIX `SCHED_FIFO` + `mlockall`) instructions in [`docs/build_and_run.md`](docs/build_and_run.md).

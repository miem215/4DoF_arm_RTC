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
Three concurrent **Rate-Monotonic** threads (`T1: 500 Hz` UKF + `mj_inverse` + `5 kHz` MuJoCo plant, `T2: 50 Hz` OSQP NMPC, `T3: 10 Hz` online `6 Hz` torque-residual DFT) communicate strictly via wait-free `SeqLockBuffer` and `SpscRingBuffer`—eliminating mutexes and priority inversion.

![System Plant & Multi-Rate Cascaded Control Architecture](01_Diagnostic_Boundaries/figure/system_block_diagram.png)

→ **Read details:** [System Plant, Controller & 50 Hz Baseline (`docs/system_and_baseline.md`)](docs/system_and_baseline.md) · [Multi-Rate RMS Architecture (`docs/multirate_architecture.md`)](docs/multirate_architecture.md)

---

### 2. Multi-Rate Period Scaling & MPC Horizon Coupling (`T1` vs. `T2`)
Sub-microsecond timing precision (`--spin-wait`) cannot rescue a collapsed prediction horizon (`N · T2 = 5 ms` → `1,775 mm` RMSE), while `500 / 50 / 10 Hz` (`N = 10`, `200 ms`) achieves **`0.00%` misses** under standard OS timers without burning busy-spin cores.

![Multi-Rate Scaling & Hybrid Spin-Wait Timer Results](01_Diagnostic_Boundaries/figure/rate_scaling_results.png)

→ **Read details:** [Multi-Rate Scaling & Spin-Wait Results (`rate_experiment_results.md`)](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md) · [Control–Timing Coupling (`docs/multirate_architecture.md`)](docs/multirate_architecture.md#2-controltiming-coupling-t1-inner-servo-vs-t2-nmpc-horizon)

---

### 3. Control–Computing Co-Design Trade-Offs
Sweeping NMPC horizon (`N = 5..30`), synthetic compute delay (`0..30 ms`), and multi-core cache contention (`0..8` stress threads) exposes the **`N = 15` Pareto knee**, the sharp **`20 ms` deadline overrun cliff**, and the latency benefits of L1/L2 locality in single-core RMS.

![Control-Computing Co-Design Trade-Offs](01_Diagnostic_Boundaries/figure/codesign_pareto.png)

→ **Read details:** [Co-Design Sweeps & Full Benchmark Table (`docs/codesign_benchmarks.md`)](docs/codesign_benchmarks.md)

---

### 4. Real-Time Tail-Latency CCDF
Log-scale complementary CDF `P(Response Time >= x)` contrasting `Single-Core RMS`, `Multicore RMS`, and `Unpinned` OS scheduling under shared-core and `32 MB` LLC cache contention against `T1` (`2.0 ms`) and `T2` (`20.0 ms`) deadlines.

![Real-Time Tail-Latency CCDF](01_Diagnostic_Boundaries/figure/rt_tail_latency_ccdf.png)

→ **Read details:** [Tail-Latency Analysis & Scheduling Table (`docs/codesign_benchmarks.md`)](docs/codesign_benchmarks.md#2-multi-rate-scheduling-benchmark-table)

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

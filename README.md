# 4DoF_arm_RTC — Real-Time Control & Multi-Rate Scheduling Testbed

A **C++20** real-time control, state-estimation, and fault-diagnostics testbed (Eigen, OSQP, MuJoCo C SDK) for a **4-DoF compliant robotic arm** with an unmodeled elastic flexure on Joint 2 and an injected `6.0 Hz` torque fault.

---

## Research Goal & Questions

> **Research Goal:** Characterize and co-design the cyber-physical coupling between fixed-priority **Rate-Monotonic Scheduling** (`SCHED_FIFO`, core affinity, `mlockall`, lock-free IPC) and closed-loop **Nonlinear MPC + UKF + online fault diagnosability** in a multi-rate robotic manipulator under resource contention and unmodeled mechanical compliance.

- **RQ1 (Multi-Rate Partitioning & Period–Horizon Coupling):** How should estimation/inverse dynamics (`T1`), nonlinear optimization (`T2`), and spectral diagnostics (`T3`) be partitioned across rates without collapsing the MPC prediction horizon (`H = N · T2`)?
- **RQ2 (Deadline Overruns & Tail-Latency Sensitivity):** How do compute latency, deadline misses, and OS wake-up jitter propagate into closed-loop tracking accuracy and online fault isolation?
- **RQ3 (OS Scheduling & Contention Isolation):** To what extent do POSIX `SCHED_FIFO`, `mlockall`, CPU pinning, and lock-free IPC preserve RTA schedulability under heavy multi-core and `stress-ng` contention?

---

## Key Results at a Glance

| RQ / Dimension | Headline Result | Deep Dive |
|---|---|---|
| **Baseline (C++20)** | Single-rate `50 Hz` total WCET **`0.135 ms`** (`0.68%` util on Linux; NMPC `< 0.11 ms`) | [System & Baseline](docs/system_and_baseline.md) |
| **RQ1 · Multi-Rate Split** | Moving UKF + `mj_inverse` to `500 Hz` cuts EE RMSE **`166.4 → 124.5 mm`** & peak torque **`427 → 315 Nm`** | [Multi-Rate Architecture](docs/multirate_architecture.md) |
| **RQ1 · Rate vs. Horizon** | Linux `clock_nanosleep` hits **`0 / 6,000` misses** (`0.339 ms` WCRT) at `1k / 100 Hz` (`N = 20`) with no spin-wait; collapsing `N · T2` to `5 ms` blows RMSE to **`1,775 mm`** | [Rate Scaling Results](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md) |
| **RQ2 · Deadline Cliff** | On Linux, `T2` holds **`0` misses** up to `18 ms` compute (`18.14 ms` WCRT); crossing `20 ms` halves NMPC to `25 Hz` (skip-next catch-up), spiking max ZOH age **`40 → 142 ms`** & RMSE **`132 → 164 mm`** | [Co-Design & Benchmarks](docs/codesign_benchmarks.md) |
| **RQ3 · `SCHED_FIFO` + `stress-ng`** | Pinned `SCHED_FIFO` + `mlockall` holds **`0 / 3,000` misses (`0.27 ms` WCRT, `35 µs` P99 jitter)** under `8 stress-ng` workers vs. **`374 / 3,000` (`12.5%`, `8.01 ms` WCRT)** unpinned `SCHED_OTHER` | [Co-Design & Benchmarks](docs/codesign_benchmarks.md) |
| **RQ2/3 · Fault Isolation** | `M(q)` torque-residual DFT keeps **`100%`** `6.0 Hz` Joint 2 fault isolation across all `30` Linux latency & `stress-ng` sweeps | [System & Baseline](docs/system_and_baseline.md) |

---

## Visual Overview

### 1. System Plant & Multi-Rate Cascaded Architecture
The physical plant is a 4-DoF compliant robotic arm simulated in MuJoCo at `5 kHz` (`dt = 0.2 ms`) with an unmodeled elastic gearbox flexure on Joint 2 (`50,000 Nm/rad`), noisy joint encoders, and a persistent `6.0 Hz` sinusoidal torque fault. The closed-loop system is decomposed into four distinct tasks: 8-state UKF estimation, SQP/OSQP NMPC planning, inverse dynamics (`mj_inverse`), and online spectral fault diagnostics (`M(q)` torque residuals + `6 Hz` DFT). 

We first run these tasks sequentially in a [deterministic single-rate `50 Hz` C++20 baseline (`main.cpp` / `arm_rt_sim`)](docs/system_and_baseline.md) to measure each task's execution time and WCET. Guided by those per-task timings—rather than throttling fast estimation and inverse dynamics to the `50 Hz` NMPC—we split execution into a [three-thread **Rate-Monotonic (RMS)** multi-rate architecture](docs/multirate_architecture.md) (`T1: 500 Hz` UKF + `mj_inverse`, `T2: 50 Hz` OSQP NMPC, `T3: 10 Hz` online `6 Hz` DFT) communicating strictly via a lock-free `SeqLockBuffer` (wait-free writer) and wait-free `SpscRingBuffer` to eliminate mutexes and priority inversion.

![System Plant & Multi-Rate Cascaded Control Architecture](01_Diagnostic_Boundaries/figure/system_block_diagram.png)

---

### 2. Multi-Rate Period Scaling & MPC Horizon Coupling (`T1` vs. `T2`)
Because the single-rate C++20 tasks finish in microseconds, a natural question is how fast `T1`, `T2`, and `T3` *should* run—and whether pushing rates to `1 kHz` or `10 kHz` improves closed-loop control. In our [multi-rate scaling & `--spin-wait` experiments](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md), we compare `500 / 50 / 10 Hz`, `1k / 100 / 20 Hz`, and `10k / 2k / 100 Hz` (see the full [control–timing coupling analysis](docs/multirate_architecture.md#2-controltiming-coupling-t1-inner-servo-vs-t2-nmpc-horizon)).

Shrinking `T2` to `0.5 ms` at fixed `N = 10` collapses the prediction horizon (`H = N · T2 = 5 ms`) and drives RMSE to `1,775 mm` despite sub-microsecond jitter. Against the arm's `0.2 Hz` sweep (`T_traj = 5.0 s`), `H = 5 ms` previews only `0.1%` of a motion cycle (vs. `4%` at `H = 200 ms`). More fundamentally, unrolling the NMPC double-integrator dynamics ($q_{k+1} = q_k + T_2 \dot{q}_k$, $\dot{q}_{k+1} = \dot{q}_k + T_2 u_k$) over $N$ steps shows that position authority scales quadratically with $H$:

$$q_N = q_0 + H\,\dot{q}_0 + \frac{N(N-1)}{2}\,T_2^2\,u \approx q_0 + H\,\dot{q}_0 + \frac{1}{2}\,H^2\,u$$

Shrinking $T_2$ by $40\times$ ($20 \to 0.5\text{ ms}$) at fixed $N = 10$ reduces horizon position authority by $40^2 = 1{,}600\times$. Under fixed quadratic cost weights ($w_{\text{track}}, w_{\text{term}}, w_u$), setting $\partial J_{\text{MPC}} / \partial u = 0$ yields an effective proportional tracking gain that collapses as $H^2$:

$$K_p(H) = \frac{w_{\text{eff}}\,\alpha\,H^2}{w_{\text{eff}}\,\alpha^2 H^4 + N w_u} \;\xrightarrow{H \to 0}\; \frac{w_{\text{eff}}\,\alpha}{N w_u}\,H^2 \propto (N T_2)^2$$

Because control effort $w_u u^2$ barely reduces position error inside a `5 ms` window, the optimizer backs off—explaining why peak torque *drops* (`305 → 271 Nm`) even as tracking RMSE blows up to `1,775 mm`. Preserving tracking authority therefore couples rate selection directly to QP size ($H = N \cdot T_2 = \text{const} \Rightarrow N \propto 1/T_2$): on Linux `SCHED_FIFO` + `clock_nanosleep(TIMER_ABSTIME)`, both `500 / 50 / 10 Hz` (`N = 10`, `0 / 3,000` misses, `0.021 ms` P99 jitter) and `1000 / 100 / 20 Hz` (`N = 20`, `0 / 6,000` misses, `0.061 ms` P99 jitter, `0.339 ms` WCRT) meet every deadline without busy-spinning, while `500 / 50 / 10 Hz` keeps worst-case CPU utilization at `6.87%` vs. `36.57%` (`U_LL(3) = 77.98%`).

![Multi-Rate Scaling & Hybrid Spin-Wait Timer Results](01_Diagnostic_Boundaries/figure/rate_scaling_results.png)

---

### 3. Linux Co-Design Trade-Offs (`SCHED_FIFO` + `mlockall`)
Validated on Ubuntu 24.04 (`Linux 6.8.0`, 4 dedicated AMD EPYC vCPUs, `mlockall=LOCKED`, `SCHED_FIFO prio=80/60/40`), our [control–computing co-design sweeps](docs/codesign_benchmarks.md) map algorithmic complexity, compute latency, OS contention, and physical tracking accuracy. Panels `(a)`–`(d)` vary the NMPC horizon (`N = 5..30`), synthetic NMPC compute delay (`0..30 ms`), and background LLC contention (`0..8` stress threads), exposing the **`N = 10..15` Pareto knee** (`125.8–126.3 mm` RMSE at `0.089–0.129 ms` mean NMPC solve), the sharp **`20 ms` deadline overrun cliff** (`0` misses up to `18 ms`, `100%` overrun at `22 ms`), and **`0.0%` `T1` misses** with flat cause–effect E2E P99 latency under `SCHED_FIFO` contention—**`2.03 ms`** (`1` `T1` tick) in `single`-core RMS (where priority ordering implicitly serializes `T1 → T2` at each shared release) vs. **`4.03 ms`** (`2` `T1` ticks) in parallel `multicore` release without phase offsets.

![Linux Control-Computing Co-Design Trade-Offs](01_Diagnostic_Boundaries/figure/linux_codesign_pareto.png)

---

### 4. Linux Real-Time Tail-Latency CCDF (`SCHED_FIFO` vs. `SCHED_OTHER` Under `stress-ng`)
Average execution time hides the rare worst-case stalls that trigger real-time deadline misses. The log-scale complementary CDF `P(Response Time >= x)` below plots the full response-time tails of `T1` (`2.0 ms` deadline, red dashed line) and `T2` (`20.0 ms` deadline) on Linux under `8` external `stress-ng` (`--cpu 8 --cache 8`) workers (see the [full Linux & `stress-ng` benchmark tables](docs/codesign_benchmarks.md#2-linux-scheduling--stress-ng-benchmark-table)). Both pinned `SCHED_FIFO` modes (`multicore` and `single`) drop vertically at **`0.27 ms` (`0 / 3,000` misses, `8×` safety margin)**, whereas unpinned default `SCHED_OTHER` crosses the `2.0 ms` deadline **`12.5%` of the time (`374 / 3,000` misses, `WCRT = 8.01 ms`)**. *(The `0.1%` unloaded `multicore` tail reflects KVM vCPU idle `HLT`/C-state wake-up latency that disappears once cores stay in `C0`—showing why bare-metal industrial deployments pin `/dev/cpu_dma_latency=0`.)*

![Linux Real-Time Tail-Latency CCDF under stress-ng](01_Diagnostic_Boundaries/figure/linux_rt_tail_latency_stressng_ccdf.png)

---

## Scope, Limitations & Future Work

- **Virtualized Generic Kernel vs. Bare-Metal `PREEMPT_RT`:** Linux benchmarks were collected on dedicated KVM vCPUs (`Linux 6.8.0` generic); bare-metal deployment with `PREEMPT_RT`, `isolcpus`/`nohz_full`, `/dev/cpu_dma_latency=0`, and hardware PMU (`perf`) LLC-miss counters is the natural next step to bound microsecond IRQ latency and eliminate unloaded idle C-state wake-up tails.
- **Measurement-Based WCET & Cause–Effect Phase Alignment:** The RTA profiler uses measured WCETs under single-core fixed-priority assumptions (omitting static WCET bounds, cache-related preemption delay, and shared memory-bus interference); adding explicit multicore release offsets (or Logical Execution Time / LET semantics) would eliminate the `2.0 ms` `T1 → T2` cause–effect phase gap observed under simultaneous multicore release.
- **Software-in-the-Loop vs. Hardware-in-the-Loop (HIL):** `T1` currently integrates MuJoCo in-thread (`mj_step`); on physical hardware, EtherCAT/CAN fieldbus transport and encoder ADC latency replace physics stepping in the `T1` critical path.
- **Static RMS vs. Anytime / Weakly-Hard Control:** Fixed-priority RMS protects `T1` during `T2` overruns, but extending `T2` to **anytime SQP/OSQP** (terminating early within a deadline budget) or **weakly-hard `(m, k)`-firm** overload policies would soften the `20 ms` skip-next overrun cliff.

---

## Documentation & Repository Map

| Section | Document | Contents |
|---|---|---|
| **1. Plant & Baseline** | [`docs/system_and_baseline.md`](docs/system_and_baseline.md) | MuJoCo compliant arm model, UKF/NMPC/fault-isolation goals, single-rate `50 Hz` C++20 WCET table |
| **2. Multi-Rate RMS & Rates** | [`docs/multirate_architecture.md`](docs/multirate_architecture.md) | 3-thread RMS design, lock-free IPC, RTA profiler, `T1`/`T2` horizon coupling & `500/50/10 Hz` rationale |
| **3. Rate Scaling Data** | [`01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md`](01_Diagnostic_Boundaries/cpp_port/rate_experiment_results.md) | `500/50` vs. `1k/100` (OS & `--spin-wait`) vs. `10k/2k` measured summary table |
| **4. Co-Design & Benchmarks** | [`docs/codesign_benchmarks.md`](docs/codesign_benchmarks.md) | Linux `SCHED_FIFO` + `stress-ng` sweeps, Horizon Pareto, `20 ms` deadline cliff, and tail-latency CCDFs |
| **5. Build & Run** | [`docs/build_and_run.md`](docs/build_and_run.md) | Prerequisites, turnkey `run_linux_benchmark.sh`, manual Linux `SCHED_FIFO` & Windows MSVC commands |
| **6. C++20 Impl. Notes** | [`01_Diagnostic_Boundaries/cpp_port/README.md`](01_Diagnostic_Boundaries/cpp_port/README.md) | Pre-allocated memory, persistent OSQP solver & warm-starts, lock-free IPC, and POSIX RT primitives |

```text
4DoF_arm_RTC/
├── README.md                          # Visual executive overview (this file)
├── docs/                              # Detailed architecture, co-design, benchmark & build docs
└── 01_Diagnostic_Boundaries/
    ├── python_rt_sim/                 # Original Python/CasADi/IPOPT prototype & 3DoFarm.xml
    ├── figure/                        # Architecture, rate-scaling, Pareto & CCDF figures
    └── cpp_port/                      # C++20 real-time control & RMS scheduling implementation (arm_rt_sim, arm_rt_sched, sweeps)
```

---

## Quick Start (Linux `SCHED_FIFO` + `mlockall`)

```bash
cd 01_Diagnostic_Boundaries/cpp_port
./run_linux_benchmark.sh   # Installs deps + MuJoCo SDK, builds Release, runs SCHED_FIFO + stress-ng sweeps
```

Or build and run manually on Linux:
```bash
cd 01_Diagnostic_Boundaries/cpp_port
cmake -S . -B build_linux -DCMAKE_BUILD_TYPE=Release -DMUJOCO_DIR="$HOME/mujoco"
cmake --build build_linux -j --target arm_rt_sim arm_rt_sched
sudo ./build_linux/arm_rt_sched --duration 10 --pin-mode multicore --csv-timing timing_linux.csv
```

→ Full Linux (`g++` / `SCHED_FIFO` / `stress-ng`) and Windows (MSVC) build & run instructions in [`docs/build_and_run.md`](docs/build_and_run.md).

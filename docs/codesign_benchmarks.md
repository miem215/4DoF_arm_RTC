# Control–Computing Co-Design & Tail-Latency Benchmarks

[← Back to Main README](../README.md) · [← Multi-Rate Architecture](multirate_architecture.md)

---

## 1. Linux (`SCHED_FIFO` + `mlockall`) Co-Design Sweeps & `stress-ng` CCDFs

Validated via `./run_linux_benchmark.sh` on Ubuntu 24.04 (`Linux 6.8.0-155-generic`, `4` dedicated AMD EPYC-Milan vCPUs on KVM, `mlockall(MCL_CURRENT|MCL_FUTURE)=LOCKED`, `SCHED_FIFO prio=80/60/40`, `6.0 s` per configuration, `stiffness = 50,000 Nm/rad`):

![Linux Control-Computing Co-Design Trade-Offs](../01_Diagnostic_Boundaries/figure/linux_codesign_pareto.png)

![Linux Real-Time Tail-Latency CCDF under stress-ng](../01_Diagnostic_Boundaries/figure/linux_rt_tail_latency_stressng_ccdf.png)

### Key Linux Real-Time Findings
1. **Horizon Pareto Frontier (`(a)`):** At `N = 5`, insufficient lookahead degrades EE tracking RMSE to `450.6 mm`. Increasing to `N = 10..15` reaches the **Pareto knee** (`125.8–126.3 mm` RMSE at `0.089–0.129 ms` mean NMPC solve time); pushing to `N = 20..30` adds ~50–120% more solve time (`0.146–0.197 ms`) for negligible tracking gain (`125.5–125.7 mm`).
2. **Real-Time Deadline Overrun Cliff (`(b)`):** With POSIX `clock_nanosleep` jitter under `0.06 ms`, `T2` (`N = 10`, `20 ms` deadline) holds **`0` misses** right up to `18 ms` injected compute delay (`WCRT = 18.14 ms`, `RMSE = 131.9 mm`). Crossing `20 ms` (`22 ms` delay) triggers a sharp **`100%` overrun cliff**: under the scheduler's skip-next harmonic catch-up policy, the effective NMPC rate halves from `50 Hz` to `25 Hz`, max ZOH command age jumps from `40.0 ms` to `142.1 ms`, and EE RMSE jumps to `164.2 mm`.
3. **`SCHED_FIFO` Isolation Under `stress-ng` (`(c)`, `(d)` & CCDF):**
   - Under `8` external `stress-ng` (`--cpu 8 --cache 8`) workers saturating all 4 vCPUs, **both `Multicore SCHED_FIFO` and `Single-Core SCHED_FIFO` achieve `0 / 3,000` misses (`0.0%`)** with `T1` release jitter P99 `<= 0.035 ms` and `WCRT = 0.27 ms` (**`8×` safety margin** below the `2.0 ms` deadline), while `T2` stays at `0.21–0.37 ms` (`0` misses).
   - Under identical `8 stress-ng` load, unpinned default Linux (`SCHED_OTHER`) suffers **`374 / 3,000` misses (`12.5%`)**, `2.84 ms` P99 jitter, and `8.01 ms` WCRT.
   - Fresh NMPC end-to-end (cause–effect) latency P99 stays completely flat across all contention levels under `SCHED_FIFO`: **`2.03 ms`** (`Single-Core`, one `T1` tick) vs. **`4.03 ms`** (`Multicore`, two `T1` ticks). That `2.0 ms` difference is a **producer–consumer release-phasing effect**, not cache latency: at the shared `t_epoch + 20k ms` release, single-core RMS priority ordering (`T1 > T2`) implicitly runs `T1` before `T2` so `T2` solves on a fresh snapshot, whereas parallel multicore release without a `T2` phase offset causes `T2` to read the prior tick's snapshot. Adding an explicit multicore release offset (or Logical Execution Time / LET alignment) closes this 1-tick gap.
4. **KVM / CPU Idle C-State Wake-Up Effect (Industrial Tuning Note):** Unloaded `multicore` had `3 / 3,000` (`0.1%`) isolated `2.2–2.6 ms` wake-up spikes while heavily loaded `multicore` (`4–8` stress / `stress-ng` workers) had **`0 / 3,000` misses (`0.27 ms` WCRT)**. When vCPUs idle between `2 ms` ticks, KVM `HLT` / deep CPU C-states add occasional wake-up latency; active background workers keep cores in `C0` so `SCHED_FIFO` preempts in `15–35 µs`. On bare-metal industrial Linux PCs, pinning C-states (`/dev/cpu_dma_latency=0` or `intel_idle.max_cstate=0`) eliminates idle wake-up tails as well.
5. **Deterministic `1 kHz` Without Busy-Spinning:** Using pure POSIX `clock_nanosleep(TIMER_ABSTIME)` (no `--spin-wait`), `1000 / 100 / 20 Hz` (`N = 20`, `200 ms` lookahead) achieves **`0 / 6,000` `T1` misses**, `0.061 ms` P99 jitter, **`0.339 ms` `T1` WCRT**, `0 / 600` `T2` misses (`1.994 ms` WCRT), `129.8 mm` EE RMSE, and `289.8 Nm` peak torque (`100%` online `6 Hz` fault isolation).

---

## 2. Linux Scheduling & `stress-ng` Benchmark Table

Representative runs on Ubuntu 24.04 (`Linux 6.8.0`, 4 dedicated AMD EPYC-Milan vCPUs, `500 / 50 / 10 Hz`, `N = 10`, `stiffness = 50,000 Nm/rad`):

| Mode & Load | T1 Jitter P99 | T1 WCET | T1 WCRT (`T = 2 ms`) | T1 Misses | T2 WCRT (`T = 20 ms`) | T2 Misses | Fresh E2E P99 | EE RMSE | Online 6 Hz Isol. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `single` (`SCHED_FIFO`), unloaded | 0.018 ms | 0.146 ms | 0.89 ms | **0 / 3000** | 0.27 ms | 0 | 2.33 ms | 125.2 mm | 100% |
| `single` + 4 shared-core LLC threads | 0.011 ms | 0.095 ms | **0.11 ms** | **0 / 3000** | 0.22 ms | 0 | 2.00 ms | 125.2 mm | 100% |
| `multicore` (`SCHED_FIFO`), unloaded\* | 0.066 ms | 0.106 ms | 2.63 ms\* | 3 / 3000\* | 0.19 ms | 0 | 4.00 ms | 124.5 mm | 100% |
| `multicore` + 8 LLC stress threads | 0.017 ms | 0.245 ms | **0.27 ms** | **0 / 3000** | 0.18 ms | 0 | 4.01 ms | 137.2 mm | 100% |
| `multicore` + 4 `stress-ng` (`--cpu --cache`) | 0.029 ms | 0.198 ms | **0.22 ms** | **0 / 3000** | 0.18 ms | 0 | 4.03 ms | 124.9 mm | 100% |
| `multicore` + 8 `stress-ng` (`--cpu --cache`) | 0.035 ms | 0.228 ms | **0.27 ms** | **0 / 3000** | 0.21 ms | 0 | 4.03 ms | 137.5 mm | 100% |
| `single` + 8 `stress-ng` (`--cpu --cache`) | 0.031 ms | 0.246 ms | **0.27 ms** | **0 / 3000** | 0.37 ms | 0 | **2.03 ms** | 125.2 mm | 100% |
| `unpinned` (`SCHED_OTHER`) + 8 LLC threads | 2.554 ms | 0.180 ms | 3.71 ms | 137 / 3000 | 2.68 ms | 0 | 6.50 ms | 141.4 mm | 100% |
| `unpinned` (`SCHED_OTHER`) + 4 `stress-ng` | 2.890 ms | 0.308 ms | 7.05 ms | 281 / 3000 | 3.12 ms | 0 | 6.84 ms | 125.8 mm | 100% |
| `unpinned` (`SCHED_OTHER`) + 8 `stress-ng` | 2.838 ms | 0.246 ms | 8.01 ms | **374 / 3000** | 5.95 ms | 0 | 6.90 ms | 140.0 mm | 100% |

*\*Unloaded KVM `HLT`/C-state wake-up tail (see Finding 4 above); standalone `500/50/10 Hz` unloaded run in `benchmark_data/linux/rate_check_linux.txt` recorded `0 / 3000` misses (`0.021 ms` P99 jitter, `0.861 ms` WCRT).*

---

## 3. Cross-Platform Development Host Baseline (Windows 11 / Win32)

For cross-platform portability verification, the same C++20 codebase (`SetThreadPriority` + `CreateWaitableTimerExW`) was also profiled on a 12-logical-core Windows 11 development laptop (`500 / 50 / 10 Hz`, `N = 10`, `6.0 s` per case):

| Mode & Load (Windows Dev Host) | T1 Jitter P99 | T1 WCRT (`T = 2 ms`) | T1 Misses | T2 WCRT (`T = 20 ms`) | T2 Misses | Fresh E2E P99 | EE RMSE | Online 6 Hz Isol. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `single` (1-core RMS), unloaded | 1.07 ms | 1.92 ms | **0 / 3000** | 1.63 ms | 0 | 2.99 ms | 124.4 mm | 100% |
| `single` + 4 shared-core stress threads | 0.57 ms | 1.36 ms | **0 / 3000** | 1.18 ms | 0 | 2.31 ms | 124.4 mm | 100% |
| `multicore`, unloaded | 0.93 ms | 2.59 ms | 5 / 3000 | 20.33 ms | 1 | 4.61 ms | 131.6 mm | 100% |
| `multicore` + 8 LLC stress threads | 4.01 ms | 14.06 ms | 94 / 3000 | 28.37 ms | 6 | 13.40 ms | 136.2 mm | 100% |
| `unpinned` (OS default) + 8 LLC stress threads | 1.38 ms | 4.90 ms | 348 / 3000 | 3.59 ms | 0 | 6.84 ms | 140.9 mm | 100% |

*Windows dev-host figures remain archived in [`01_Diagnostic_Boundaries/figure/codesign_pareto.png`](../01_Diagnostic_Boundaries/figure/codesign_pareto.png) and [`01_Diagnostic_Boundaries/figure/rt_tail_latency_ccdf.png`](../01_Diagnostic_Boundaries/figure/rt_tail_latency_ccdf.png), with raw CSVs in `01_Diagnostic_Boundaries/cpp_port/benchmark_data/`.*

---

**Next:** [Build & Run Guide →](build_and_run.md)

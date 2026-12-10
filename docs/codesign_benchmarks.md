# Control–Computing Co-Design & Tail-Latency Benchmarks

[← Back to Main README](../README.md) · [← Multi-Rate Architecture](multirate_architecture.md)

---

## 1. Co-Design Sweeps & Tail-Latency CCDFs

Generated sequentially via `python codesign_sweep.py` on a 12-logical-core Windows laptop (`6.0 s` per configuration, `stiffness = 50000 Nm/rad`; desktop Windows imposes an OS timer jitter floor relative to bare-metal Linux `PREEMPT_RT`):

![Control-Computing Co-Design Trade-Offs](../01_Diagnostic_Boundaries/figure/codesign_pareto.png)

![Real-Time Tail-Latency CCDF](../01_Diagnostic_Boundaries/figure/rt_tail_latency_ccdf.png)

### Key Co-Design Findings
1. **Horizon Pareto Frontier (`(a)`):** At `N = 5`, insufficient lookahead degrades EE tracking RMSE to `401.6 mm`. Increasing to `N = 15` reaches the **Pareto knee** (`126.3 mm` RMSE at `0.198 ms` mean NMPC compute); pushing to `N = 20..30` adds ~50% more solve time (`0.243–0.303 ms`) for negligible tracking gain (`124.6–125.7 mm`).
2. **Real-Time Deadline Overrun Cliff (`(b)`):** Under injected NMPC compute latency (`N = 10`, `T2 = 20 ms`), tracking remains flat (`124–129 mm`) up to `15 ms` compute time, begins degrading at `18 ms` (`137.4 mm`, `7` misses), and jumps sharply once compute crosses the `20 ms` deadline (`22 ms` → `100%` T2 deadline misses, effective NMPC rate halves from `50 Hz` to `25 Hz`, max ZOH command age jumps from `48 ms` to `142.5 ms`, and RMSE rises to `163.8 mm`, reaching `173.4 mm` at `30 ms`).
3. **Scheduling & Multi-Core Contention (`(c)`, `(d)` & CCDF):**
   - Under `8` system-wide cache-thrashing stress threads (`32 MB` LLC working set), **Multicore RMS** cuts T1 (`500 Hz`) deadline miss rate by **3.7×** (`3.1%` vs. `11.6%` under unpinned OS scheduling).
   - Under **shared-core stress (`single + 4 shared stress threads`)**, RMS priority isolation keeps T1 at **0 / 3000 misses** (`WCRT = 1.36 ms < 2.0 ms`) and T2 at **0 misses** (`WCRT = 1.18 ms < 20 ms`), while low-priority T3 sheds diagnostic frames gracefully via the wait-free SPSC ring without blocking control.
   - Co-locating `T1` and `T2` on a single P-core (`Single-Core RMS`) yields the lowest fresh NMPC E2E P99 latency (`2.3–6.5 ms`) across loads due to shared L1/L2 cache locality on `SeqLockBuffer` and avoidance of cross-core OS wake-up overhead.

---

## 2. Multi-Rate Scheduling Benchmark Table

Representative standalone runs (`500 / 50 / 10 Hz`, `N = 10`, `stiffness = 50000 Nm/rad`):

| Mode & Load | T1 (500 Hz) Jitter P99 | T1 WCRT (`T = 2 ms`) | T1 Misses | T2 (50 Hz) WCRT (`T = 20 ms`) | T2 Misses | Fresh NMPC E2E P99 | EE RMSE | Online 6 Hz Isol. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `single` (1-core RMS), unloaded | 1.07 ms | 1.92 ms | **0 / 3000** | 1.63 ms | 0 | 2.99 ms | 124.4 mm | 100% |
| `single` + 4 shared-core stress threads | 0.57 ms | 1.36 ms | **0 / 3000** | 1.18 ms | 0 | 2.31 ms | 124.4 mm | 100% |
| `multicore`, unloaded | 0.93 ms | 2.59 ms | 5 / 3000 | 20.33 ms | 1 | 4.61 ms | 131.6 mm | 100% |
| `multicore` + 8 LLC stress threads | 4.01 ms | 14.06 ms | 94 / 3000 | 28.37 ms | 6 | 13.40 ms | 136.2 mm | 100% |
| `unpinned` (OS default) + 8 LLC stress threads | 1.38 ms | 4.90 ms | **348 / 3000** | 3.59 ms | 0 | 6.84 ms | **140.9 mm** | 100% |

*Note: Moving UKF + `mj_inverse` from `50 Hz` (`arm_rt_sim`) to the `500 Hz` inner loop (`arm_rt_sched`) also improved steady-state EE tracking RMSE from `166.8 mm` to `~124–132 mm` and reduced peak torque from `433 Nm` to `~300–353 Nm`.*

---

**Next:** [Build & Run Guide →](build_and_run.md)

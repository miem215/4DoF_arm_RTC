# Multi-Rate Scaling & Hybrid Spin-Wait Results (`arm_rt_sched`)

Four sequential `6.0 s` multicore unloaded runs on the **Windows 11 development host** (`--pin-mode multicore`, Joint 2 stiffness `50,000 Nm/rad`) comparing the default `500 / 50 / 10 Hz` baseline against tighter `1 kHz / 100 Hz / 20 Hz` (OS waitable timer vs. `--spin-wait`) and the sub-millisecond `10 kHz / 2 kHz / 100 Hz` stress test. *(For the corresponding Linux `SCHED_FIFO` + `clock_nanosleep` `500 Hz` and `1 kHz` results—which achieve `0` misses without `--spin-wait`—see [`docs/codesign_benchmarks.md`](../../docs/codesign_benchmarks.md#1-linux-sched_fifo--mlockall-co-design-sweeps--stress-ng-ccdfs).)*

![Multi-Rate Scaling & Hybrid Spin-Wait Timer Results](../figure/rate_scaling_results.png)

## Measured Summary (`6.0 s` runs, steady-state `t >= 3.0 s`)

| Configuration | Timer | T1 Jitter P99 | T1 Resp P99 | T1 Misses (post-warmup) | Steady-State EE RMSE | Peak Torque |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `500 / 50 / 10 Hz` (`N = 10`, `200 ms` lookahead) | OS Waitable | `0.934 ms` | `1.270 ms` | `0 / 2,975` (`0.00%`) | `136.73 mm` | `305.38 Nm` |
| `1k / 100 / 20 Hz` (`N = 20`, `200 ms` lookahead) | OS Waitable | `1.166 ms` | `1.366 ms` | `407 / 5,975` (`6.81%`) | `127.54 mm` | `286.16 Nm` |
| `1k / 100 / 20 Hz` (`N = 20`, `200 ms` lookahead) | `--spin-wait` | **`< 0.001 ms`** | **`0.227 ms`** | **`1 / 5,975` (`0.02%`)** | `129.94 mm` | **`279.22 Nm`** |
| `10k / 2k / 100 Hz` (`N = 10`, `5 ms` lookahead) | `--spin-wait` | **`< 0.001 ms`** | **`0.074 ms`** | **`4 / 59,975` (`0.007%`)** | **`1,775.06 mm`** | `271.22 Nm` |

## Key Takeaways Visible in the Plots

1. **Panel (a) — Breaking the Windows `~1 ms` timer floor:** Under OS waitable timers, both `500 Hz` and `1 kHz` sit on the exact same `~1 ms` jitter curve, causing `1 kHz` to miss `6.81%` (`407 / 5,975`) of its `1.0 ms` deadlines. Enabling `--spin-wait` shifts the entire `1 kHz` CCDF nearly a full order of magnitude left (`Resp P99 = 0.227 ms`, `1` miss in `5,975` jobs), and lets `10 kHz` hit `0.074 ms` P99 response time.
2. **Panel (b) — Timing precision cannot rescue a collapsed MPC lookahead:** Even with sub-microsecond jitter and `0.074 ms` response time, shrinking `T2` to `0.5 ms` with `N = 10` collapses the NMPC horizon to `5 ms`, making the controller myopic and driving tracking error to `~1.8–2.5 m`.
3. **Panels (c) & (d) — `500 / 50 / 10 Hz` remains the practical Pareto-optimal default:** Doubling the inner and outer rates (`1k / 100 Hz`) while scaling `N = 10 → 20` yields only a modest unloaded tracking gain (`136.7 mm → 127.5–129.9 mm`, ~`0.3%` of the `2 m` sweep) and slightly lower peak torque (`305.4 → 279.2 Nm`), at the cost of `~3–4×` higher NMPC compute load, half the `T2` deadline budget (`10 ms`), and—on Windows—mandatory `--spin-wait` busy-spinning (cutting `T1` misses `407 → 1` by burning dedicated CPU cores). By contrast, **`500 / 50 / 10 Hz` (`N = 10`, `200 ms` lookahead)** clears the Windows `~1 ms` timer floor naturally with **`0 / 2,975` (`0.00%`) misses on standard OS timers**, keeps worst-case Linux utilization at `6.87%` vs. `36.57%` (`1k / 100 Hz`), preserves strong schedulability headroom, and reaches `124.4 mm` RMSE (`0 / 3,000` misses) under single-core RMS priority-serialized release phasing (`1`-tick E2E latency).

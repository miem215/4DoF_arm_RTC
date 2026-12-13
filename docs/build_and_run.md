# Build & Run Guide

[← Back to Main README](../README.md) · [← Co-Design & Benchmarks](codesign_benchmarks.md)

---

## Prerequisites
- CMake `>= 3.25`, C++20 compiler (MSVC 2022 on Windows, `g++`/`clang++` on Linux)
- [MuJoCo C SDK](https://github.com/google-deepmind/mujoco/releases) (`MUJOCO_DIR` pointing to the SDK root containing `include/` and `lib/`)
- Eigen 3.4.0 and OSQP v1.0.0 are fetched automatically via CMake `FetchContent`.

---

## Linux (`g++` / POSIX `SCHED_FIFO` + `mlockall` + `stress-ng`) — Primary Benchmark

### Turnkey Cloud / Industrial Linux Run (Recommended)
Designed for Ubuntu 24.04 `x86_64` / `aarch64` (e.g., Hetzner Cloud dedicated-vCPU **`CCX23`** 4-core or **`CCX33`** 8-core, or a bare-metal industrial Linux PC):

```bash
git clone https://github.com/miem215/4DoF_arm_rtc.git
cd 4DoF_arm_rtc/01_Diagnostic_Boundaries/cpp_port
chmod +x run_linux_benchmark.sh
./run_linux_benchmark.sh
```

`run_linux_benchmark.sh` automatically installs `g++`, `cmake`, `stress-ng`, and Python plotting dependencies, downloads the MuJoCo C SDK, builds Release targets into `build_linux/` (with `BUILD_RPATH` embedded so `sudo` resolves `libmujoco.so`), runs the full `SCHED_FIFO` + `mlockall` co-design and `stress-ng` sweeps into `benchmark_data/linux/`, checks `500 Hz` vs. `1 kHz` POSIX `clock_nanosleep` precision, and runs `compare_os_timing.py` if Windows baseline CSVs are present.

*(Override defaults with env vars, e.g. `DURATION=6.0 MUJOCO_VERSION=3.3.0 WITH_STRESS_NG=1 ./run_linux_benchmark.sh`.)*

### Manual Linux Build & Run
```bash
cd 01_Diagnostic_Boundaries/cpp_port
cmake -S . -B build_linux -DCMAKE_BUILD_TYPE=Release -DMUJOCO_DIR="$HOME/mujoco"
cmake --build build_linux -j --target arm_rt_sim arm_rt_sched

# Run with SCHED_FIFO real-time priorities & mlockall (requires sudo or CAP_SYS_NICE + CAP_IPC_LOCK)
sudo ./build_linux/arm_rt_sched --duration 10 --pin-mode multicore --csv-timing timing_linux.csv
sudo python3 codesign_sweep.py --exe ./build_linux/arm_rt_sched --duration 6.0 \
    --data-dir ./benchmark_data/linux --fig-dir ../figure --fig-prefix linux_ --with-stress-ng
```

---

## Windows (MSVC) — Development Host Baseline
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

# 3. Custom task periods & hybrid spin-wait timer
.\build\Release\arm_rt_sched.exe --duration 6 --t1-ms 1.0 --t2-ms 10.0 --t3-ms 50.0 --horizon 20 --spin-wait

# 4. Full control-computing co-design sweep & Pareto / CCDF plots
python codesign_sweep.py --duration 6.0
```

---

## Cross-OS Comparison (Windows vs. Linux)
Copy `benchmark_data/linux/` back to your workstation (if run on a remote Linux host) and generate the side-by-side Release Jitter & Tail-Latency CCDF figure plus Markdown summary table:

```powershell
# From repo root (after scp -r root@<SERVER_IP>:.../benchmark_data/linux 01_Diagnostic_Boundaries/cpp_port/benchmark_data/)
python 01_Diagnostic_Boundaries/cpp_port/compare_os_timing.py
```

Outputs:
- `01_Diagnostic_Boundaries/figure/rt_tail_latency_win_vs_linux.png` (2×2 Release Jitter & Response-Time CCDF overlay)
- `01_Diagnostic_Boundaries/cpp_port/linux_vs_windows_results.md` (separates CPU-bound `WCET` from OS-bound `Jitter P99`, `WCRT − WCET`, and `Deadline Misses`)

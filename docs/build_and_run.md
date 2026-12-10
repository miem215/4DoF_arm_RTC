# Build & Run Guide

[← Back to Main README](../README.md) · [← Co-Design & Benchmarks](codesign_benchmarks.md)

---

## Prerequisites
- CMake `>= 3.25`, C++20 compiler (MSVC 2022 on Windows, `g++`/`clang++` on Linux)
- [MuJoCo C SDK](https://github.com/google-deepmind/mujoco/releases) (`MUJOCO_DIR` pointing to the SDK root containing `include/` and `lib/`)
- Eigen 3.4.0 and OSQP v1.0.0 are fetched automatically via CMake `FetchContent`.

---

## Windows (MSVC)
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

## Linux (`g++` / POSIX `SCHED_FIFO`)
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
- **Linux `SCHED_FIFO` + `stress-ng` Benchmark:** Run `codesign_sweep.py` on Linux (WSL2 / Ubuntu Live USB) to compare POSIX `SCHED_FIFO` + `mlockall` tail-latency CCDFs against the Windows baseline.

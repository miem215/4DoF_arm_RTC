"""Automated control-computing co-design sweep and publication-grade plotting for arm_rt_sched.

Runs three sequential real-time experiments (zero overlap for clean timing):
  1. NMPC Horizon Sweep (N = 5, 8, 10, 15, 20, 30) -> Compute WCET vs. EE Tracking RMSE Pareto
  2. Compute Latency / Deadline Overrun Sweep (0..30 ms) -> Timing-to-Control degradation cliff
  3. Scheduling & Multi-Core Contention (multicore / single / unpinned x 0, 4, 8 stress threads)
     + per-job timing traces for log-scale Tail-Latency CCDF plots

Generates two figures in ../figure/ (or --fig-dir):
  - codesign_pareto.png
  - rt_tail_latency_ccdf.png
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_XML = SCRIPT_DIR.parent / "python_rt_sim" / "3DoFarm.xml"
DEFAULT_DATA_DIR = SCRIPT_DIR / "build" / "codesign_data"
DEFAULT_FIG_DIR = SCRIPT_DIR.parent / "figure"


def find_executable(explicit: str) -> Path:
    if explicit:
        p = Path(explicit)
        if not p.exists():
            raise FileNotFoundError(f"Executable not found: {p}")
        return p

    candidates = [
        SCRIPT_DIR / "build_linux" / "arm_rt_sched",
        SCRIPT_DIR / "build" / "Release" / "arm_rt_sched.exe",
        SCRIPT_DIR / "build" / "arm_rt_sched.exe",
        SCRIPT_DIR / "build" / "arm_rt_sched",
        SCRIPT_DIR / "build" / "Release" / "arm_rt_sched",
    ]
    for c in candidates:
        if c.exists():
            return c
    raise FileNotFoundError(
        "Could not locate arm_rt_sched binary. Build it first or pass --exe <path>."
    )


def collect_platform_info(duration: float, with_stress_ng: bool, rt_sample_stdout: str = "") -> dict:
    sys_name = platform.system()
    cpu_model = platform.processor() or "unknown"
    virt = "unknown"
    sched_rt_runtime_us = None
    is_root = False

    if sys_name == "Linux":
        is_root = hasattr(os, "geteuid") and os.geteuid() == 0
        cpuinfo = Path("/proc/cpuinfo")
        if cpuinfo.exists():
            for line in cpuinfo.read_text(encoding="utf-8", errors="ignore").splitlines():
                if line.lower().startswith("model name") and ":" in line:
                    cpu_model = line.split(":", 1)[1].strip()
                    break
        rt_rt = Path("/proc/sys/kernel/sched_rt_runtime_us")
        if rt_rt.exists():
            sched_rt_runtime_us = rt_rt.read_text(encoding="utf-8", errors="ignore").strip()
        if shutil.which("systemd-detect-virt"):
            v = subprocess.run(["systemd-detect-virt"], capture_output=True, text=True, check=False)
            virt = v.stdout.strip() or "none"

    rt_lines = [
        ln.strip()
        for ln in rt_sample_stdout.splitlines()
        if any(k in ln for k in ("Platform", "OS / Kernel", "Process RT", "T1:", "T2:", "T3:"))
    ]

    return {
        "system": sys_name,
        "release": platform.release(),
        "machine": platform.machine(),
        "logical_cores": os.cpu_count() or 0,
        "cpu_model": cpu_model,
        "virtualization": virt,
        "sched_rt_runtime_us": sched_rt_runtime_us,
        "is_root": is_root,
        "duration_s": duration,
        "with_stress_ng": with_stress_ng,
        "rt_config_sample": rt_lines[:10],
    }


def format_os_label(info: dict | None) -> str:
    if info:
        sys_name = info.get("system", platform.system())
        cores = info.get("logical_cores") or os.cpu_count() or "?"
        if sys_name == "Linux":
            rel = str(info.get("release", "")).split("-")[0]
            return f"Linux {rel} ({cores} logical cores)"
        return f"{sys_name} ({cores} logical cores)"
    return f"{platform.system()} ({os.cpu_count() or '?'} logical cores)"


def run_case(
    exe: Path,
    xml: Path,
    summary_csv: Path,
    duration: float,
    pin_mode: str = "multicore",
    horizon: int = 10,
    max_iter: int = 400,
    stress_threads: int = 0,
    stress_shared: bool = False,
    inject_delay_ms: float = 0.0,
    csv_timing: Path | None = None,
    stress_ng_workers: int = 0,
) -> str:
    cmd = [
        str(exe),
        "--xml", str(xml),
        "--duration", f"{duration:.2f}",
        "--pin-mode", pin_mode,
        "--horizon", str(horizon),
        "--max-iter", str(max_iter),
        "--stress-threads", str(stress_threads),
        "--inject-delay-ms", f"{inject_delay_ms:.2f}",
        "--summary-csv", str(summary_csv),
    ]
    if stress_shared:
        cmd.append("--stress-shared")
    if csv_timing is not None:
        cmd.extend(["--csv-timing", str(csv_timing)])

    stress_desc = (
        f"stress-ng={stress_ng_workers}"
        if stress_ng_workers > 0
        else f"stress={stress_threads}{' (shared)' if stress_shared else ''}"
    )
    label = (
        f"mode={pin_mode:9s} N={horizon:2d} delay={inject_delay_ms:4.1f}ms {stress_desc}"
    )
    print(f"[RUN] {label} ...", flush=True)

    sng_proc = None
    try:
        if stress_ng_workers > 0:
            sng_bin = shutil.which("stress-ng")
            if not sng_bin:
                raise RuntimeError("--with-stress-ng requested, but 'stress-ng' was not found in PATH.")
            timeout_s = int(max(10, round(duration + 6.0)))
            sng_cmd = [
                sng_bin,
                "--cpu", str(stress_ng_workers),
                "--cache", str(stress_ng_workers),
                "--quiet",
                "--timeout", f"{timeout_s}s",
            ]
            sng_proc = subprocess.Popen(sng_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            time.sleep(0.35)  # Allow stress-ng workers to warm up caches before RT release

        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    finally:
        if sng_proc is not None:
            sng_proc.terminate()
            try:
                sng_proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                sng_proc.kill()
                sng_proc.wait()

    if res.returncode != 0:
        print(res.stdout)
        print(res.stderr, file=sys.stderr)
        raise RuntimeError(f"arm_rt_sched exited with code {res.returncode} for: {label}")

    # Patch stress_threads column to reflect external stress-ng worker count in stress_ng_sweep.csv
    if stress_ng_workers > 0 and summary_csv.exists():
        lines = summary_csv.read_text(encoding="utf-8").splitlines()
        if len(lines) >= 2:
            cols = lines[-1].split(",")
            if len(cols) >= 4:
                cols[3] = str(stress_ng_workers)
                lines[-1] = ",".join(cols)
                summary_csv.write_text("\n".join(lines) + "\n", encoding="utf-8")

    return res.stdout


def read_summary_csv(path: Path) -> list[dict[str, float | str]]:
    rows: list[dict[str, float | str]] = []
    with path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for raw in reader:
            row: dict[str, float | str] = {}
            for k, v in raw.items():
                if k == "pin_mode":
                    row[k] = v.strip()
                else:
                    row[k] = float(v)
            rows.append(row)
    return rows


def read_timing_csv(path: Path) -> dict[str, np.ndarray]:
    by_task: dict[str, list[float]] = {"T1_Servo": [], "T2_NMPC": [], "T3_Diag": []}
    with path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t = row["task"]
            if t in by_task:
                by_task[t].append(float(row["response_ms"]))
    # Skip initial warmup jobs (25 for T1, 5 for T2, 2 for T3)
    skips = {"T1_Servo": 25, "T2_NMPC": 5, "T3_Diag": 2}
    return {
        k: np.array(v[skips[k]:], dtype=float) if len(v) > skips[k] else np.array(v, dtype=float)
        for k, v in by_task.items()
    }


def compute_ccdf(samples: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if samples.size == 0:
        return np.array([]), np.array([])
    xs = np.sort(samples)
    n = xs.size
    # P(X >= x_i) from 1 down to 1/n
    ys = np.arange(n, 0, -1, dtype=float) / float(n)
    return xs, ys


def plot_codesign_pareto(
    horizon_rows: list[dict[str, float | str]],
    delay_rows: list[dict[str, float | str]],
    cont_rows: list[dict[str, float | str]],
    out_path: Path,
    os_label: str,
) -> None:
    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.3,
    })

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.5))
    fig.suptitle(
        f"4-DoF Arm Control-Computing Co-Design Trade-Offs ({os_label})",
        fontsize=13.5,
        fontweight="bold",
        y=0.98,
    )

    # --- Panel A: Horizon Sweep Pareto (Mean NMPC Compute Time vs EE Tracking RMSE) ---
    ax = axes[0, 0]
    ns = [int(r["horizon"]) for r in horizon_rows]
    exec_mean = np.array([float(r["t2_exec_mean_ms"]) for r in horizon_rows])
    rmse = np.array([float(r["ee_rmse_mm"]) for r in horizon_rows])

    ax.plot(exec_mean, rmse, "-o", color="#1f77b4", linewidth=2.2, markersize=7.5, label="Pareto Sweep (Mean NMPC Exec)")
    offsets = {5: (8, -4), 8: (-28, 10), 10: (8, 8), 15: (8, 8), 20: (-10, -16), 30: (-26, 10)}
    for n, xm, y in zip(ns, exec_mean, rmse):
        dx, dy = offsets.get(n, (6, 6))
        ax.annotate(
            f"N={n}",
            xy=(xm, y),
            xytext=(dx, dy),
            textcoords="offset points",
            fontsize=8.8,
            fontweight="bold",
            color="#1f77b4",
        )
    # Highlight Pareto knee (N=15)
    if 15 in ns:
        k = ns.index(15)
        ax.scatter([exec_mean[k]], [rmse[k]], s=140, facecolors="none", edgecolors="#2ca02c", linewidths=2.2, zorder=5, label="Pareto Knee (N = 15)")
    ax.set_title("(a) Algorithmic Complexity Sweep: Horizon N")
    ax.set_xlabel("Mean T2 NMPC Execution Time (ms)")
    ax.set_ylabel("Steady-State EE Tracking RMSE (mm)")
    ax.set_xlim(min(exec_mean) * 0.82, max(exec_mean) * 1.12)
    ax.set_ylim(100, max(rmse) * 1.07)
    ax.legend(loc="upper right", fontsize=8.5)

    # --- Panel B: Compute Delay / Deadline Overrun -> Tracking Degradation Cliff ---
    ax = axes[0, 1]
    delays = np.array([float(r["inject_delay_ms"]) for r in delay_rows])
    e2e_p99 = np.array([float(r["e2e_p99_ms"]) for r in delay_rows])
    cmd_age_max = np.array([float(r["cmd_age_max_ms"]) for r in delay_rows])
    rmse_d = np.array([float(r["ee_rmse_mm"]) for r in delay_rows])
    t2_misses_d = np.array([int(r["t2_misses"]) for r in delay_rows])

    color_rmse = "#d62728"
    color_age = "#1f77b4"
    l1 = ax.plot(delays, rmse_d, "-o", color=color_rmse, linewidth=2.2, markersize=6.5, label="EE Tracking RMSE (mm)")
    ax.axvline(20.0, color="black", linestyle=":", linewidth=1.6, label="NMPC Deadline (T2 = 20 ms)")
    ax.set_title("(b) Compute Latency & Deadline Overrun Impact (N = 10)")
    ax.set_xlabel("Injected NMPC Compute Delay (ms)")
    ax.set_ylabel("EE Tracking RMSE (mm)", color=color_rmse)
    ax.tick_params(axis="y", labelcolor=color_rmse)

    ax2 = ax.twinx()
    ax2.grid(False)
    l2 = ax2.plot(delays, cmd_age_max, "--^", color=color_age, linewidth=1.7, markersize=6, label="Max ZOH Command Age (ms)")
    l3 = ax2.plot(delays, e2e_p99, ":d", color="#2ca02c", linewidth=1.6, markersize=5.5, label="Fresh NMPC E2E P99 (ms)")
    ax2.set_ylabel("Control Latency / Command Age (ms)", color=color_age)
    ax2.tick_params(axis="y", labelcolor=color_age)

    # Annotate sustained deadline overrun cliff (miss rate >= 50%)
    t2_jobs_d = np.array([max(1, int(r["t2_jobs"])) for r in delay_rows])
    overrun_idx = np.where(t2_misses_d >= 0.5 * t2_jobs_d)[0]
    if overrun_idx.size > 0:
        idx0 = overrun_idx[0]
        ax.annotate(
            f"100% deadline overrun\n(50 Hz -> 25 Hz)",
            xy=(delays[idx0], rmse_d[idx0]),
            xytext=(-125, -24),
            textcoords="offset points",
            fontsize=8.2,
            fontweight="bold",
            bbox={"boxstyle": "round,pad=0.25", "fc": "white", "ec": "#888888", "alpha": 0.9},
            arrowprops={"arrowstyle": "->", "color": "black", "lw": 1.1},
        )

    lines = l1 + l2 + l3 + [ax.lines[-1]]
    labels = [ln.get_label() for ln in lines]
    ax.legend(lines, labels, loc="upper left", fontsize=8)

    # --- Panel C: Multi-Core Contention — T1 (500 Hz) Deadline Miss Rate ---
    ax = axes[1, 0]
    modes = ["multicore", "single", "unpinned"]
    mode_labels = {
        "multicore": "Multicore RMS (Pinned)",
        "single": "Single-Core RMS (Pinned)",
        "unpinned": "Unpinned (OS Default)",
    }
    mode_colors = {"multicore": "#2ca02c", "single": "#1f77b4", "unpinned": "#d62728"}
    stress_levels = sorted({int(r["stress_threads"]) for r in cont_rows if int(r["stress_shared"]) == 0})
    x = np.arange(len(stress_levels))
    width = 0.25

    for idx, m in enumerate(modes):
        miss_pcts = []
        for s in stress_levels:
            match = [
                r for r in cont_rows
                if r["pin_mode"] == m and int(r["stress_threads"]) == s and int(r["stress_shared"]) == 0
            ]
            if match:
                jobs = max(1.0, float(match[0]["t1_jobs"]))
                miss_pcts.append(100.0 * float(match[0]["t1_misses"]) / jobs)
            else:
                miss_pcts.append(0.0)
        bars = ax.bar(x + (idx - 1) * width, miss_pcts, width=width, label=mode_labels[m], color=mode_colors[m], alpha=0.88)
        for b, val in zip(bars, miss_pcts):
            ax.text(
                b.get_x() + b.get_width() / 2.0,
                val + 0.6,
                f"{val:.1f}%",
                ha="center",
                va="bottom",
                fontsize=8,
            )

    ax.set_title("(c) T1 (500 Hz) Deadline Miss Rate Under LLC Contention")
    ax.set_xticks(x)
    ax.set_xticklabels([f"{s} stress threads" if s > 0 else "Unloaded (0)" for s in stress_levels])
    ax.set_ylabel("T1 Deadline Miss Rate (%)")
    ax.set_ylim(0, max(5.0, ax.get_ylim()[1] * 1.18))
    ax.legend(loc="upper left", fontsize=8.5)

    # --- Panel D: Multi-Core Contention — Fresh NMPC E2E Latency P99 ---
    ax = axes[1, 1]
    for idx, m in enumerate(modes):
        e2e_vals = []
        for s in stress_levels:
            match = [
                r for r in cont_rows
                if r["pin_mode"] == m and int(r["stress_threads"]) == s and int(r["stress_shared"]) == 0
            ]
            e2e_vals.append(float(match[0]["e2e_p99_ms"]) if match else 0.0)
        bars = ax.bar(x + (idx - 1) * width, e2e_vals, width=width, label=mode_labels[m], color=mode_colors[m], alpha=0.88)
        for b, val in zip(bars, e2e_vals):
            ax.text(
                b.get_x() + b.get_width() / 2.0,
                val + 0.3,
                f"{val:.1f}",
                ha="center",
                va="bottom",
                fontsize=8,
            )

    ax.axhline(20.0, color="black", linestyle=":", linewidth=1.4, label="NMPC Period (20 ms)")
    ax.set_title("(d) Fresh NMPC End-to-End Latency (P99) Under Contention")
    ax.set_xticks(x)
    ax.set_xticklabels([f"{s} stress threads" if s > 0 else "Unloaded (0)" for s in stress_levels])
    ax.set_ylabel("Sensor-to-Actuator E2E Latency P99 (ms)")
    ax.set_ylim(0, max(22.0, ax.get_ylim()[1] * 1.18))
    ax.legend(loc="upper left", fontsize=8.5)

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Saved co-design Pareto figure to: {out_path}")


def plot_tail_latency_ccdf(
    timing_files: list[tuple[str, str, Path]],
    out_path: Path,
    os_label: str,
) -> None:
    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.3,
    })

    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.2))
    fig.suptitle(
        f"Real-Time Tail-Latency CCDF: P(Response Time >= x) ({os_label})",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )

    styles = ["-", "--", "-.", ":"]
    for idx, (label, color, fpath) in enumerate(timing_files):
        if not fpath.exists():
            continue
        data = read_timing_csv(fpath)
        ls = styles[idx % len(styles)]

        for ax, task_key in [(axes[0], "T1_Servo"), (axes[1], "T2_NMPC")]:
            xs, ys = compute_ccdf(data[task_key])
            if xs.size > 0:
                ax.semilogy(xs, ys, linestyle=ls, color=color, linewidth=2.0, label=label)

    # T1 (500 Hz, Deadline = 2.0 ms)
    axes[0].axvline(2.0, color="#d62728", linestyle="--", linewidth=1.6, label="Deadline T1 = 2.0 ms")
    axes[0].set_title("(a) T1: Fast Inner Servo + UKF + ID (500 Hz)")
    axes[0].set_xlabel("Job Response Time (ms)")
    axes[0].set_ylabel("CCDF  P(Response Time >= x)")
    axes[0].set_ylim(2e-4, 1.2)
    axes[0].legend(loc="upper right", fontsize=8.5)

    # T2 (50 Hz, Deadline = 20.0 ms)
    axes[1].axvline(20.0, color="#d62728", linestyle="--", linewidth=1.6, label="Deadline T2 = 20.0 ms")
    axes[1].set_title("(b) T2: Outer NMPC / OSQP Optimizer (50 Hz)")
    axes[1].set_xlabel("Job Response Time (ms)")
    axes[1].set_ylabel("CCDF  P(Response Time >= x)")
    axes[1].set_ylim(1e-3, 1.2)
    axes[1].legend(loc="upper right", fontsize=8.5)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Saved tail-latency CCDF figure to: {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Run control-computing co-design sweep and generate plots")
    parser.add_argument("--exe", default="", help="Path to arm_rt_sched binary")
    parser.add_argument("--xml", default=str(DEFAULT_XML), help="Path to 3DoFarm.xml")
    parser.add_argument("--duration", type=float, default=6.0, help="Duration per run in seconds (default: 6.0)")
    parser.add_argument("--data-dir", default=str(DEFAULT_DATA_DIR), help="Directory for sweep CSV outputs")
    parser.add_argument("--fig-dir", default=str(DEFAULT_FIG_DIR), help="Directory for PNG figures")
    parser.add_argument("--fig-prefix", default="", help="Optional prefix for output PNG filenames (e.g. 'linux_')")
    parser.add_argument("--with-stress-ng", action="store_true", help="Also run Experiment 4 with external Linux stress-ng CPU+cache load")
    parser.add_argument("--plot-only", action="store_true", help="Skip execution and re-plot from existing CSVs")
    args = parser.parse_args()

    data_dir = Path(args.data_dir)
    fig_dir = Path(args.fig_dir)
    data_dir.mkdir(parents=True, exist_ok=True)
    fig_dir.mkdir(parents=True, exist_ok=True)

    horizon_csv = data_dir / "horizon_sweep.csv"
    delay_csv = data_dir / "delay_sweep.csv"
    cont_csv = data_dir / "contention_sweep.csv"
    stressng_csv = data_dir / "stress_ng_sweep.csv"
    meta_json = data_dir / "platform_info.json"

    trace_mc_0 = data_dir / "timing_multicore_s0.csv"
    trace_sc_4 = data_dir / "timing_single_s4_shared.csv"
    trace_mc_8 = data_dir / "timing_multicore_s8.csv"
    trace_un_8 = data_dir / "timing_unpinned_s8.csv"

    trace_sng_mc_8 = data_dir / "timing_stressng_multicore_s8.csv"
    trace_sng_sc_8 = data_dir / "timing_stressng_single_s8.csv"
    trace_sng_un_8 = data_dir / "timing_stressng_unpinned_s8.csv"

    platform_info: dict | None = None
    if not args.plot_only:
        exe = find_executable(args.exe)
        xml = Path(args.xml)
        for p in (horizon_csv, delay_csv, cont_csv):
            if p.exists():
                p.unlink()
        if args.with_stress_ng and stressng_csv.exists():
            stressng_csv.unlink()

        sample_stdout = ""
        print("=== Experiment 1: NMPC Horizon Sweep (Algorithmic Complexity Pareto) ===")
        for h in [5, 8, 10, 15, 20, 30]:
            out = run_case(exe, xml, horizon_csv, args.duration, pin_mode="multicore", horizon=h)
            if not sample_stdout:
                sample_stdout = out

        print("\n=== Experiment 2: Compute Latency & Deadline Overrun Sweep (N = 10) ===")
        for d in [0.0, 2.0, 5.0, 10.0, 15.0, 18.0, 22.0, 30.0]:
            run_case(exe, xml, delay_csv, args.duration, pin_mode="multicore", horizon=10, inject_delay_ms=d)

        print("\n=== Experiment 3: Scheduling & Multi-Core Contention Comparison ===")
        for mode in ["multicore", "single", "unpinned"]:
            for stress in [0, 4, 8]:
                trace = None
                if mode == "multicore" and stress == 0:
                    trace = trace_mc_0
                elif mode == "multicore" and stress == 8:
                    trace = trace_mc_8
                elif mode == "unpinned" and stress == 8:
                    trace = trace_un_8
                run_case(
                    exe, xml, cont_csv, args.duration,
                    pin_mode=mode, horizon=10, stress_threads=stress, csv_timing=trace
                )

        # Extra shared-core priority-isolation trace for CCDF
        run_case(
            exe, xml, cont_csv, args.duration,
            pin_mode="single", horizon=10, stress_threads=4, stress_shared=True, csv_timing=trace_sc_4
        )

        if args.with_stress_ng:
            print("\n=== Experiment 4: External Linux stress-ng CPU + Cache Contention ===")
            for mode in ["multicore", "single", "unpinned"]:
                for workers in [4, 8]:
                    trace = None
                    if workers == 8:
                        trace = {
                            "multicore": trace_sng_mc_8,
                            "single": trace_sng_sc_8,
                            "unpinned": trace_sng_un_8,
                        }[mode]
                    run_case(
                        exe, xml, stressng_csv, args.duration,
                        pin_mode=mode, horizon=10, stress_threads=0,
                        csv_timing=trace, stress_ng_workers=workers
                    )

        platform_info = collect_platform_info(args.duration, args.with_stress_ng, sample_stdout)
        meta_json.write_text(json.dumps(platform_info, indent=2), encoding="utf-8")
        print(f"\nSaved platform metadata to: {meta_json}")
    elif meta_json.exists():
        platform_info = json.loads(meta_json.read_text(encoding="utf-8"))

    os_label = format_os_label(platform_info)
    horizon_rows = read_summary_csv(horizon_csv)
    delay_rows = read_summary_csv(delay_csv)
    cont_rows = read_summary_csv(cont_csv)

    prefix = args.fig_prefix
    plot_codesign_pareto(horizon_rows, delay_rows, cont_rows, fig_dir / f"{prefix}codesign_pareto.png", os_label)
    plot_tail_latency_ccdf(
        [
            ("Multicore RMS (Unloaded)", "#2ca02c", trace_mc_0),
            ("Single-Core RMS (4 shared stress)", "#1f77b4", trace_sc_4),
            ("Multicore RMS (8 LLC stress)", "#ff7f0e", trace_mc_8),
            ("Unpinned OS Default (8 LLC stress)", "#d62728", trace_un_8),
        ],
        fig_dir / f"{prefix}rt_tail_latency_ccdf.png",
        os_label,
    )

    if trace_sng_mc_8.exists() or trace_sng_un_8.exists():
        plot_tail_latency_ccdf(
            [
                ("Multicore SCHED_FIFO (Unloaded)", "#2ca02c", trace_mc_0),
                ("Single-Core SCHED_FIFO (8 stress-ng)", "#1f77b4", trace_sng_sc_8),
                ("Multicore SCHED_FIFO (8 stress-ng)", "#ff7f0e", trace_sng_mc_8),
                ("Unpinned SCHED_OTHER (8 stress-ng)", "#d62728", trace_sng_un_8),
            ],
            fig_dir / f"{prefix}rt_tail_latency_stressng_ccdf.png",
            f"{os_label} — stress-ng",
        )


if __name__ == "__main__":
    main()

"""Cross-OS real-time timing comparison: Windows (Win32) vs. Linux (POSIX SCHED_FIFO + mlockall).

Reads sweep summaries and per-job timing traces from two platform directories
(default: benchmark_data/windows and benchmark_data/linux) and generates:
  1. A 2x2 log-scale Tail-Latency CCDF figure separating OS release jitter
     (CPU-independent scheduler/timer determinism) from total response time:
       - (a) T1 (500 Hz) Release Jitter CCDF
       - (b) T1 (500 Hz) Total Response Time CCDF (Deadline = 2.0 ms)
       - (c) T2 (50 Hz)  Release Jitter CCDF
       - (d) T2 (50 Hz)  Total Response Time CCDF (Deadline = 20.0 ms)
  2. A Markdown report comparing Windows vs. Linux across scheduling & contention
     modes (separating WCET, Release Jitter, Scheduling Overhead WCRT-WCET,
     Deadline Misses, E2E Latency, and Tracking RMSE), plus Linux stress-ng results.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_WIN_DIR = SCRIPT_DIR / "benchmark_data" / "windows"
DEFAULT_LINUX_DIR = SCRIPT_DIR / "benchmark_data" / "linux"
DEFAULT_OUT_FIG = SCRIPT_DIR.parent / "figure" / "rt_tail_latency_win_vs_linux.png"
DEFAULT_OUT_MD = SCRIPT_DIR / "linux_vs_windows_results.md"


def load_meta(data_dir: Path, fallback_label: str) -> dict:
    meta_path = data_dir / "platform_info.json"
    if meta_path.exists():
        return json.loads(meta_path.read_text(encoding="utf-8"))
    return {"system": fallback_label, "logical_cores": "?", "cpu_model": "unknown"}


def load_summary(csv_path: Path) -> list[dict[str, float | str]]:
    if not csv_path.exists():
        return []
    rows: list[dict[str, float | str]] = []
    with csv_path.open("r", newline="", encoding="utf-8") as f:
        for raw in csv.DictReader(f):
            row: dict[str, float | str] = {}
            for k, v in raw.items():
                row[k] = v.strip() if k == "pin_mode" else float(v)
            rows.append(row)
    return rows


def find_row(
    rows: list[dict[str, float | str]],
    pin_mode: str,
    stress_threads: int,
    stress_shared: int = 0,
) -> dict[str, float | str] | None:
    for r in rows:
        if (
            r.get("pin_mode") == pin_mode
            and int(r.get("stress_threads", -1)) == stress_threads
            and int(r.get("stress_shared", -1)) == stress_shared
        ):
            return r
    return None


def read_timing_metrics(csv_path: Path) -> dict[str, dict[str, np.ndarray]]:
    by_task: dict[str, dict[str, list[float]]] = {
        "T1_Servo": {"jitter_ms": [], "exec_ms": [], "response_ms": []},
        "T2_NMPC": {"jitter_ms": [], "exec_ms": [], "response_ms": []},
    }
    if not csv_path.exists():
        return {
            t: {m: np.array([], dtype=float) for m in ("jitter_ms", "exec_ms", "response_ms")}
            for t in by_task
        }

    with csv_path.open("r", newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t = row["task"]
            if t in by_task:
                by_task[t]["jitter_ms"].append(max(0.0, float(row["jitter_ms"])))
                by_task[t]["exec_ms"].append(max(0.0, float(row["exec_ms"])))
                by_task[t]["response_ms"].append(max(0.0, float(row["response_ms"])))

    skips = {"T1_Servo": 25, "T2_NMPC": 5}
    out: dict[str, dict[str, np.ndarray]] = {}
    for t, metrics in by_task.items():
        s = skips[t]
        out[t] = {
            m: np.array(vals[s:] if len(vals) > s else vals, dtype=float)
            for m, vals in metrics.items()
        }
    return out


def compute_ccdf(samples: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if samples.size == 0:
        return np.array([]), np.array([])
    xs = np.sort(samples)
    n = xs.size
    ys = np.arange(n, 0, -1, dtype=float) / float(n)
    return xs, ys


def plot_win_vs_linux_ccdf(win_dir: Path, linux_dir: Path, out_path: Path) -> None:
    plt.rcParams.update({
        "font.size": 9.8,
        "axes.titlesize": 10.8,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.3,
    })

    # Overlay matched scenarios: dashed = Windows (Win32), solid = Linux (SCHED_FIFO / SCHED_OTHER)
    series_spec = [
        ("Win: Multicore (Unloaded)",      "#2ca02c", "--", 1.7, win_dir / "timing_multicore_s0.csv"),
        ("Linux: Multicore FIFO (Unloaded)", "#2ca02c", "-",  2.2, linux_dir / "timing_multicore_s0.csv"),
        ("Win: Multicore (8 LLC stress)",  "#ff7f0e", "--", 1.7, win_dir / "timing_multicore_s8.csv"),
        ("Linux: Multicore FIFO (8 stress)", "#ff7f0e", "-",  2.2, linux_dir / "timing_multicore_s8.csv"),
        ("Win: Unpinned (8 LLC stress)",   "#d62728", "--", 1.7, win_dir / "timing_unpinned_s8.csv"),
        ("Linux: Unpinned (8 stress)",     "#d62728", "-",  2.2, linux_dir / "timing_unpinned_s8.csv"),
        ("Linux: Multicore FIFO (8 stress-ng)", "#1f77b4", "-.", 2.0, linux_dir / "timing_stressng_multicore_s8.csv"),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(14.0, 9.2))
    fig.suptitle(
        "Windows (Win32) vs. Linux (POSIX SCHED_FIFO + mlockall): Release Jitter & Tail-Latency CCDFs",
        fontsize=13.0,
        fontweight="bold",
        y=0.98,
    )

    loaded = [(lbl, col, ls, lw, read_timing_metrics(p)) for lbl, col, ls, lw, p in series_spec if p.exists()]

    panels = [
        (axes[0, 0], "T1_Servo", "jitter_ms",   "(a) T1 (500 Hz) Release Jitter — OS Timer Determinism", "Release Jitter (ms)", None, 2e-4),
        (axes[0, 1], "T1_Servo", "response_ms", "(b) T1 (500 Hz) Total Response Time", "Job Response Time (ms)", 2.0, 2e-4),
        (axes[1, 0], "T2_NMPC",  "jitter_ms",   "(c) T2 (50 Hz) Release Jitter — OS Timer Determinism", "Release Jitter (ms)", None, 1e-3),
        (axes[1, 1], "T2_NMPC",  "response_ms", "(d) T2 (50 Hz) Total Response Time", "Job Response Time (ms)", 20.0, 1e-3),
    ]

    for ax, task_key, metric_key, title, xlabel, deadline, ymin in panels:
        for lbl, col, ls, lw, data in loaded:
            xs, ys = compute_ccdf(data[task_key][metric_key])
            if xs.size > 0:
                ax.semilogy(xs, ys, linestyle=ls, color=col, linewidth=lw, label=lbl)
        if deadline is not None:
            ax.axvline(deadline, color="#111111", linestyle=":", linewidth=1.7, label=f"Deadline = {deadline:.1f} ms")
        ax.set_title(title)
        ax.set_xlabel(xlabel)
        ax.set_ylabel("CCDF  P(X >= x)")
        ax.set_ylim(ymin, 1.2)
        ax.legend(loc="upper right", fontsize=8.0)

    fig.tight_layout(rect=[0, 0, 1, 0.95])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    plt.close(fig)
    print(f"Saved Windows vs. Linux CCDF figure to: {out_path}")


def fmt_pair(w: dict | None, l: dict | None, key: str, fmt: str = ".2f") -> str:
    ws = format(float(w[key]), fmt) if w and key in w else "—"
    ls = format(float(l[key]), fmt) if l and key in l else "—"
    return f"{ws} / {ls}"


def fmt_misses(w: dict | None, l: dict | None, miss_key: str, jobs_key: str) -> str:
    ws = f"{int(w[miss_key])}/{int(w[jobs_key])}" if w else "—"
    ls = f"{int(l[miss_key])}/{int(l[jobs_key])}" if l else "—"
    return f"{ws} vs. {ls}"


def fmt_overhead(w: dict | None, l: dict | None) -> str:
    ws = f"{max(0.0, float(w['t1_wcrt_ms']) - float(w['t1_wcet_ms'])):.2f}" if w else "—"
    ls = f"{max(0.0, float(l['t1_wcrt_ms']) - float(l['t1_wcet_ms'])):.2f}" if l else "—"
    return f"{ws} / {ls}"


def build_markdown_report(win_dir: Path, linux_dir: Path) -> str:
    win_meta = load_meta(win_dir, "Windows")
    lin_meta = load_meta(linux_dir, "Linux")

    win_cont = load_summary(win_dir / "contention_sweep.csv")
    lin_cont = load_summary(linux_dir / "contention_sweep.csv")
    lin_sng = load_summary(linux_dir / "stress_ng_sweep.csv")

    scenarios = [
        ("`single` (unloaded)",          "single",    0, 0),
        ("`single` + 4 shared stress",   "single",    4, 1),
        ("`multicore` (unloaded)",       "multicore", 0, 0),
        ("`multicore` + 4 LLC stress",   "multicore", 4, 0),
        ("`multicore` + 8 LLC stress",   "multicore", 8, 0),
        ("`unpinned` + 8 LLC stress",    "unpinned",  8, 0),
    ]

    lines: list[str] = [
        "# Windows (Win32) vs. Linux (POSIX `SCHED_FIFO` + `mlockall`) Timing Comparison",
        "",
        "## Platform Metadata",
        f"- **Windows Baseline:** `{win_meta.get('system', 'Windows')}` | "
        f"Cores: `{win_meta.get('logical_cores', '?')}` | CPU: `{win_meta.get('cpu_model', 'unknown')}`",
        f"- **Linux Target:** `{lin_meta.get('system', 'Linux')} {lin_meta.get('release', '')}` | "
        f"Cores: `{lin_meta.get('logical_cores', '?')}` | CPU: `{lin_meta.get('cpu_model', 'unknown')}` | "
        f"Virt: `{lin_meta.get('virtualization', 'unknown')}` | "
        f"`sched_rt_runtime_us`: `{lin_meta.get('sched_rt_runtime_us', 'N/A')}`",
        "",
        "> **Note on cross-hardware comparison:** `WCET` reflects raw single-core CPU speed, whereas "
        "**Release Jitter (`P99`)**, **Scheduling Overhead (`WCRT − WCET`)**, and **Deadline Misses** "
        "isolate OS timer precision and real-time scheduler determinism.",
        "",
        "## 1. Matched Contention Scenarios (`Windows / Linux`, `500 / 50 / 10 Hz`, `N = 10`)",
        "",
        "| Mode & Load | T1 Jitter P99 (ms) | T1 WCET (ms) | T1 Sched Ovhd (ms) | T1 WCRT (ms) | T1 Misses (Win vs. Lin) | T2 WCRT (ms) | Fresh E2E P99 (ms) | EE RMSE (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]

    for label, mode, stress, shared in scenarios:
        w = find_row(win_cont, mode, stress, shared)
        l = find_row(lin_cont, mode, stress, shared)
        lines.append(
            f"| {label} "
            f"| {fmt_pair(w, l, 't1_jit_p99_ms', '.3f')} "
            f"| {fmt_pair(w, l, 't1_wcet_ms', '.3f')} "
            f"| {fmt_overhead(w, l)} "
            f"| {fmt_pair(w, l, 't1_wcrt_ms', '.2f')} "
            f"| {fmt_misses(w, l, 't1_misses', 't1_jobs')} "
            f"| {fmt_pair(w, l, 't2_wcrt_ms', '.2f')} "
            f"| {fmt_pair(w, l, 'e2e_p99_ms', '.2f')} "
            f"| {fmt_pair(w, l, 'ee_rmse_mm', '.1f')} |"
        )

    if lin_sng:
        lines.extend([
            "",
            "## 2. Linux External `stress-ng` Contention (`--cpu K --cache K`)",
            "",
            "| Mode & `stress-ng` Load | T1 Jitter P99 (ms) | T1 WCET (ms) | T1 WCRT (ms) | T1 Misses | T2 WCRT (ms) | T2 Misses | Fresh E2E P99 (ms) | EE RMSE (mm) |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
        ])
        for r in lin_sng:
            lines.append(
                f"| `{r['pin_mode']}` + {int(r['stress_threads'])} `stress-ng` "
                f"| {float(r['t1_jit_p99_ms']):.3f} "
                f"| {float(r['t1_wcet_ms']):.3f} "
                f"| {float(r['t1_wcrt_ms']):.2f} "
                f"| {int(r['t1_misses'])} / {int(r['t1_jobs'])} "
                f"| {float(r['t2_wcrt_ms']):.2f} "
                f"| {int(r['t2_misses'])} "
                f"| {float(r['e2e_p99_ms']):.2f} "
                f"| {float(r['ee_rmse_mm']):.1f} |"
            )

    if lin_meta.get("rt_config_sample"):
        lines.extend([
            "",
            "## 3. Linux RT Verification Output (`arm_rt_sched`)",
            "```text",
            *lin_meta["rt_config_sample"],
            "```",
        ])

    lines.append("")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare Windows vs. Linux RT timing sweeps")
    parser.add_argument("--win-dir", default=str(DEFAULT_WIN_DIR), help="Windows CSV benchmark directory")
    parser.add_argument("--linux-dir", default=str(DEFAULT_LINUX_DIR), help="Linux CSV benchmark directory")
    parser.add_argument("--out-fig", default=str(DEFAULT_OUT_FIG), help="Output CCDF PNG path")
    parser.add_argument("--out-md", default=str(DEFAULT_OUT_MD), help="Output Markdown report path")
    args = parser.parse_args()

    win_dir = Path(args.win_dir)
    linux_dir = Path(args.linux_dir)
    out_fig = Path(args.out_fig)
    out_md = Path(args.out_md)

    if not win_dir.exists() and not linux_dir.exists():
        raise FileNotFoundError(
            f"Neither Windows dir ({win_dir}) nor Linux dir ({linux_dir}) exists."
        )

    plot_win_vs_linux_ccdf(win_dir, linux_dir, out_fig)
    md = build_markdown_report(win_dir, linux_dir)
    out_md.write_text(md, encoding="utf-8")
    print(f"Saved Markdown report to: {out_md}\n")
    print(md)


if __name__ == "__main__":
    main()

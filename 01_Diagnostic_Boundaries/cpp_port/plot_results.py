"""Plot NMPC tracking, UKF estimation, actuator torque, and fault diagnostics from sim_log.csv."""

import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt


def load_csv(path: Path) -> dict[str, np.ndarray]:
    data = np.genfromtxt(path, delimiter=",", names=True)
    return {name: data[name] for name in data.dtype.names}


def main():
    parser = argparse.ArgumentParser(description="Plot C++ NMPC control performance from sim_log.csv")
    parser.add_argument("csv", nargs="?", default="sim_log.csv", help="Path to exported CSV (default: sim_log.csv)")
    parser.add_argument("--out", default="", help="Optional output PNG path")
    parser.add_argument("--no-show", action="store_true", help="Save plot without opening interactive window")
    args = parser.parse_args()

    csv_path = Path(args.csv)
    if not csv_path.exists():
        # Check common build output locations
        for candidate in [Path("build/Release/sim_log.csv"), Path("build/Debug/sim_log.csv")]:
            if candidate.exists():
                csv_path = candidate
                break
    if not csv_path.exists():
        raise FileNotFoundError(f"Could not find CSV file: {csv_path}")

    d = load_csv(csv_path)
    t = d["time"]

    fig, axes = plt.subplots(4, 2, figsize=(15, 13), sharex=True)
    fig.suptitle(f"4-DoF Arm C++ NMPC Control Performance ({csv_path.name})", fontsize=14, fontweight="bold")

    # 1. Cartesian EE Tracking (X, Y, Z)
    ax = axes[0, 0]
    for axis, color in [("x", "#1f77b4"), ("y", "#2ca02c"), ("z", "#d62728")]:
        ax.plot(t, d[f"ee_ref_{axis}"], "--", color=color, alpha=0.75, linewidth=1.4, label=f"ref {axis}")
        ax.plot(t, d[f"ee_act_{axis}"], "-",  color=color, linewidth=1.6, label=f"act {axis}")
    ax.set_title("End-Effector Cartesian Tracking (Ref vs Actual)")
    ax.set_ylabel("Position (m)")
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=3, fontsize=8, loc="upper right")

    # 2. Euclidean EE Tracking Error (mm)
    ax = axes[0, 1]
    err_mm = d["ee_err_norm"] * 1000.0
    ax.plot(t, err_mm, color="#d62728", linewidth=1.5)
    ax.axvline(3.0, color="black", linestyle=":", alpha=0.6, label="Warmup end (3 s)")
    ss = t >= 3.0
    if np.any(ss):
        rmse = np.sqrt(np.mean(err_mm[ss] ** 2))
        ax.axhline(rmse, color="#1f77b4", linestyle="--", alpha=0.8, label=f"Steady-state RMSE = {rmse:.1f} mm")
    ax.set_title("End-Effector Tracking Error Norm")
    ax.set_ylabel("Error (mm)")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

    # 3. Joint Positions (True vs UKF Estimated)
    ax = axes[1, 0]
    joint_colors = ["#1f77b4", "#ff7f0e", "#2ca02c", "#9467bd"]
    for j, c in enumerate(joint_colors):
        ax.plot(t, d[f"q_true_{j}"], "-",  color=c, linewidth=1.5, label=f"q{j+1} true")
        ax.plot(t, d[f"q_est_{j}"],  "--", color=c, alpha=0.7, linewidth=1.1, label=f"q{j+1} UKF")
    ax.set_title("Joint Positions (True vs UKF Estimated)")
    ax.set_ylabel("Angle (rad)")
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=4, fontsize=7.5)

    # 4. UKF Position Estimation Error (mrad)
    ax = axes[1, 1]
    for j, c in enumerate(joint_colors):
        ukf_err_mrad = (d[f"q_est_{j}"] - d[f"q_true_{j}"]) * 1000.0
        ax.plot(t, ukf_err_mrad, color=c, linewidth=1.1, alpha=0.85, label=f"J{j+1}")
    ax.set_title("UKF Position Estimation Error (q_est - q_true)")
    ax.set_ylabel("Error (mrad)")
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=4, fontsize=8)

    # 5. NMPC Acceleration Commands
    ax = axes[2, 0]
    for j, c in enumerate(joint_colors):
        ax.plot(t, d[f"acc_cmd_{j}"], color=c, linewidth=1.2, label=f"u{j+1}")
    ax.set_title("NMPC Optimal Acceleration Commands (u)")
    ax.set_ylabel("Accel (rad/s²)")
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=4, fontsize=8)

    # 6. Applied Actuator Torques
    ax = axes[2, 1]
    for j, c in enumerate(joint_colors):
        ax.plot(t, d[f"torque_cmd_{j}"], color=c, linewidth=1.2, label=f"tau{j+1}")
    ax.set_title("Applied Motor Torques (Inverse Dynamics + Fault)")
    ax.set_ylabel("Torque (Nm)")
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=4, fontsize=8)

    # 7. Joint 2 Gearbox Flex Deflection
    ax = axes[3, 0]
    ax.plot(t, d["q_flex"] * 1000.0, color="#8c564b", linewidth=1.3)
    ax.set_title("Joint 2 Passive Flex Deflection (joint2_flex)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Deflection (mrad)")
    ax.grid(True, alpha=0.3)

    # 8. Torque Residuals (Fault Isolation Signal)
    ax = axes[3, 1]
    for j, c in enumerate(joint_colors):
        ax.plot(t, d[f"torque_res_{j}"], color=c, linewidth=1.0, alpha=0.85, label=f"J{j+1}")
    ax.set_title("Torque Residuals (M_arm * acc_res)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Torque Residual (Nm)")
    ax.set_ylim(-5.0, 5.0)
    ax.grid(True, alpha=0.3)
    ax.legend(ncol=4, fontsize=8)

    plt.tight_layout()
    out_path = Path(args.out) if args.out else csv_path.with_suffix(".png")
    plt.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"Saved control performance plot to: {out_path.resolve()}")

    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()

#!/usr/bin/env bash
# Turnkey Linux POSIX SCHED_FIFO + mlockall + stress-ng benchmark runner for 4DoF_arm_RTC.
# Designed for Ubuntu 24.04 x86_64/aarch64 (e.g., Hetzner Cloud CCX23 / CCX33 dedicated vCPU).
#
# Usage:
#   chmod +x run_linux_benchmark.sh
#   ./run_linux_benchmark.sh
#
# Optional environment overrides:
#   MUJOCO_VERSION=3.3.0  MUJOCO_DIR=$HOME/mujoco  DURATION=6.0  WITH_STRESS_NG=1  SKIP_APT=0

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

MUJOCO_VERSION="${MUJOCO_VERSION:-3.3.0}"
MUJOCO_DIR="${MUJOCO_DIR:-$HOME/mujoco}"
DURATION="${DURATION:-6.0}"
WITH_STRESS_NG="${WITH_STRESS_NG:-1}"
SKIP_APT="${SKIP_APT:-0}"

BUILD_DIR="${SCRIPT_DIR}/build_linux"
DATA_DIR="${SCRIPT_DIR}/benchmark_data/linux"
FIG_DIR="${SCRIPT_DIR}/../figure"

if [[ "$(id -u)" -eq 0 ]]; then
    SUDO=""
else
    SUDO="sudo"
fi

echo "=================================================================="
echo " 4DoF_arm_RTC — Linux SCHED_FIFO + mlockall Benchmark Runner"
echo "=================================================================="
echo "  Repo Dir        : ${SCRIPT_DIR}"
echo "  MuJoCo Dir      : ${MUJOCO_DIR} (v${MUJOCO_VERSION})"
echo "  Run Duration    : ${DURATION} s per configuration"
echo "  External Load   : stress-ng=${WITH_STRESS_NG}"
echo "=================================================================="

# 1. Install build & benchmark dependencies (Ubuntu / Debian)
if [[ "${SKIP_APT}" != "1" ]] && command -v apt-get >/dev/null 2>&1; then
    echo ""
    echo "[1/6] Installing Linux build, stress-ng, and Python plotting packages..."
    $SUDO apt-get update -qq
    DEBIAN_FRONTEND=noninteractive $SUDO apt-get install -y -qq \
        build-essential cmake git curl tar stress-ng \
        python3 python3-numpy python3-matplotlib
else
    echo ""
    echo "[1/6] Skipping apt-get (SKIP_APT=${SKIP_APT} or non-Debian host)."
fi

# 2. Download & extract MuJoCo C SDK if needed
echo ""
echo "[2/6] Checking MuJoCo C SDK at ${MUJOCO_DIR}..."
if [[ ! -f "${MUJOCO_DIR}/lib/libmujoco.so" ]] || [[ ! -f "${MUJOCO_DIR}/include/mujoco/mujoco.h" ]]; then
    ARCH="$(uname -m)"
    case "${ARCH}" in
        x86_64)        MJ_ARCH="x86_64" ;;
        aarch64|arm64) MJ_ARCH="aarch64" ;;
        *)
            echo "Error: Unsupported Linux architecture '${ARCH}'." >&2
            exit 1
            ;;
    esac
    TARBALL="mujoco-${MUJOCO_VERSION}-linux-${MJ_ARCH}.tar.gz"
    URL="https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/${TARBALL}"
    TMP_TAR="/tmp/${TARBALL}"

    echo "  Downloading ${URL}..."
    curl -fL --retry 3 -o "${TMP_TAR}" "${URL}"
    mkdir -p "${MUJOCO_DIR}"
    tar -xzf "${TMP_TAR}" --strip-components=1 -C "${MUJOCO_DIR}"
    rm -f "${TMP_TAR}"

    if [[ ! -f "${MUJOCO_DIR}/lib/libmujoco.so" ]]; then
        echo "Error: libmujoco.so not found in ${MUJOCO_DIR}/lib after extraction." >&2
        exit 1
    fi
    echo "  MuJoCo ${MUJOCO_VERSION} installed to ${MUJOCO_DIR}."
else
    echo "  Found existing MuJoCo SDK in ${MUJOCO_DIR}."
fi

# 3. Configure & build Release binaries (with RPATH embedded for sudo)
echo ""
echo "[3/6] Building Release targets in ${BUILD_DIR}..."
cmake -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DMUJOCO_DIR="${MUJOCO_DIR}"
cmake --build "${BUILD_DIR}" -j"$(nproc)" --target test_kinematics arm_rt_sim arm_rt_sched

# 4. Collect host/kernel metadata & run sanity checks
echo ""
echo "[4/6] Capturing system metadata and running sanity checks..."
mkdir -p "${DATA_DIR}" "${FIG_DIR}"

{
    echo "=== Timestamp (UTC) ==="
    date -u +"%Y-%m-%dT%H:%M:%SZ"
    echo ""
    echo "=== uname -a ==="
    uname -a
    echo ""
    echo "=== Virtualization ==="
    if command -v systemd-detect-virt >/dev/null 2>&1; then
        systemd-detect-virt || true
    else
        echo "systemd-detect-virt not available"
    fi
    echo ""
    echo "=== /proc/sys/kernel/sched_rt_runtime_us ==="
    cat /proc/sys/kernel/sched_rt_runtime_us 2>/dev/null || echo "N/A"
    echo ""
    echo "=== lscpu ==="
    lscpu || true
    echo ""
    echo "=== stress-ng --version ==="
    stress-ng --version 2>/dev/null || echo "not installed"
} > "${DATA_DIR}/system_info.txt"

"${BUILD_DIR}/test_kinematics" > "${DATA_DIR}/test_kinematics.txt"
echo "  test_kinematics: PASS"

"${BUILD_DIR}/arm_rt_sim" > "${DATA_DIR}/single_rate_baseline.txt"
echo "  arm_rt_sim (single-rate 50 Hz): PASS (saved to benchmark_data/linux/single_rate_baseline.txt)"

# 5. Run POSIX SCHED_FIFO + mlockall co-design & contention sweep (+ optional stress-ng)
echo ""
echo "[5/6] Running Linux SCHED_FIFO co-design sweep (duration=${DURATION}s per case)..."
SWEEP_ARGS=(
    --exe "${BUILD_DIR}/arm_rt_sched"
    --duration "${DURATION}"
    --data-dir "${DATA_DIR}"
    --fig-dir "${FIG_DIR}"
    --fig-prefix "linux_"
)
if [[ "${WITH_STRESS_NG}" == "1" ]] && command -v stress-ng >/dev/null 2>&1; then
    SWEEP_ARGS+=(--with-stress-ng)
fi

$SUDO python3 "${SCRIPT_DIR}/codesign_sweep.py" "${SWEEP_ARGS[@]}"

# 6. Bonus: Linux clock_nanosleep high-rate check (500/50/10 Hz vs 1k/100/20 Hz WITHOUT spin-wait)
echo ""
echo "[6/6] Running Linux clock_nanosleep rate-scaling check (500 Hz vs 1 kHz, no spin-wait)..."
{
    echo "=== Linux clock_nanosleep: 500 / 50 / 10 Hz (N=10, multicore, no spin-wait) ==="
    $SUDO "${BUILD_DIR}/arm_rt_sched" --duration "${DURATION}" --pin-mode multicore \
        --t1-ms 2.0 --t2-ms 20.0 --t3-ms 100.0 --horizon 10
    echo ""
    echo "=== Linux clock_nanosleep: 1000 / 100 / 20 Hz (N=20, multicore, no spin-wait) ==="
    $SUDO "${BUILD_DIR}/arm_rt_sched" --duration "${DURATION}" --pin-mode multicore \
        --t1-ms 1.0 --t2-ms 10.0 --t3-ms 50.0 --horizon 20
} > "${DATA_DIR}/rate_check_linux.txt"
echo "  Saved rate check to ${DATA_DIR}/rate_check_linux.txt"

# Fix ownership if invoked via sudo from a non-root user
if [[ -n "${SUDO_USER:-}" ]]; then
    chown -R "${SUDO_USER}:${SUDO_USER}" "${DATA_DIR}" "${FIG_DIR}"
fi

# Generate cross-OS comparison if Windows baseline CSVs exist in repo
if [[ -f "${SCRIPT_DIR}/benchmark_data/windows/contention_sweep.csv" ]]; then
    echo ""
    echo "Windows baseline detected — generating Windows vs. Linux comparison..."
    python3 "${SCRIPT_DIR}/compare_os_timing.py" \
        --win-dir "${SCRIPT_DIR}/benchmark_data/windows" \
        --linux-dir "${DATA_DIR}" \
        --out-fig "${FIG_DIR}/rt_tail_latency_win_vs_linux.png" \
        --out-md "${SCRIPT_DIR}/linux_vs_windows_results.md"
fi

echo ""
echo "=================================================================="
echo " Linux benchmark complete!"
echo "   CSV & metadata : ${DATA_DIR}"
echo "   Figures        : ${FIG_DIR}/linux_*.png"
echo ""
echo " To copy results back to your Windows machine, run on Windows:"
echo "   scp -r root@<SERVER_IP>:${DATA_DIR} 01_Diagnostic_Boundaries/cpp_port/benchmark_data/"
echo " Then generate the Windows vs. Linux comparison locally:"
echo "   python 01_Diagnostic_Boundaries/cpp_port/compare_os_timing.py"
echo "=================================================================="

#include "diagnostics.hpp"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <iterator>

namespace {
constexpr double PI = 3.14159265358979323846;
} // namespace

FaultDiagnostics::FaultDiagnostics(int nv, std::array<int, 4> actuated_indices)
    : actuated_indices_(actuated_indices),
      M_dense_(nv, nv) {}

void FaultDiagnostics::extractInertiaAndAccResidual(
    const mjModel* model,
    const mjData* data,
    const Eigen::Vector4d& acc_cmd,
    Eigen::Vector4d& acc_res_out,
    Eigen::Matrix4d& M_arm_out
) {
    for (int j = 0; j < 4; ++j) {
        acc_res_out(j) = data->qacc[actuated_indices_[j]] - acc_cmd(j);
    }

    mj_fullM(model, M_dense_.data(), data->qM);
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            M_arm_out(r, c) = M_dense_(actuated_indices_[r], actuated_indices_[c]);
        }
    }
}

ResidualSample FaultDiagnostics::computeOnlineResiduals(
    const mjModel* model,
    const mjData* data,
    const Eigen::Vector4d& acc_cmd
) {
    ResidualSample out;
    extractInertiaAndAccResidual(model, data, acc_cmd, out.acc_residual, out.M_arm);
    out.M_inv_diag_cross = computeShoulderElbowInverseInertia(out.M_arm);
    out.torque_residual  = projectToTorqueResidual(out.M_arm, out.acc_residual);
    return out;
}

Eigen::Vector4d FaultDiagnostics::projectToTorqueResidual(
    const Eigen::Matrix4d& M_arm,
    const Eigen::Vector4d& acc_res
) {
    return M_arm * acc_res;
}

Eigen::Vector2d FaultDiagnostics::computeShoulderElbowInverseInertia(
    const Eigen::Matrix4d& M_arm
) {
    const Eigen::Matrix4d M_inv = M_arm.ldlt().solve(Eigen::Matrix4d::Identity());
    return Eigen::Vector2d(M_inv(1, 1), M_inv(2, 1));
}

double FaultDiagnostics::computeToneAmplitude(
    const std::vector<Eigen::Vector4d>& signal,
    std::size_t start_idx,
    std::size_t count,
    int channel,
    double sample_rate,
    double target_freq_hz
) {
    if (count < 4 || start_idx + count > signal.size()) {
        return 0.0;
    }

    double mean_val = 0.0;
    for (std::size_t n = 0; n < count; ++n) {
        mean_val += signal[start_idx + n](channel);
    }
    mean_val /= static_cast<double>(count);

    double re = 0.0;
    double im = 0.0;
    double win_sum = 0.0;
    const double omega   = 2.0 * PI * target_freq_hz / sample_rate;
    const double inv_nm1 = 1.0 / static_cast<double>(count - 1);

    for (std::size_t n = 0; n < count; ++n) {
        const double w = 0.5 * (1.0 - std::cos(2.0 * PI * static_cast<double>(n) * inv_nm1));
        const double x = (signal[start_idx + n](channel) - mean_val) * w;
        const double angle = omega * static_cast<double>(n);
        re += x * std::cos(angle);
        im -= x * std::sin(angle);
        win_sum += w;
    }

    // Coherent gain correction for single-sided sine amplitude
    return 2.0 * std::hypot(re, im) / win_sum;
}

int FaultDiagnostics::isolateFaultWindow(
    const std::vector<Eigen::Vector4d>& residuals,
    std::size_t start_idx,
    std::size_t count,
    double sample_rate,
    double fault_freq_hz,
    std::array<double, 4>& mags_out
) {
    if (count < 4 || start_idx + count > residuals.size()) {
        mags_out.fill(0.0);
        return -1;
    }

    for (int j = 0; j < 4; ++j) {
        mags_out[j] = computeToneAmplitude(
            residuals, start_idx, count, j, sample_rate, fault_freq_hz
        );
    }

    return static_cast<int>(
        std::distance(mags_out.begin(), std::max_element(mags_out.begin(), mags_out.end()))
    );
}

FrequencyDiagnosticReport FaultDiagnostics::runFrequencyDiagnostics(
    const std::vector<Eigen::Vector4d>& acc_history,
    const std::vector<Eigen::Vector4d>& torque_history,
    std::size_t warmup_samples,
    double sample_rate,
    double fault_freq_hz,
    int expected_fault_joint
) {
    FrequencyDiagnosticReport report;
    const std::size_t n_samples = std::min(acc_history.size(), torque_history.size());
    if (n_samples <= warmup_samples + 4) {
        return report;
    }

    const std::size_t count = n_samples - warmup_samples;
    report.flagged_acc_joint = isolateFaultWindow(
        acc_history, warmup_samples, count, sample_rate, fault_freq_hz, report.acc_mags
    );
    report.flagged_torque_joint = isolateFaultWindow(
        torque_history, warmup_samples, count, sample_rate, fault_freq_hz, report.torque_mags
    );

    if (expected_fault_joint >= 0 && expected_fault_joint < 4) {
        double max_other = 1e-9;
        for (int j = 0; j < 4; ++j) {
            if (j != expected_fault_joint) {
                max_other = std::max(max_other, report.torque_mags[j]);
            }
        }
        report.torque_snr_db = 20.0 * std::log10(
            std::max(report.torque_mags[expected_fault_joint], 1e-9) / max_other
        );
    }

    return report;
}

void FaultDiagnostics::printDiagnosticReport(
    const FrequencyDiagnosticReport& report,
    double fault_freq_hz,
    const std::array<const char*, 4>& joint_names
) {
    if (report.flagged_acc_joint < 0 || report.flagged_torque_joint < 0) {
        return;
    }

    std::cout << "\n[DIAGNOSTIC REPORT @ " << std::fixed << std::setprecision(1)
              << fault_freq_hz << " Hz: ACCELERATION vs. TORQUE]\n";
    std::cout << std::left << std::setw(20) << "Joint"
              << " | " << std::setw(25) << "Accel Ripple (rad/s^2)"
              << " | " << std::setw(20) << "Torque Ripple (Nm)" << "\n";
    std::cout << std::string(70, '-') << "\n";
    for (int j = 0; j < 4; ++j) {
        std::cout << std::left << std::setw(20) << joint_names[j]
                  << " | " << std::fixed << std::setprecision(6) << std::setw(25) << report.acc_mags[j]
                  << " | " << std::setw(20) << report.torque_mags[j] << "\n";
    }
    std::cout << "\n[ISOLATION RESULTS]\n"
              << "Algorithm via Acceleration  -> Flagged: " << joint_names[report.flagged_acc_joint] << "\n"
              << "Algorithm via Torque        -> Flagged: " << joint_names[report.flagged_torque_joint] << "\n";
}

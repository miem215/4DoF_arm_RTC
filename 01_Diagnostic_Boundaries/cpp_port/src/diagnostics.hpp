#pragma once

#include <Eigen/Dense>
#include <mujoco/mujoco.h>

#include <array>
#include <cstddef>
#include <vector>

struct ResidualSample {
    Eigen::Vector4d acc_residual     = Eigen::Vector4d::Zero();
    Eigen::Vector4d torque_residual  = Eigen::Vector4d::Zero();
    Eigen::Matrix4d M_arm            = Eigen::Matrix4d::Zero();
    Eigen::Vector2d M_inv_diag_cross = Eigen::Vector2d::Zero(); // [(M^-1)_11, (M^-1)_21]
};

struct FrequencyDiagnosticReport {
    std::array<double, 4> acc_mags{};
    std::array<double, 4> torque_mags{};
    int flagged_acc_joint    = -1;
    int flagged_torque_joint = -1;
    double torque_snr_db     = 0.0;
};

class FaultDiagnostics {
public:
    static constexpr std::array<int, 4> DEFAULT_ACTUATED_INDICES = {0, 1, 3, 4};

    explicit FaultDiagnostics(
        int nv,
        std::array<int, 4> actuated_indices = DEFAULT_ACTUATED_INDICES
    );

    // Zero-allocation online step: extracts the 4x4 actuated mass matrix M_arm
    // via mj_fullM and computes the acceleration residual (qacc_actual - acc_cmd).
    void extractInertiaAndAccResidual(
        const mjModel* model,
        const mjData* data,
        const Eigen::Vector4d& acc_cmd,
        Eigen::Vector4d& acc_res_out,
        Eigen::Matrix4d& M_arm_out
    );

    // Zero-allocation online step: computes acceleration residual, M_arm,
    // inverse-inertia coupling terms, and torque residual (tau_res = M_arm * acc_res).
    ResidualSample computeOnlineResiduals(
        const mjModel* model,
        const mjData* data,
        const Eigen::Vector4d& acc_cmd
    );

    // Projects an acceleration residual into torque space via M_arm.
    static Eigen::Vector4d projectToTorqueResidual(
        const Eigen::Matrix4d& M_arm,
        const Eigen::Vector4d& acc_res
    );

    // Computes (M_arm^-1)(1,1) and (M_arm^-1)(2,1) via SPD LDLT Cholesky.
    static Eigen::Vector2d computeShoulderElbowInverseInertia(
        const Eigen::Matrix4d& M_arm
    );

    // Single-frequency Hann-windowed DFT amplitude (coherent gain corrected).
    static double computeToneAmplitude(
        const std::vector<Eigen::Vector4d>& signal,
        std::size_t start_idx,
        std::size_t count,
        int channel,
        double sample_rate,
        double target_freq_hz
    );

    // Evaluates all 4 channels on [start_idx, start_idx + count) and returns the
    // flagged joint index (argmax) along with per-joint tone magnitudes.
    static int isolateFaultWindow(
        const std::vector<Eigen::Vector4d>& residuals,
        std::size_t start_idx,
        std::size_t count,
        double sample_rate,
        double fault_freq_hz,
        std::array<double, 4>& mags_out
    );

    // Post-run frequency diagnostics comparing acceleration vs. torque isolation
    // (C++ counterpart of python_rt_sim/diagnostics.py::run_frequency_diagnostics).
    static FrequencyDiagnosticReport runFrequencyDiagnostics(
        const std::vector<Eigen::Vector4d>& acc_history,
        const std::vector<Eigen::Vector4d>& torque_history,
        std::size_t warmup_samples,
        double sample_rate,
        double fault_freq_hz,
        int expected_fault_joint = 1
    );

    static void printDiagnosticReport(
        const FrequencyDiagnosticReport& report,
        double fault_freq_hz,
        const std::array<const char*, 4>& joint_names
    );

private:
    std::array<int, 4> actuated_indices_;
    // Pre-allocated dense inertia workspace so online RT calls allocate zero heap memory
    Eigen::Matrix<mjtNum, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> M_dense_;
};

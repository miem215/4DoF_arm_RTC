#include "filter.hpp"
#include "kinematics.hpp"
#include "nmpc_controller.hpp"

#include <Eigen/Dense>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <vector>

namespace {

constexpr double PI = 3.14159265358979323846;

double getConstantSpeedJointRef(double t, double amplitude, double freq_hz, double offset = 0.0) {
    const double omega = 2.0 * PI * freq_hz;
    return amplitude * std::sin(omega * t) + offset;
}

std::string resolveModelPath(const std::string& requested) {
    if (!requested.empty()) {
        return requested;
    }
    const std::array<std::string, 5> candidates = {
        "3DoFarm.xml",
        "../python_rt_sim/3DoFarm.xml",
        "../../python_rt_sim/3DoFarm.xml",
        "../../../python_rt_sim/3DoFarm.xml",
        "01_Diagnostic_Boundaries/python_rt_sim/3DoFarm.xml"
    };
    for (const auto& p : candidates) {
        if (std::filesystem::exists(p)) {
            return p;
        }
    }
    return "3DoFarm.xml";
}

struct TaskStats {
    double mean_ms = 0.0;
    double p99_ms  = 0.0;
    double wcet_ms = 0.0;
};

TaskStats computeStats(const std::vector<double>& samples, std::size_t skip) {
    if (samples.size() <= skip) {
        return {};
    }
    std::vector<double> sorted(samples.begin() + static_cast<std::ptrdiff_t>(skip), samples.end());
    const double sum = std::accumulate(sorted.begin(), sorted.end(), 0.0);
    std::sort(sorted.begin(), sorted.end());

    const double mean_v = sum / static_cast<double>(sorted.size());
    const std::size_t p99_idx = std::min(
        sorted.size() - 1,
        static_cast<std::size_t>(std::ceil(0.99 * static_cast<double>(sorted.size()))) - 1
    );
    return {mean_v, sorted[p99_idx], sorted.back()};
}

// Single-frequency Hann-windowed DFT amplitude estimate (in physical units, matching sqrt(2*PSD) peak)
double computeToneAmplitude(const std::vector<Eigen::Vector4d>& signal,
                            std::size_t start_idx,
                            int channel,
                            double sample_rate,
                            double target_freq_hz) {
    const std::size_t N = signal.size() - start_idx;
    if (N < 4) {
        return 0.0;
    }

    // Remove DC mean first
    double mean_val = 0.0;
    for (std::size_t n = 0; n < N; ++n) {
        mean_val += signal[start_idx + n](channel);
    }
    mean_val /= static_cast<double>(N);

    double re = 0.0;
    double im = 0.0;
    double win_sum = 0.0;
    const double omega = 2.0 * PI * target_freq_hz / sample_rate;
    const double inv_nm1 = 1.0 / static_cast<double>(N - 1);

    for (std::size_t n = 0; n < N; ++n) {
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

void printUsage(const char* argv0) {
    std::cout << "Usage: " << argv0 << " [options]\n"
              << "  --xml <path>        Path to 3DoFarm.xml (auto-detected by default)\n"
              << "  --duration <sec>    Simulation duration in seconds (default: 15.0)\n"
              << "  --horizon <N>       NMPC prediction horizon (default: 10)\n"
              << "  --stiffness <val>   Joint 2 flex stiffness [Nm/rad] (default: 50000.0)\n"
              << "  --seed <uint>       RNG seed for sensor noise (default: 42)\n"
              << "  --csv <path>        CSV output path (default: sim_log.csv)\n"
              << "  --no-csv            Disable CSV export\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string xml_arg;
    std::string csv_path = "sim_log.csv";
    double duration_sec = 15.0;
    int horizon         = 10;      // Matches main.py (NMPCController(dt=dt, horizon=10))
    double stiffness    = 50000.0; // Matches main.py (nominal stiffness)
    unsigned int seed   = 42;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--xml" && i + 1 < argc) {
            xml_arg = argv[++i];
        } else if (arg == "--duration" && i + 1 < argc) {
            duration_sec = std::stod(argv[++i]);
        } else if (arg == "--horizon" && i + 1 < argc) {
            horizon = std::stoi(argv[++i]);
        } else if (arg == "--stiffness" && i + 1 < argc) {
            stiffness = std::stod(argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            seed = static_cast<unsigned int>(std::stoul(argv[++i]));
        } else if (arg == "--csv" && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (arg == "--no-csv") {
            csv_path.clear();
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        }
    }

    // --- 1. MuJoCo Setup ---
    const std::string xml_path = resolveModelPath(xml_arg);
    char error[1024] = {0};
    mjModel* model = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
    if (model == nullptr) {
        std::cerr << "Failed to load MuJoCo XML '" << xml_path << "': " << error << "\n";
        return 1;
    }

    mjData* data = mj_makeData(model);
    if (data == nullptr) {
        std::cerr << "Failed to allocate mjData.\n";
        mj_deleteModel(model);
        return 1;
    }

    mj_resetDataKeyframe(model, data, 0);
    mj_forward(model, data);

    // Match timesteps from main.py
    constexpr double dt = 0.02;         // 50 Hz RT control loop (T = 20 ms)
    model->opt.timestep = 0.0002;       // 5 kHz physics integration
    constexpr int physics_substeps = 100;

    const int spring_joint_id = mj_name2id(model, mjOBJ_JOINT, "joint2_flex");
    const int ee_site_id      = mj_name2id(model, mjOBJ_SITE, "end_effector");
    if (spring_joint_id < 0 || ee_site_id < 0) {
        std::cerr << "Error: required joint 'joint2_flex' or site 'end_effector' not found in model.\n";
        mj_deleteData(data);
        mj_deleteModel(model);
        return 1;
    }

    NMPCController controller(dt, horizon);
    UnscentedKalmanFilter ukf(dt);
    KinematicsEngine kin;

    // Diagnostic trajectory & fault injection parameters (matching main.py)
    constexpr double sweep_amplitude = 0.4; // rad
    constexpr double sweep_frequency = 0.2; // Hz
    constexpr double joint_2_offset  = 0.8; // rad

    constexpr double fault_frequency = 6.0; // Hz (ballscrew/nut defect on Joint 2)
    constexpr double fault_amplitude = 1.8; // Nm torque disturbance

    const std::array<const char*, 4> joint_names = {
        "Joint 1 (Base)",
        "Joint 2 (Shoulder)",
        "Joint 3 (Elbow)",
        "Joint 4 (Wrist)"
    };
    constexpr std::array<int, 4> actuated_indices = {0, 1, 3, 4};

    const int total_steps = static_cast<int>(std::round(duration_sec / dt));

    // Pre-allocate logging buffers so the RT loop performs zero heap allocations
    std::vector<double> time_history;
    std::vector<Eigen::Vector3d> ee_ref_history;
    std::vector<Eigen::Vector3d> ee_act_history;
    std::vector<Eigen::Vector4d> q_ref_history;
    std::vector<Eigen::Vector4d> q_true_history;
    std::vector<Eigen::Vector4d> q_est_history;
    std::vector<Eigen::Vector4d> dq_true_history;
    std::vector<Eigen::Vector4d> dq_est_history;
    std::vector<double>          q_flex_history;
    std::vector<Eigen::Vector4d> applied_torque_history;
    std::vector<Eigen::Vector4d> acc_history;
    std::vector<Eigen::Vector4d> torque_history;
    std::vector<Eigen::Vector4d> torque_command;
    std::vector<Eigen::Vector2d> M_inv_history;

    std::vector<double> t_ukf_ms;
    std::vector<double> t_nmpc_ms;
    std::vector<double> t_id_ms;
    std::vector<double> t_diag_ms;

    time_history.reserve(total_steps);
    ee_ref_history.reserve(total_steps);
    ee_act_history.reserve(total_steps);
    q_ref_history.reserve(total_steps);
    q_true_history.reserve(total_steps);
    q_est_history.reserve(total_steps);
    dq_true_history.reserve(total_steps);
    dq_est_history.reserve(total_steps);
    q_flex_history.reserve(total_steps);
    applied_torque_history.reserve(total_steps);
    acc_history.reserve(total_steps);
    torque_history.reserve(total_steps);
    torque_command.reserve(total_steps);
    M_inv_history.reserve(total_steps);
    t_ukf_ms.reserve(total_steps);
    t_nmpc_ms.reserve(total_steps);
    t_id_ms.reserve(total_steps);
    t_diag_ms.reserve(total_steps);

    // Pre-allocated workspace for dense inertia matrix extraction
    const int nv = model->nv;
    Eigen::Matrix<mjtNum, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> M_dense(nv, nv);
    Eigen::Matrix4d M_arm;

    // Gaussian sensor noise generators matching main.py (pos std=0.003, vel std=0.01)
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise_pos(0.0, 0.003);
    std::normal_distribution<double> noise_vel(0.0, 0.01);

    Eigen::Vector4d u_prev = Eigen::Vector4d::Zero();

    std::cout << "Starting C++ Real-Time Diagnostic Run\n"
              << "  Model     : " << xml_path << "\n"
              << "  Duration  : " << duration_sec << " s (" << total_steps << " control steps @ "
              << (1.0 / dt) << " Hz)\n"
              << "  Horizon   : " << horizon << "\n"
              << "  Stiffness : " << stiffness << " Nm/rad\n\n";

    using Clock = std::chrono::steady_clock;
    using Ms    = std::chrono::duration<double, std::milli>;

    // --- 2. Main Real-Time Control Loop ---
    for (int step = 0; step < total_steps; ++step) {
        const double sim_time = data->time;
        model->jnt_stiffness[spring_joint_id] = stiffness;

        // --- 1. SENSOR (Hardware Reality with Noise) ---
        Eigen::Vector4d q_true;
        Eigen::Vector4d dq_true;
        UnscentedKalmanFilter::Vec8 z_meas;
        for (int j = 0; j < 4; ++j) {
            q_true(j)     = data->sensordata[j];
            dq_true(j)    = data->sensordata[j + 4];
            z_meas(j)     = q_true(j)  + noise_pos(rng);
            z_meas(j + 4) = dq_true(j) + noise_vel(rng);
        }
        const double q_flex_curr = data->qpos[2];
        const Eigen::Vector3d ee_actual(
            data->site_xpos[3 * ee_site_id + 0],
            data->site_xpos[3 * ee_site_id + 1],
            data->site_xpos[3 * ee_site_id + 2]
        );

        // --- 2. STATE ESTIMATION (UKF Pipeline) ---
        auto t0 = Clock::now();
        ukf.predict(u_prev);
        const auto [q_est, dq_est] = ukf.update(z_meas);
        auto t1 = Clock::now();
        t_ukf_ms.push_back(Ms(t1 - t0).count());

        // --- 3. CONSTANT-SPEED REFERENCE GENERATION ---
        Eigen::Vector4d q_ref_joints;
        q_ref_joints << 0.0,
                        getConstantSpeedJointRef(sim_time, sweep_amplitude, sweep_frequency, joint_2_offset),
                        -0.6,
                        0.0;
        const Eigen::Vector3d dynamic_target_pos = kin.forwardKinematics(q_ref_joints);

        // --- 4. CONTROL LOOP (NMPC) ---
        t0 = Clock::now();
        const Eigen::Vector4d optimal_acc = controller.solve(q_est, dq_est, dynamic_target_pos, stiffness);
        t1 = Clock::now();
        t_nmpc_ms.push_back(Ms(t1 - t0).count());
        u_prev = optimal_acc;

        // --- 5. INVERSE DYNAMICS, FAULT INJECTION & PHYSICS UPDATE ---
        t0 = Clock::now();
        data->qacc[0] = optimal_acc(0); // joint1
        data->qacc[1] = optimal_acc(1); // joint2 (dummy motor)
        data->qacc[2] = 0.0;            // joint2_flex (rigid ID assumption)
        data->qacc[3] = optimal_acc(2); // joint3 (elbow)
        data->qacc[4] = optimal_acc(3); // joint4 (wrist)

        mj_inverse(model, data);

        Eigen::Vector4d applied_torque;
        applied_torque(0) = data->qfrc_inverse[0];
        applied_torque(1) = data->qfrc_inverse[1];
        applied_torque(2) = data->qfrc_inverse[3]; // Skip index 2 (passive spring)
        applied_torque(3) = data->qfrc_inverse[4]; // Wrist DoF -> wrist actuator
        t1 = Clock::now();
        t_id_ms.push_back(Ms(t1 - t0).count());

        // Inject 6.0 Hz hardware torque ripple on Joint 2
        const double torque_ripple = fault_amplitude * std::sin(2.0 * PI * fault_frequency * sim_time);
        applied_torque(1) += torque_ripple;

        // Send torques to actuators & advance MuJoCo physics
        for (int j = 0; j < 4; ++j) {
            data->ctrl[j] = applied_torque(j);
        }
        for (int sub = 0; sub < physics_substeps; ++sub) {
            mj_step(model, data);
        }

        // --- 6. ONLINE DIAGNOSTICS (Inertia & Torque Residuals) ---
        t0 = Clock::now();
        Eigen::Vector4d qacc_actuated;
        for (int j = 0; j < 4; ++j) {
            qacc_actuated(j) = data->qacc[actuated_indices[j]];
        }
        const Eigen::Vector4d current_acc_residual = qacc_actuated - optimal_acc;

        mj_fullM(model, M_dense.data(), data->qM);
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                M_arm(r, c) = M_dense(actuated_indices[r], actuated_indices[c]);
            }
        }

        // SPD Cholesky inverse of 4x4 actuated mass matrix
        const Eigen::Matrix4d M_inv = M_arm.ldlt().solve(Eigen::Matrix4d::Identity());
        const Eigen::Vector4d current_torque_residual = M_arm * current_acc_residual;
        t1 = Clock::now();
        t_diag_ms.push_back(Ms(t1 - t0).count());

        time_history.push_back(sim_time);
        ee_ref_history.push_back(dynamic_target_pos);
        ee_act_history.push_back(ee_actual);
        q_ref_history.push_back(q_ref_joints);
        q_true_history.push_back(q_true);
        q_est_history.push_back(q_est);
        dq_true_history.push_back(dq_true);
        dq_est_history.push_back(dq_est);
        q_flex_history.push_back(q_flex_curr);
        applied_torque_history.push_back(applied_torque);
        acc_history.push_back(current_acc_residual);
        torque_history.push_back(current_torque_residual);
        torque_command.push_back(optimal_acc);
        M_inv_history.emplace_back(M_inv(1, 1), M_inv(2, 1));

        if ((step + 1) % 100 == 0) {
            std::cout << "Simulation Time: " << std::fixed << std::setprecision(2)
                      << data->time << " seconds\n";
        }
    }

    // --- 3. REAL-TIME PROFILING SUMMARY (matching main.py) ---
    if (t_nmpc_ms.size() > 10) {
        constexpr std::size_t warmup_skip = 5;
        constexpr double period_ms = dt * 1000.0;

        struct NamedTask {
            const char* name;
            TaskStats stats;
        };
        const std::array<NamedTask, 4> tasks = {{
            {"UKF (State Estimation)", computeStats(t_ukf_ms,  warmup_skip)},
            {"NMPC (C++/OSQP)       ", computeStats(t_nmpc_ms, warmup_skip)},
            {"Inverse Dynamics      ", computeStats(t_id_ms,   warmup_skip)},
            {"Online Diagnostics    ", computeStats(t_diag_ms, warmup_skip)},
        }};

        std::cout << "\n=== REAL-TIME EXECUTION PROFILE (Period T = "
                  << std::fixed << std::setprecision(1) << period_ms << " ms) ===\n";
        std::cout << std::left << std::setw(24) << "Task"
                  << " | " << std::right << std::setw(9) << "Mean (ms)"
                  << " | " << std::setw(9) << "P99 (ms)"
                  << " | " << std::setw(9) << "WCET (ms)"
                  << " | " << std::setw(13) << "Util (WCET/T)" << "\n";
        std::cout << std::string(76, '-') << "\n";

        double total_wcet = 0.0;
        for (const auto& task : tasks) {
            total_wcet += task.stats.wcet_ms;
            std::cout << std::left << std::setw(24) << task.name
                      << " | " << std::right << std::fixed << std::setprecision(4)
                      << std::setw(9) << task.stats.mean_ms
                      << " | " << std::setw(9) << task.stats.p99_ms
                      << " | " << std::setw(9) << task.stats.wcet_ms
                      << " | " << std::setprecision(2) << std::setw(12)
                      << (task.stats.wcet_ms / period_ms * 100.0) << "%\n";
        }
        std::cout << std::string(76, '-') << "\n";
        std::cout << "Total Worst-Case Sum: " << std::fixed << std::setprecision(4)
                  << total_wcet << " ms / " << std::setprecision(1) << period_ms
                  << " ms (" << std::setprecision(2) << (total_wcet / period_ms * 100.0)
                  << "% utilization)\n";
    }

    // --- 4. CONTROL & TRACKING PERFORMANCE SUMMARY ---
    const double sample_rate = 1.0 / dt;
    const std::size_t warmup_samples = static_cast<std::size_t>(3.0 / dt);
    if (!ee_act_history.empty()) {
        const std::size_t start = (ee_act_history.size() > warmup_samples) ? warmup_samples : 0;
        const std::size_t count = ee_act_history.size() - start;

        double sum_ee_err    = 0.0;
        double sum_ee_err_sq = 0.0;
        double max_ee_err    = 0.0;
        double sum_ukf_q_sq  = 0.0;
        double sum_ukf_dq_sq = 0.0;
        double max_torque    = 0.0;
        double max_flex_rad  = 0.0;

        for (std::size_t i = start; i < ee_act_history.size(); ++i) {
            const double ee_err = (ee_act_history[i] - ee_ref_history[i]).norm();
            sum_ee_err    += ee_err;
            sum_ee_err_sq += ee_err * ee_err;
            max_ee_err     = std::max(max_ee_err, ee_err);

            sum_ukf_q_sq  += (q_est_history[i]  - q_true_history[i]).squaredNorm();
            sum_ukf_dq_sq += (dq_est_history[i] - dq_true_history[i]).squaredNorm();
            max_torque     = std::max(max_torque, applied_torque_history[i].cwiseAbs().maxCoeff());
            max_flex_rad   = std::max(max_flex_rad, std::abs(q_flex_history[i]));
        }

        const double mean_ee_mm  = (sum_ee_err / static_cast<double>(count)) * 1000.0;
        const double rmse_ee_mm  = std::sqrt(sum_ee_err_sq / static_cast<double>(count)) * 1000.0;
        const double max_ee_mm   = max_ee_err * 1000.0;
        const double ukf_q_mrad  = std::sqrt(sum_ukf_q_sq  / static_cast<double>(count * 4)) * 1000.0;
        const double ukf_dq_rmse = std::sqrt(sum_ukf_dq_sq / static_cast<double>(count * 4));

        std::cout << "\n=== NMPC CONTROL & TRACKING PERFORMANCE (steady-state t >= "
                  << std::fixed << std::setprecision(1) << (start * dt) << " s) ===\n";
        std::cout << "  EE Tracking Mean Error : " << std::setprecision(2) << mean_ee_mm << " mm\n"
                  << "  EE Tracking RMSE       : " << rmse_ee_mm << " mm\n"
                  << "  EE Tracking Max Error  : " << max_ee_mm  << " mm\n"
                  << "  UKF Position RMSE      : " << std::setprecision(3) << ukf_q_mrad  << " mrad\n"
                  << "  UKF Velocity RMSE      : " << ukf_dq_rmse << " rad/s\n"
                  << "  Peak Applied Torque    : " << std::setprecision(2) << max_torque  << " Nm (limit: 500 Nm)\n"
                  << "  Peak J2 Flex Deflect.  : " << std::setprecision(3) << (max_flex_rad * 1000.0) << " mrad\n";
    }

    // --- 5. POST-RUN FAULT ISOLATION SUMMARY (matching diagnostics.py) ---
    if (acc_history.size() > warmup_samples + 100) {
        std::array<double, 4> acc_mags{};
        std::array<double, 4> torque_mags{};
        for (int j = 0; j < 4; ++j) {
            acc_mags[j]    = computeToneAmplitude(acc_history,    warmup_samples, j, sample_rate, fault_frequency);
            torque_mags[j] = computeToneAmplitude(torque_history, warmup_samples, j, sample_rate, fault_frequency);
        }

        const int root_acc_idx = static_cast<int>(
            std::distance(acc_mags.begin(), std::max_element(acc_mags.begin(), acc_mags.end()))
        );
        const int root_torque_idx = static_cast<int>(
            std::distance(torque_mags.begin(), std::max_element(torque_mags.begin(), torque_mags.end()))
        );

        std::cout << "\n[DIAGNOSTIC REPORT @ " << std::fixed << std::setprecision(1)
                  << fault_frequency << " Hz: ACCELERATION vs. TORQUE]\n";
        std::cout << std::left << std::setw(20) << "Joint"
                  << " | " << std::setw(25) << "Accel Ripple (rad/s^2)"
                  << " | " << std::setw(20) << "Torque Ripple (Nm)" << "\n";
        std::cout << std::string(70, '-') << "\n";
        for (int j = 0; j < 4; ++j) {
            std::cout << std::left << std::setw(20) << joint_names[j]
                      << " | " << std::fixed << std::setprecision(6) << std::setw(25) << acc_mags[j]
                      << " | " << std::setw(20) << torque_mags[j] << "\n";
        }
        std::cout << "\n[ISOLATION RESULTS]\n"
                  << "Algorithm via Acceleration  -> Flagged: " << joint_names[root_acc_idx] << "\n"
                  << "Algorithm via Torque        -> Flagged: " << joint_names[root_torque_idx] << "\n";
    }

    // --- 6. CSV EXPORT FOR CONTROL & DIAGNOSTIC PLOTTING ---
    if (!csv_path.empty()) {
        std::ofstream ofs(csv_path);
        if (ofs) {
            ofs << "time,"
                << "ee_ref_x,ee_ref_y,ee_ref_z,"
                << "ee_act_x,ee_act_y,ee_act_z,ee_err_norm,"
                << "q_ref_0,q_ref_1,q_ref_2,q_ref_3,"
                << "q_true_0,q_true_1,q_true_2,q_true_3,"
                << "q_est_0,q_est_1,q_est_2,q_est_3,"
                << "dq_true_0,dq_true_1,dq_true_2,dq_true_3,"
                << "dq_est_0,dq_est_1,dq_est_2,dq_est_3,"
                << "q_flex,"
                << "acc_cmd_0,acc_cmd_1,acc_cmd_2,acc_cmd_3,"
                << "torque_cmd_0,torque_cmd_1,torque_cmd_2,torque_cmd_3,"
                << "acc_res_0,acc_res_1,acc_res_2,acc_res_3,"
                << "torque_res_0,torque_res_1,torque_res_2,torque_res_3,"
                << "M_inv_11,M_inv_21\n";
            ofs << std::fixed << std::setprecision(8);
            for (std::size_t i = 0; i < time_history.size(); ++i) {
                const double ee_err = (ee_act_history[i] - ee_ref_history[i]).norm();
                ofs << time_history[i];
                for (int j = 0; j < 3; ++j) ofs << ',' << ee_ref_history[i](j);
                for (int j = 0; j < 3; ++j) ofs << ',' << ee_act_history[i](j);
                ofs << ',' << ee_err;
                for (int j = 0; j < 4; ++j) ofs << ',' << q_ref_history[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << q_true_history[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << q_est_history[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << dq_true_history[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << dq_est_history[i](j);
                ofs << ',' << q_flex_history[i];
                for (int j = 0; j < 4; ++j) ofs << ',' << torque_command[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << applied_torque_history[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << acc_history[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << torque_history[i](j);
                ofs << ',' << M_inv_history[i](0) << ',' << M_inv_history[i](1) << '\n';
            }
            std::cout << "\nSaved control & diagnostic log to: "
                      << std::filesystem::absolute(csv_path).string() << "\n";
        } else {
            std::cerr << "Warning: failed to open CSV output path '" << csv_path << "'.\n";
        }
    }

    mj_deleteData(data);
    mj_deleteModel(model);
    return 0;
}

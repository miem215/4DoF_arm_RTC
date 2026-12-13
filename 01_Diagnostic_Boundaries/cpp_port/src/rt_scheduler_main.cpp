#include "diagnostics.hpp"
#include "filter.hpp"
#include "kinematics.hpp"
#include "lockfree_buffer.hpp"
#include "nmpc_controller.hpp"
#include "rt_platform.hpp"
#include "rt_profiler.hpp"

#include <Eigen/Dense>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr double PI = 3.14159265358979323846;

double getConstantSpeedJointRef(double t, double amplitude, double freq_hz, double offset = 0.0) {
    return amplitude * std::sin(2.0 * PI * freq_hz * t) + offset;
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

// --- Lock-Free Inter-Thread Payloads (trivially copyable) ---

struct StateSnapshot {
    std::uint64_t seq_id = 0;
    double sim_time_s    = 0.0;
    std::int64_t capture_ns = 0; // Steady-clock timestamp when sensor was sampled
    double q_est[4]  = {0.0, 0.0, 0.0, 0.0};
    double dq_est[4] = {0.0, 0.0, 0.0, 0.0};
};

struct ControlCommand {
    std::uint64_t cmd_seq_id    = 0;
    std::uint64_t source_seq_id = 0;
    std::int64_t state_capture_ns = 0;
    std::int64_t cmd_ready_ns     = 0;
    double acc_cmd[4] = {0.0, 0.0, 0.0, 0.0};
    int solve_iter    = 0;
    bool solve_ok     = true;
};

struct DiagnosticSample {
    double sim_time_s = 0.0;
    double acc_res[4] = {0.0, 0.0, 0.0, 0.0};
    double M_arm[16]  = {0.0}; // 4x4 column-major actuated inertia matrix
    double M_inv_11   = 0.0;
    double M_inv_21   = 0.0;
};

void busySpinMs(double delay_ms) {
    if (delay_ms <= 0.0) {
        return;
    }
    const auto target = rt::Clock::now() + std::chrono::duration_cast<rt::Ns>(rt::Ms(delay_ms));
    while (rt::Clock::now() < target) {
        // Intentional compute load simulation
    }
}

void printUsage(const char* argv0) {
    std::cout << "Usage: " << argv0 << " [options]\n"
              << "  --xml <path>             Path to 3DoFarm.xml (auto-detected by default)\n"
              << "  --duration <sec>         Wall-clock run duration in seconds (default: 10.0)\n"
              << "  --t1-ms <ms>             T1 fast servo+UKF+ID period in ms (default: 2.0 = 500 Hz)\n"
              << "  --t2-ms <ms>             T2 outer NMPC period in ms (default: 20.0 = 50 Hz)\n"
              << "  --t3-ms <ms>             T3 diagnostics period in ms (default: 100.0 = 10 Hz)\n"
              << "  --spin-wait              Use hybrid sleep+spin timers for sub-ms precision\n"
              << "  --horizon <N>            NMPC prediction horizon (default: 10)\n"
              << "  --max-iter <K>           OSQP max iterations (default: 400)\n"
              << "  --stiffness <val>        Joint 2 flex stiffness [Nm/rad] (default: 50000.0)\n"
              << "  --pin-mode <mode>        multicore | single | unpinned (default: multicore)\n"
              << "  --stress-threads <K>     Background CPU/cache contention threads (default: 0)\n"
              << "  --stress-shared          Pin stress threads onto the same core(s) as control tasks\n"
              << "  --inject-delay-ms <ms>   Extra synthetic compute delay per NMPC solve (default: 0.0)\n"
              << "  --seed <uint>            RNG seed for sensor noise (default: 42)\n"
              << "  --csv-timing <path>      Export per-job timing CSV (T1/T2/T3)\n"
              << "  --csv-control <path>     Export 50 Hz control/tracking CSV (plot_results.py format)\n"
              << "  --summary-csv <path>     Append one summary metrics row for batch sweeps\n";
}

std::string formatTaskLabel(const char* prefix, double period_ms) {
    const double hz = 1000.0 / period_ms;
    std::ostringstream oss;
    oss << prefix << " (";
    if (std::abs(hz - std::round(hz)) < 1e-3) {
        oss << static_cast<long long>(std::round(hz));
    } else {
        oss << std::fixed << std::setprecision(1) << hz;
    }
    oss << "Hz)";
    return oss.str();
}

} // namespace

int main(int argc, char** argv) {
    std::string xml_arg;
    std::string pin_mode    = "multicore";
    std::string csv_timing;
    std::string csv_control;
    std::string summary_csv;
    double duration_sec     = 10.0;
    double t1_ms            = 2.0;
    double t2_ms            = 20.0;
    double t3_ms            = 100.0;
    bool spin_wait          = false;
    int horizon             = 10;
    int max_iter            = 400;
    double stiffness        = 50000.0;
    int stress_threads      = 0;
    bool stress_shared      = false;
    double inject_delay_ms  = 0.0;
    unsigned int seed       = 42;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--xml" && i + 1 < argc) {
            xml_arg = argv[++i];
        } else if (arg == "--duration" && i + 1 < argc) {
            duration_sec = std::stod(argv[++i]);
        } else if (arg == "--t1-ms" && i + 1 < argc) {
            t1_ms = std::stod(argv[++i]);
        } else if (arg == "--t2-ms" && i + 1 < argc) {
            t2_ms = std::stod(argv[++i]);
        } else if (arg == "--t3-ms" && i + 1 < argc) {
            t3_ms = std::stod(argv[++i]);
        } else if (arg == "--spin-wait") {
            spin_wait = true;
        } else if (arg == "--horizon" && i + 1 < argc) {
            horizon = std::stoi(argv[++i]);
        } else if (arg == "--max-iter" && i + 1 < argc) {
            max_iter = std::stoi(argv[++i]);
        } else if (arg == "--stiffness" && i + 1 < argc) {
            stiffness = std::stod(argv[++i]);
        } else if (arg == "--pin-mode" && i + 1 < argc) {
            pin_mode = argv[++i];
        } else if (arg == "--stress-threads" && i + 1 < argc) {
            stress_threads = std::stoi(argv[++i]);
        } else if (arg == "--stress-shared") {
            stress_shared = true;
        } else if (arg == "--inject-delay-ms" && i + 1 < argc) {
            inject_delay_ms = std::stod(argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            seed = static_cast<unsigned int>(std::stoul(argv[++i]));
        } else if (arg == "--csv-timing" && i + 1 < argc) {
            csv_timing = argv[++i];
        } else if (arg == "--csv-control" && i + 1 < argc) {
            csv_control = argv[++i];
        } else if (arg == "--summary-csv" && i + 1 < argc) {
            summary_csv = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        }
    }

    if (t1_ms <= 0.0 || t2_ms <= 0.0 || t3_ms <= 0.0) {
        std::cerr << "Error: --t1-ms, --t2-ms, and --t3-ms must all be positive.\n";
        return 1;
    }
    if (!(t1_ms <= t2_ms && t2_ms <= t3_ms)) {
        std::cerr << "Error: Rate-Monotonic Scheduling requires T1 <= T2 <= T3 "
                  << "(got T1=" << t1_ms << " ms, T2=" << t2_ms << " ms, T3=" << t3_ms << " ms).\n";
        return 1;
    }

    // --- 1. Process-level RT Guard & Core Assignment ---
    rt::ProcessRtGuard rt_guard;

    const int hw_cores = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
    int core_t1 = -1;
    int core_t2 = -1;
    int core_t3 = -1;
    bool use_rt_prio = true;

    if (pin_mode == "multicore") {
        core_t1 = (hw_cores >= 2) ? 1 : 0;
        core_t2 = (hw_cores >= 3) ? 2 : (hw_cores - 1);
        core_t3 = (hw_cores >= 4) ? 3 : (hw_cores - 1);
    } else if (pin_mode == "single") {
        core_t1 = (hw_cores >= 2) ? 1 : 0;
        core_t2 = core_t1;
        core_t3 = core_t1;
    } else if (pin_mode == "unpinned") {
        use_rt_prio = false;
    } else {
        std::cerr << "Unknown --pin-mode '" << pin_mode << "'. Use multicore|single|unpinned.\n";
        return 1;
    }

    // --- 2. MuJoCo Plant Setup (owned exclusively by T1) ---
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

    const int spring_joint_id = mj_name2id(model, mjOBJ_JOINT, "joint2_flex");
    const int ee_site_id      = mj_name2id(model, mjOBJ_SITE, "end_effector");
    if (spring_joint_id < 0 || ee_site_id < 0) {
        std::cerr << "Error: required joint 'joint2_flex' or site 'end_effector' not found.\n";
        mj_deleteData(data);
        mj_deleteModel(model);
        return 1;
    }

    // Multi-rate periods (Rate-Monotonic: T1 <= T2 <= T3)
    const double dt_fast = t1_ms * 1e-3;
    const double dt_nmpc = t2_ms * 1e-3;
    const double dt_diag = t3_ms * 1e-3;
    const auto period_t1 = std::chrono::duration_cast<rt::Ns>(rt::Ms(t1_ms));
    const auto period_t2 = std::chrono::duration_cast<rt::Ns>(rt::Ms(t2_ms));
    const auto period_t3 = std::chrono::duration_cast<rt::Ns>(rt::Ms(t3_ms));

    // Keep MuJoCo physics timestep <= 0.2 ms while dividing dt_fast evenly
    const int physics_substeps = std::max(1, static_cast<int>(std::ceil(dt_fast / 0.0002 - 1e-9)));
    const double dt_physics    = dt_fast / static_cast<double>(physics_substeps);
    const std::size_t decimate_50hz = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::round(0.02 / dt_fast))
    );
    const std::uint64_t stale_tick_limit = std::max<std::uint64_t>(
        2, static_cast<std::uint64_t>(std::ceil(1.2 * t2_ms / t1_ms))
    );
    const double stale_threshold_ms = static_cast<double>(stale_tick_limit) * t1_ms;

    model->opt.timestep = dt_physics;
    model->jnt_stiffness[spring_joint_id] = stiffness;

    constexpr double sweep_amplitude = 0.4;
    constexpr double sweep_frequency = 0.2;
    constexpr double joint_2_offset  = 0.8;
    constexpr double fault_frequency = 6.0;
    constexpr double fault_amplitude = 1.8;
    const std::array<const char*, 4> joint_names = {
        "Joint 1 (Base)", "Joint 2 (Shoulder)", "Joint 3 (Elbow)", "Joint 4 (Wrist)"
    };

    const std::size_t total_t1_steps = static_cast<std::size_t>(std::round(duration_sec / dt_fast));
    const std::size_t expected_t2    = static_cast<std::size_t>(std::ceil(duration_sec / dt_nmpc)) + 16;
    const std::size_t expected_t3    = static_cast<std::size_t>(std::ceil(duration_sec / dt_diag)) + 8;

    // --- 3. Lock-Free IPC & Profilers ---
    rt::SeqLockBuffer<StateSnapshot> state_buf;
    rt::SeqLockBuffer<ControlCommand> cmd_buf;
    auto diag_ring_ptr = std::make_unique<rt::SpscRingBuffer<DiagnosticSample, 4096>>();
    auto& diag_ring = *diag_ring_ptr;

    rt::TaskProfiler prof_t1(formatTaskLabel("T1: Servo+UKF+ID", t1_ms), t1_ms, total_t1_steps + 16);
    rt::TaskProfiler prof_t2(formatTaskLabel("T2: NMPC/OSQP   ", t2_ms), t2_ms, expected_t2);
    rt::TaskProfiler prof_t3(formatTaskLabel("T3: Diagnostics ", t3_ms), t3_ms, expected_t3);

    // Pre-allocated control & latency telemetry buffers (owned by T1)
    const std::size_t log_cap = total_t1_steps / decimate_50hz + 16;
    std::vector<double>          time_50hz;
    std::vector<Eigen::Vector3d> ee_ref_50hz;
    std::vector<Eigen::Vector3d> ee_act_50hz;
    std::vector<Eigen::Vector4d> q_ref_50hz;
    std::vector<Eigen::Vector4d> q_true_50hz;
    std::vector<Eigen::Vector4d> q_est_50hz;
    std::vector<Eigen::Vector4d> dq_true_50hz;
    std::vector<Eigen::Vector4d> dq_est_50hz;
    std::vector<double>          q_flex_50hz;
    std::vector<Eigen::Vector4d> acc_cmd_50hz;
    std::vector<Eigen::Vector4d> applied_torque_50hz;
    std::vector<Eigen::Vector4d> acc_res_50hz;
    std::vector<Eigen::Vector4d> torque_res_50hz;
    std::vector<Eigen::Vector2d> M_inv_50hz;

    time_50hz.reserve(log_cap);
    ee_ref_50hz.reserve(log_cap);
    ee_act_50hz.reserve(log_cap);
    q_ref_50hz.reserve(log_cap);
    q_true_50hz.reserve(log_cap);
    q_est_50hz.reserve(log_cap);
    dq_true_50hz.reserve(log_cap);
    dq_est_50hz.reserve(log_cap);
    q_flex_50hz.reserve(log_cap);
    acc_cmd_50hz.reserve(log_cap);
    applied_torque_50hz.reserve(log_cap);
    acc_res_50hz.reserve(log_cap);
    torque_res_50hz.reserve(log_cap);
    M_inv_50hz.reserve(log_cap);

    std::vector<double> e2e_fresh_latency_ms;
    std::vector<double> cmd_age_ms;
    std::vector<double> nmpc_iters;
    e2e_fresh_latency_ms.reserve(expected_t2);
    cmd_age_ms.reserve(total_t1_steps);
    nmpc_iters.reserve(expected_t2);

    std::atomic<std::uint64_t> nmpc_fallbacks{0};
    std::atomic<std::uint64_t> t1_stale_ticks{0};

    // Pre-allocated online diagnostics history (owned by T3)
    std::vector<Eigen::Vector4d> diag_acc_res_500hz;
    std::vector<Eigen::Vector4d> diag_torque_res_500hz;
    diag_acc_res_500hz.reserve(total_t1_steps + 64);
    diag_torque_res_500hz.reserve(total_t1_steps + 64);
    std::uint64_t t3_steady_checks   = 0;
    std::uint64_t t3_correct_isol    = 0;

    // Warm-up controllers before releasing the synchronized RT clock
    UnscentedKalmanFilter ukf(dt_fast);
    NMPCController nmpc(dt_nmpc, horizon, max_iter);
    KinematicsEngine kin_t1;
    KinematicsEngine kin_t2;
    FaultDiagnostics diag_t1(model->nv);

    {
        Eigen::Vector4d q0, dq0;
        for (int j = 0; j < 4; ++j) {
            q0(j)  = data->sensordata[j];
            dq0(j) = data->sensordata[j + 4];
        }
        Eigen::Vector4d q_ref0(0.0, getConstantSpeedJointRef(0.0, sweep_amplitude, sweep_frequency, joint_2_offset), -0.6, 0.0);
        const Eigen::Vector3d target0 = kin_t2.forwardKinematics(q_ref0);
        const Eigen::Vector4d u0 = nmpc.solve(q0, dq0, target0, stiffness);

        const auto now_ns = std::chrono::duration_cast<rt::Ns>(rt::Clock::now().time_since_epoch()).count();
        StateSnapshot init_snap{};
        init_snap.seq_id = 0;
        init_snap.sim_time_s = 0.0;
        init_snap.capture_ns = now_ns;
        for (int j = 0; j < 4; ++j) {
            init_snap.q_est[j]  = q0(j);
            init_snap.dq_est[j] = dq0(j);
        }
        state_buf.write(init_snap);

        ControlCommand init_cmd{};
        init_cmd.cmd_seq_id       = 0;
        init_cmd.source_seq_id    = 0;
        init_cmd.state_capture_ns = now_ns;
        init_cmd.cmd_ready_ns     = now_ns;
        init_cmd.solve_iter       = nmpc.lastSolveIterations();
        init_cmd.solve_ok         = nmpc.lastSolveSucceeded();
        for (int j = 0; j < 4; ++j) {
            init_cmd.acc_cmd[j] = u0(j);
        }
        cmd_buf.write(init_cmd);
    }

    std::cout << "Starting Multi-Rate Real-Time Scheduler (arm_rt_sched)\n"
              << "  Platform       : " << rt::platformName() << " (" << hw_cores << " logical cores)\n"
              << "  OS / Kernel    : " << rt::osKernelInfo() << "\n"
              << "  Process RT     : " << rt_guard.statusString() << "\n"
              << "  Pin Mode       : " << pin_mode
              << " (T1->core " << core_t1 << ", T2->core " << core_t2 << ", T3->core " << core_t3 << ")\n"
              << "  Timer Mode     : " << (spin_wait ? "hybrid sleep+spin" : "OS waitable/nanosleep") << "\n"
              << "  Rates          : T1=" << t1_ms << " ms (" << (1000.0 / t1_ms) << " Hz), "
              << "T2=" << t2_ms << " ms (" << (1000.0 / t2_ms) << " Hz), "
              << "T3=" << t3_ms << " ms (" << (1000.0 / t3_ms) << " Hz)\n"
              << "  Physics        : dt=" << (dt_physics * 1000.0) << " ms x " << physics_substeps
              << " substeps (" << total_t1_steps << " T1 steps over " << duration_sec << " s)\n"
              << "  NMPC           : horizon N=" << horizon << " (lookahead=" << (horizon * t2_ms)
              << " ms), max_iter=" << max_iter << ", inject_delay=" << inject_delay_ms << " ms\n"
              << "  Stress Load    : " << stress_threads << " threads"
              << (stress_threads > 0 ? (stress_shared ? " (shared control cores)" : " (system-wide)") : "") << "\n";
    if (spin_wait && pin_mode == "single") {
        std::cout << "  [Warning]      : --spin-wait with --pin-mode single can starve T2/T3 when T1 <= 2 ms; prefer --pin-mode multicore.\n";
    }
    std::cout << "\n";

    // --- 4. Synchronized Thread Launch ---
    std::atomic<bool> stop_flag{false};
    std::atomic<int> ready_count{0};
    rt::ThreadConfigResult cfg_t1, cfg_t2, cfg_t3;

    // Launch optional background CPU + LLC contention threads
    std::vector<std::thread> stress_workers;
    stress_workers.reserve(static_cast<std::size_t>(std::max(0, stress_threads)));
    for (int s = 0; s < stress_threads; ++s) {
        stress_workers.emplace_back([&, s]() {
            if (stress_shared) {
                const int target_core = (s % 2 == 0) ? core_t2 : core_t1;
                rt::configureCurrentThread(rt::PriorityLevel::Normal, target_core);
            }
            // 4 MB cache-thrashing working set per thread (hits L2/L3 + memory bus)
            constexpr std::size_t buf_elems = 512 * 1024; // 4 MB of doubles
            std::vector<double> scratch(buf_elems, 1.0001 + 0.01 * s);
            std::size_t idx = 0;
            volatile double acc = 0.0;
            while (!stop_flag.load(std::memory_order_relaxed)) {
                scratch[idx] = scratch[idx] * 1.000001 + 0.0001;
                acc += scratch[idx];
                idx = (idx + 64) & (buf_elems - 1); // 512-byte stride across cache lines
            }
            (void)acc;
        });
    }

    // Shared critical-instant start time (all 3 periodic tasks release simultaneously)
    const rt::TimePoint t_epoch = rt::Clock::now() + std::chrono::milliseconds(80);

    // --- T2: 50 Hz Outer NMPC Optimizer ---
    std::thread th_t2([&]() {
        cfg_t2 = rt::configureCurrentThread(
            use_rt_prio ? rt::PriorityLevel::Medium : rt::PriorityLevel::Normal, core_t2
        );
        rt::PeriodicSleeper sleeper;
        ready_count.fetch_add(1, std::memory_order_release);

        const auto period = period_t2;
        rt::TimePoint next_release = t_epoch;
        std::uint64_t job_idx = 0;
        std::uint64_t cmd_seq = 1;

        while (!stop_flag.load(std::memory_order_acquire)) {
            sleeper.sleepUntil(next_release, spin_wait);
            if (stop_flag.load(std::memory_order_acquire)) {
                break;
            }
            const auto t_start = rt::Clock::now();

            StateSnapshot snap{};
            if (state_buf.read(snap)) {
                const Eigen::Vector4d q_est(snap.q_est[0], snap.q_est[1], snap.q_est[2], snap.q_est[3]);
                const Eigen::Vector4d dq_est(snap.dq_est[0], snap.dq_est[1], snap.dq_est[2], snap.dq_est[3]);

                Eigen::Vector4d q_ref;
                q_ref << 0.0,
                         getConstantSpeedJointRef(snap.sim_time_s, sweep_amplitude, sweep_frequency, joint_2_offset),
                         -0.6,
                         0.0;
                const Eigen::Vector3d target_pos = kin_t2.forwardKinematics(q_ref);

                const Eigen::Vector4d u_opt = nmpc.solve(q_est, dq_est, target_pos, stiffness);
                if (inject_delay_ms > 0.0) {
                    busySpinMs(inject_delay_ms);
                }

                const auto t_ready = rt::Clock::now();
                ControlCommand cmd{};
                cmd.cmd_seq_id       = cmd_seq++;
                cmd.source_seq_id    = snap.seq_id;
                cmd.state_capture_ns = snap.capture_ns;
                cmd.cmd_ready_ns     = std::chrono::duration_cast<rt::Ns>(t_ready.time_since_epoch()).count();
                cmd.solve_iter       = nmpc.lastSolveIterations();
                cmd.solve_ok         = nmpc.lastSolveSucceeded();
                for (int j = 0; j < 4; ++j) {
                    cmd.acc_cmd[j] = u_opt(j);
                }
                cmd_buf.write(cmd);

                nmpc_iters.push_back(static_cast<double>(cmd.solve_iter));
                if (!cmd.solve_ok) {
                    nmpc_fallbacks.fetch_add(1, std::memory_order_relaxed);
                }
            }

            const auto t_end = rt::Clock::now();
            prof_t2.record(
                job_idx++,
                snap.sim_time_s,
                rt::Ms(t_start - next_release).count(),
                rt::Ms(t_end - t_start).count(),
                rt::Ms(t_end - next_release).count()
            );

            next_release += period;
            // Catch up if a severe overrun occurred (avoid burst flood)
            const auto now_after = rt::Clock::now();
            if (next_release < now_after) {
                const auto missed = (now_after - next_release) / period + 1;
                next_release += missed * period;
            }
        }
    });

    // --- T3: 10 Hz Online Spectral Fault Diagnostics ---
    std::thread th_t3([&]() {
        cfg_t3 = rt::configureCurrentThread(
            use_rt_prio ? rt::PriorityLevel::Low : rt::PriorityLevel::Normal, core_t3
        );
        rt::PeriodicSleeper sleeper;
        ready_count.fetch_add(1, std::memory_order_release);

        const auto period = period_t3;
        const std::size_t dft_window = std::max<std::size_t>(
            16, static_cast<std::size_t>(std::round(3.0 / dt_fast))
        ); // 3.0 s sliding window @ 1/dt_fast
        rt::TimePoint next_release = t_epoch;
        std::uint64_t job_idx = 0;
        double last_sim_t = 0.0;

        while (!stop_flag.load(std::memory_order_acquire)) {
            sleeper.sleepUntil(next_release, spin_wait);
            if (stop_flag.load(std::memory_order_acquire)) {
                break;
            }
            const auto t_start = rt::Clock::now();

            DiagnosticSample sample{};
            while (diag_ring.pop(sample)) {
                last_sim_t = sample.sim_time_s;
                const Eigen::Map<const Eigen::Matrix4d> M_arm(sample.M_arm);
                const Eigen::Map<const Eigen::Vector4d> acc_res(sample.acc_res);
                const Eigen::Vector4d tau_res = FaultDiagnostics::projectToTorqueResidual(M_arm, acc_res);

                diag_acc_res_500hz.push_back(acc_res);
                diag_torque_res_500hz.push_back(tau_res);
            }

            // Online sliding-window 6.0 Hz fault isolation once past 3 s warm-up
            if (diag_torque_res_500hz.size() >= dft_window && last_sim_t >= 3.0) {
                const std::size_t win_start = diag_torque_res_500hz.size() - dft_window;
                std::array<double, 4> mags{};
                const int flagged = FaultDiagnostics::isolateFaultWindow(
                    diag_torque_res_500hz, win_start, dft_window, 1.0 / dt_fast, fault_frequency, mags
                );
                ++t3_steady_checks;
                if (flagged == 1) { // Joint 2 (Shoulder)
                    ++t3_correct_isol;
                }
            }

            const auto t_end = rt::Clock::now();
            prof_t3.record(
                job_idx++,
                last_sim_t,
                rt::Ms(t_start - next_release).count(),
                rt::Ms(t_end - t_start).count(),
                rt::Ms(t_end - next_release).count()
            );

            next_release += period;
            const auto now_after = rt::Clock::now();
            if (next_release < now_after) {
                const auto missed = (now_after - next_release) / period + 1;
                next_release += missed * period;
            }
        }
    });

    // --- T1: 500 Hz Fast Inner Servo & MuJoCo Plant I/O ---
    std::thread th_t1([&]() {
        cfg_t1 = rt::configureCurrentThread(
            use_rt_prio ? rt::PriorityLevel::High : rt::PriorityLevel::Normal, core_t1
        );
        rt::PeriodicSleeper sleeper;
        ready_count.fetch_add(1, std::memory_order_release);

        const auto period = period_t1;
        rt::TimePoint next_release = t_epoch;

        Eigen::Vector4d acc_res;
        Eigen::Matrix4d M_arm;

        std::mt19937 rng(seed);
        std::normal_distribution<double> noise_pos(0.0, 0.003);
        std::normal_distribution<double> noise_vel(0.0, 0.01);

        Eigen::Vector4d u_prev = Eigen::Vector4d::Zero();
        std::uint64_t last_seen_cmd_seq = 0;
        std::uint64_t ticks_since_cmd   = 0;

        for (std::size_t step = 0; step < total_t1_steps; ++step) {
            sleeper.sleepUntil(next_release, spin_wait);
            const auto t_start = rt::Clock::now();
            const double sim_time = data->time;
            const auto capture_ns = std::chrono::duration_cast<rt::Ns>(t_start.time_since_epoch()).count();

            // 1. Sensor read with noise
            Eigen::Vector4d q_true, dq_true;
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

            // 2. Fast 500 Hz UKF state estimation
            ukf.predict(u_prev);
            const auto [q_est, dq_est] = ukf.update(z_meas);

            // 3. Publish latest state snapshot to T2 (wait-free SeqLock)
            StateSnapshot snap{};
            snap.seq_id     = step + 1;
            snap.sim_time_s = sim_time;
            snap.capture_ns = capture_ns;
            for (int j = 0; j < 4; ++j) {
                snap.q_est[j]  = q_est(j);
                snap.dq_est[j] = dq_est(j);
            }
            state_buf.write(snap);

            // 4. Read latest NMPC acceleration command from T2 (lock-free SeqLock)
            ControlCommand cmd{};
            Eigen::Vector4d acc_cmd = u_prev;
            if (cmd_buf.read(cmd)) {
                acc_cmd << cmd.acc_cmd[0], cmd.acc_cmd[1], cmd.acc_cmd[2], cmd.acc_cmd[3];
                const auto now_act_ns = std::chrono::duration_cast<rt::Ns>(rt::Clock::now().time_since_epoch()).count();
                const double age_ms = static_cast<double>(now_act_ns - cmd.state_capture_ns) * 1e-6;
                cmd_age_ms.push_back(age_ms);

                if (cmd.cmd_seq_id != last_seen_cmd_seq) {
                    last_seen_cmd_seq = cmd.cmd_seq_id;
                    e2e_fresh_latency_ms.push_back(age_ms);
                    ticks_since_cmd = 0;
                } else {
                    ++ticks_since_cmd;
                    // More than 1.2 * T2 without a fresh NMPC update => stale
                    if (ticks_since_cmd > stale_tick_limit) {
                        t1_stale_ticks.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            }
            u_prev = acc_cmd;

            // 5. Inverse Dynamics (500 Hz) + 6 Hz fault injection + MuJoCo step (2 ms)
            data->qacc[0] = acc_cmd(0);
            data->qacc[1] = acc_cmd(1);
            data->qacc[2] = 0.0;
            data->qacc[3] = acc_cmd(2);
            data->qacc[4] = acc_cmd(3);
            mj_inverse(model, data);

            Eigen::Vector4d applied_torque;
            applied_torque(0) = data->qfrc_inverse[0];
            applied_torque(1) = data->qfrc_inverse[1];
            applied_torque(2) = data->qfrc_inverse[3];
            applied_torque(3) = data->qfrc_inverse[4];

            const double torque_ripple = fault_amplitude * std::sin(2.0 * PI * fault_frequency * sim_time);
            applied_torque(1) += torque_ripple;

            for (int j = 0; j < 4; ++j) {
                data->ctrl[j] = applied_torque(j);
            }
            for (int sub = 0; sub < physics_substeps; ++sub) {
                mj_step(model, data);
            }

            // 6. Push diagnostic sample to T3 via lock-free SPSC ring buffer
            diag_t1.extractInertiaAndAccResidual(model, data, acc_cmd, acc_res, M_arm);

            DiagnosticSample dsample{};
            dsample.sim_time_s = sim_time;
            for (int j = 0; j < 4; ++j) {
                dsample.acc_res[j] = acc_res(j);
            }
            std::memcpy(dsample.M_arm, M_arm.data(), sizeof(dsample.M_arm));
            diag_ring.push(dsample);

            // 7. Decimated 50 Hz control telemetry log (compatible with plot_results.py)
            if (step % decimate_50hz == 0) {
                Eigen::Vector4d q_ref_joints;
                q_ref_joints << 0.0,
                                getConstantSpeedJointRef(sim_time, sweep_amplitude, sweep_frequency, joint_2_offset),
                                -0.6,
                                0.0;
                const Eigen::Vector3d ee_ref = kin_t1.forwardKinematics(q_ref_joints);
                const Eigen::Vector2d M_inv_terms = FaultDiagnostics::computeShoulderElbowInverseInertia(M_arm);
                const Eigen::Vector4d tau_res = FaultDiagnostics::projectToTorqueResidual(M_arm, acc_res);

                time_50hz.push_back(sim_time);
                ee_ref_50hz.push_back(ee_ref);
                ee_act_50hz.push_back(ee_actual);
                q_ref_50hz.push_back(q_ref_joints);
                q_true_50hz.push_back(q_true);
                q_est_50hz.push_back(q_est);
                dq_true_50hz.push_back(dq_true);
                dq_est_50hz.push_back(dq_est);
                q_flex_50hz.push_back(q_flex_curr);
                acc_cmd_50hz.push_back(acc_cmd);
                applied_torque_50hz.push_back(applied_torque);
                acc_res_50hz.push_back(acc_res);
                torque_res_50hz.push_back(tau_res);
                M_inv_50hz.push_back(M_inv_terms);
            }

            const auto t_end = rt::Clock::now();
            prof_t1.record(
                step,
                sim_time,
                rt::Ms(t_start - next_release).count(),
                rt::Ms(t_end - t_start).count(),
                rt::Ms(t_end - next_release).count()
            );

            next_release += period;
            const auto now_after = rt::Clock::now();
            if (next_release < now_after) {
                const auto missed = (now_after - next_release) / period + 1;
                next_release += missed * period;
            }
        }

        stop_flag.store(true, std::memory_order_release);
    });

    th_t1.join();
    th_t2.join();
    th_t3.join();
    for (auto& sw : stress_workers) {
        sw.join();
    }

    // --- 5. REAL-TIME SCHEDULING & PROFILING REPORT ---
    std::cout << "Thread RT Config:\n"
              << "  T1: prio=" << (cfg_t1.priority_applied ? "OK" : "FALLBACK")
              << ", affinity=" << (cfg_t1.affinity_applied ? "PINNED" : "UNPINNED")
              << (cfg_t1.note.empty() ? "" : (" (" + cfg_t1.note + ")")) << "\n"
              << "  T2: prio=" << (cfg_t2.priority_applied ? "OK" : "FALLBACK")
              << ", affinity=" << (cfg_t2.affinity_applied ? "PINNED" : "UNPINNED")
              << (cfg_t2.note.empty() ? "" : (" (" + cfg_t2.note + ")")) << "\n"
              << "  T3: prio=" << (cfg_t3.priority_applied ? "OK" : "FALLBACK")
              << ", affinity=" << (cfg_t3.affinity_applied ? "PINNED" : "UNPINNED")
              << (cfg_t3.note.empty() ? "" : (" (" + cfg_t3.note + ")")) << "\n";

    constexpr std::size_t skip_t1 = 25;
    constexpr std::size_t skip_t2 = 5;
    constexpr std::size_t skip_t3 = 2;

    const auto j1 = prof_t1.jitterStats(skip_t1), e1 = prof_t1.execStats(skip_t1), r1 = prof_t1.responseStats(skip_t1);
    const auto j2 = prof_t2.jitterStats(skip_t2), e2 = prof_t2.execStats(skip_t2), r2 = prof_t2.responseStats(skip_t2);
    const auto j3 = prof_t3.jitterStats(skip_t3), e3 = prof_t3.execStats(skip_t3), r3 = prof_t3.responseStats(skip_t3);

    auto printRow = [](const rt::TaskProfiler& p, const rt::DistStats& j, const rt::DistStats& e, const rt::DistStats& r) {
        std::cout << std::left << std::setw(24) << p.name()
                  << " | " << std::right << std::setw(5) << p.jobCount()
                  << " | " << std::fixed << std::setprecision(3) << std::setw(8) << j.p99_ms
                  << " | " << std::setw(8) << j.max_ms
                  << " | " << std::setw(8) << e.mean_ms
                  << " | " << std::setw(8) << e.max_ms
                  << " | " << std::setw(8) << r.p99_ms
                  << " | " << std::setw(8) << r.max_ms
                  << " | " << std::setw(6) << p.deadlineMisses() << "\n";
    };

    std::cout << "\n=== MULTI-RATE REAL-TIME PROFILING SUMMARY (ms) ===\n";
    std::cout << std::left << std::setw(24) << "Task"
              << " | " << std::right << std::setw(5) << "Jobs"
              << " | " << std::setw(8) << "Jit P99"
              << " | " << std::setw(8) << "Jit Max"
              << " | " << std::setw(8) << "ExecAvg"
              << " | " << std::setw(8) << "WCET"
              << " | " << std::setw(8) << "RespP99"
              << " | " << std::setw(8) << "WCRT"
              << " | " << std::setw(6) << "Misses\n";
    std::cout << std::string(106, '-') << "\n";
    printRow(prof_t1, j1, e1, r1);
    printRow(prof_t2, j2, e2, r2);
    printRow(prof_t3, j3, e3, r3);
    std::cout << std::string(106, '-') << "\n";

    // Theoretical Rate-Monotonic RTA vs Measured WCRT
    const auto rms = rt::computeRmsAnalysis({
        {prof_t1.name(), prof_t1.periodMs(), e1.max_ms, r1.max_ms},
        {prof_t2.name(), prof_t2.periodMs(), e2.max_ms, r2.max_ms},
        {prof_t3.name(), prof_t3.periodMs(), e3.max_ms, r3.max_ms}
    });
    rt::printRmsSummary(rms);

    // End-to-End Latency & IPC Health
    const auto e2e_stats = rt::computeDistStats(e2e_fresh_latency_ms, 5);
    const auto age_stats = rt::computeDistStats(cmd_age_ms, 25);
    const auto iter_stats = rt::computeDistStats(nmpc_iters, 5);

    std::cout << "\n=== END-TO-END LATENCY & IPC HEALTH ===\n"
              << std::fixed << std::setprecision(3)
              << "  Fresh NMPC E2E Latency : mean=" << e2e_stats.mean_ms
              << " ms, P99=" << e2e_stats.p99_ms << " ms, max=" << e2e_stats.max_ms << " ms\n"
              << "  ZOH Command Age @ T1   : mean=" << age_stats.mean_ms
              << " ms, P99=" << age_stats.p99_ms << " ms, max=" << age_stats.max_ms << " ms\n"
              << "  T1 Stale Ticks (>" << std::setprecision(1) << stale_threshold_ms << "ms) : "
              << t1_stale_ticks.load() << " / " << total_t1_steps << "\n"
              << "  OSQP Iterations        : mean=" << std::setprecision(1) << iter_stats.mean_ms
              << ", max=" << iter_stats.max_ms << " (fallbacks: " << nmpc_fallbacks.load() << ")\n"
              << "  SPSC Diag Ring Drops   : " << diag_ring.droppedCount() << "\n";

    // --- 6. CLOSED-LOOP CONTROL & FAULT DIAGNOSTICS SUMMARY ---
    double mean_ee_mm = 0.0, rmse_ee_mm = 0.0, max_ee_mm = 0.0;
    double ukf_q_mrad = 0.0, ukf_dq_rmse = 0.0, max_torque = 0.0;

    std::size_t steady_start = time_50hz.size();
    for (std::size_t i = 0; i < time_50hz.size(); ++i) {
        if (time_50hz[i] >= 3.0) {
            steady_start = i;
            break;
        }
    }
    if (ee_act_50hz.size() > steady_start + 5) {
        const std::size_t count = ee_act_50hz.size() - steady_start;
        double sum_e = 0.0, sum_e2 = 0.0, sum_q2 = 0.0, sum_dq2 = 0.0;
        for (std::size_t i = steady_start; i < ee_act_50hz.size(); ++i) {
            const double err = (ee_act_50hz[i] - ee_ref_50hz[i]).norm();
            sum_e  += err;
            sum_e2 += err * err;
            max_ee_mm = std::max(max_ee_mm, err * 1000.0);
            sum_q2  += (q_est_50hz[i]  - q_true_50hz[i]).squaredNorm();
            sum_dq2 += (dq_est_50hz[i] - dq_true_50hz[i]).squaredNorm();
            max_torque = std::max(max_torque, applied_torque_50hz[i].cwiseAbs().maxCoeff());
        }
        mean_ee_mm  = (sum_e / static_cast<double>(count)) * 1000.0;
        rmse_ee_mm  = std::sqrt(sum_e2 / static_cast<double>(count)) * 1000.0;
        ukf_q_mrad  = std::sqrt(sum_q2 / static_cast<double>(count * 4)) * 1000.0;
        ukf_dq_rmse = std::sqrt(sum_dq2 / static_cast<double>(count * 4));
    }

    // Fault isolation SNR from T3's 500 Hz torque residual history (steady-state t >= 3 s)
    double j2_torque_mag = 0.0;
    double fault_snr_db  = 0.0;
    int flagged_joint    = -1;
    const std::size_t warmup_500hz = static_cast<std::size_t>(3.0 / dt_fast);
    if (diag_torque_res_500hz.size() > warmup_500hz + 200) {
        const FrequencyDiagnosticReport diag_report = FaultDiagnostics::runFrequencyDiagnostics(
            diag_acc_res_500hz, diag_torque_res_500hz, warmup_500hz, 1.0 / dt_fast, fault_frequency
        );
        flagged_joint = diag_report.flagged_torque_joint;
        j2_torque_mag = diag_report.torque_mags[1];
        fault_snr_db  = diag_report.torque_snr_db;
    }

    const double online_isol_pct =
        (t3_steady_checks > 0) ? (100.0 * static_cast<double>(t3_correct_isol) / static_cast<double>(t3_steady_checks)) : 0.0;

    std::cout << "\n=== CLOSED-LOOP CONTROL & ONLINE FAULT ISOLATION (t >= 3.0 s) ===\n"
              << std::fixed << std::setprecision(2)
              << "  EE Tracking Mean / RMSE / Max : " << mean_ee_mm << " / " << rmse_ee_mm << " / " << max_ee_mm << " mm\n"
              << "  UKF Pos / Vel RMSE            : " << std::setprecision(3) << ukf_q_mrad << " mrad / " << ukf_dq_rmse << " rad/s\n"
              << "  Peak Applied Torque           : " << std::setprecision(2) << max_torque << " Nm (limit: 500 Nm)\n"
              << "  6 Hz Fault Isolation (Torque) : "
              << (flagged_joint >= 0 ? joint_names[flagged_joint] : "N/A")
              << " (J2=" << std::setprecision(3) << j2_torque_mag << " Nm, SNR=" << std::setprecision(1) << fault_snr_db << " dB)\n"
              << "  Online T3 Isolation Accuracy  : " << std::setprecision(1) << online_isol_pct
              << "% (" << t3_correct_isol << "/" << t3_steady_checks << " ticks)\n";

    // --- 7. Optional CSV Exports ---
    if (!csv_timing.empty()) {
        std::ofstream ofs(csv_timing);
        if (ofs) {
            ofs << "task,period_ms,job_index,sim_time_s,jitter_ms,exec_ms,response_ms,deadline_missed\n";
            ofs << std::fixed << std::setprecision(6);
            auto dumpTask = [&](const char* tag, const rt::TaskProfiler& p) {
                for (const auto& rec : p.records()) {
                    ofs << tag << ',' << p.periodMs() << ',' << rec.job_index << ','
                        << rec.sim_time_s << ',' << rec.jitter_ms << ',' << rec.exec_ms << ','
                        << rec.response_ms << ',' << (rec.deadline_missed ? 1 : 0) << '\n';
                }
            };
            dumpTask("T1_Servo", prof_t1);
            dumpTask("T2_NMPC",  prof_t2);
            dumpTask("T3_Diag",  prof_t3);
            std::cout << "\nSaved per-job timing trace to: "
                      << std::filesystem::absolute(csv_timing).string() << "\n";
        }
    }

    if (!csv_control.empty()) {
        std::ofstream ofs(csv_control);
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
            for (std::size_t i = 0; i < time_50hz.size(); ++i) {
                const double ee_err = (ee_act_50hz[i] - ee_ref_50hz[i]).norm();
                ofs << time_50hz[i];
                for (int j = 0; j < 3; ++j) ofs << ',' << ee_ref_50hz[i](j);
                for (int j = 0; j < 3; ++j) ofs << ',' << ee_act_50hz[i](j);
                ofs << ',' << ee_err;
                for (int j = 0; j < 4; ++j) ofs << ',' << q_ref_50hz[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << q_true_50hz[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << q_est_50hz[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << dq_true_50hz[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << dq_est_50hz[i](j);
                ofs << ',' << q_flex_50hz[i];
                for (int j = 0; j < 4; ++j) ofs << ',' << acc_cmd_50hz[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << applied_torque_50hz[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << acc_res_50hz[i](j);
                for (int j = 0; j < 4; ++j) ofs << ',' << torque_res_50hz[i](j);
                ofs << ',' << M_inv_50hz[i](0) << ',' << M_inv_50hz[i](1) << '\n';
            }
            std::cout << "Saved control telemetry CSV to: "
                      << std::filesystem::absolute(csv_control).string() << "\n";
        }
    }

    if (!summary_csv.empty()) {
        const bool exists = std::filesystem::exists(summary_csv);
        std::ofstream ofs(summary_csv, std::ios::app);
        if (ofs) {
            if (!exists) {
                ofs << "pin_mode,horizon,max_iter,stress_threads,stress_shared,inject_delay_ms,"
                    << "t1_jobs,t1_jit_p99_ms,t1_wcet_ms,t1_wcrt_ms,t1_misses,"
                    << "t2_jobs,t2_jit_p99_ms,t2_exec_mean_ms,t2_wcet_ms,t2_wcrt_ms,t2_misses,"
                    << "t3_wcet_ms,t3_wcrt_ms,t3_misses,"
                    << "e2e_mean_ms,e2e_p99_ms,e2e_max_ms,cmd_age_max_ms,t1_stale_ticks,"
                    << "ee_rmse_mm,ee_max_mm,max_torque_nm,ukf_q_mrad,fault_snr_db,online_isol_pct\n";
            }
            ofs << std::fixed << std::setprecision(4)
                << pin_mode << ',' << horizon << ',' << max_iter << ','
                << stress_threads << ',' << (stress_shared ? 1 : 0) << ',' << inject_delay_ms << ','
                << prof_t1.jobCount() << ',' << j1.p99_ms << ',' << e1.max_ms << ',' << r1.max_ms << ',' << prof_t1.deadlineMisses() << ','
                << prof_t2.jobCount() << ',' << j2.p99_ms << ',' << e2.mean_ms << ',' << e2.max_ms << ',' << r2.max_ms << ',' << prof_t2.deadlineMisses() << ','
                << e3.max_ms << ',' << r3.max_ms << ',' << prof_t3.deadlineMisses() << ','
                << e2e_stats.mean_ms << ',' << e2e_stats.p99_ms << ',' << e2e_stats.max_ms << ',' << age_stats.max_ms << ',' << t1_stale_ticks.load() << ','
                << rmse_ee_mm << ',' << max_ee_mm << ',' << max_torque << ',' << ukf_q_mrad << ',' << fault_snr_db << ',' << online_isol_pct << '\n';
        }
    }

    mj_deleteData(data);
    mj_deleteModel(model);
    return 0;
}

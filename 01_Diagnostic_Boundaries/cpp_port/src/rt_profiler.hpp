#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

namespace rt {

struct DistStats {
    double mean_ms = 0.0;
    double p50_ms  = 0.0;
    double p95_ms  = 0.0;
    double p99_ms  = 0.0;
    double p999_ms = 0.0;
    double max_ms  = 0.0;
};

inline DistStats computeDistStats(const std::vector<double>& samples, std::size_t skip = 0) {
    if (samples.size() <= skip) {
        return {};
    }
    std::vector<double> sorted(
        samples.begin() + static_cast<std::ptrdiff_t>(skip), samples.end()
    );
    const double sum = std::accumulate(sorted.begin(), sorted.end(), 0.0);
    std::sort(sorted.begin(), sorted.end());

    auto pct = [&](double q) -> double {
        const std::size_t idx = std::min(
            sorted.size() - 1,
            static_cast<std::size_t>(std::ceil(q * static_cast<double>(sorted.size()))) - 1
        );
        return sorted[idx];
    };

    return {
        sum / static_cast<double>(sorted.size()),
        pct(0.50),
        pct(0.95),
        pct(0.99),
        pct(0.999),
        sorted.back()
    };
}

struct JobRecord {
    std::uint64_t job_index = 0;
    double sim_time_s       = 0.0;
    double jitter_ms        = 0.0; // t_start - t_release (release latency / jitter)
    double exec_ms          = 0.0; // t_end - t_start (elapsed execution incl. preemption)
    double response_ms      = 0.0; // t_end - t_release (total response time)
    bool   deadline_missed  = false;
};

// Pre-allocated zero-allocation per-task real-time profiler
class TaskProfiler {
public:
    TaskProfiler(std::string name, double period_ms, std::size_t reserve_jobs)
        : name_(std::move(name)), period_ms_(period_ms) {
        records_.reserve(reserve_jobs);
        jitter_ms_.reserve(reserve_jobs);
        exec_ms_.reserve(reserve_jobs);
        response_ms_.reserve(reserve_jobs);
    }

    void record(std::uint64_t idx, double sim_time_s,
                double jitter_ms, double exec_ms, double response_ms) {
        const bool missed = (response_ms > period_ms_);
        if (missed) {
            ++deadline_misses_;
        }
        records_.push_back({idx, sim_time_s, jitter_ms, exec_ms, response_ms, missed});
        jitter_ms_.push_back(jitter_ms);
        exec_ms_.push_back(exec_ms);
        response_ms_.push_back(response_ms);
    }

    const std::string& name() const { return name_; }
    double periodMs() const { return period_ms_; }
    std::size_t jobCount() const { return records_.size(); }
    std::size_t deadlineMisses() const { return deadline_misses_; }
    const std::vector<JobRecord>& records() const { return records_; }

    DistStats jitterStats(std::size_t skip = 5) const { return computeDistStats(jitter_ms_, skip); }
    DistStats execStats(std::size_t skip = 5) const { return computeDistStats(exec_ms_, skip); }
    DistStats responseStats(std::size_t skip = 5) const { return computeDistStats(response_ms_, skip); }

private:
    std::string name_;
    double period_ms_ = 0.0;
    std::size_t deadline_misses_ = 0;
    std::vector<JobRecord> records_;
    std::vector<double> jitter_ms_;
    std::vector<double> exec_ms_;
    std::vector<double> response_ms_;
};

// Theoretical Rate-Monotonic Scheduling (RMS) Analysis:
//   - Liu & Layland utilization bound: U_LL(n) = n * (2^(1/n) - 1)
//   - Exact Fixed-Priority Response-Time Analysis (Joseph & Pandya 1986):
//       R_i^(m+1) = C_i + sum_{j in hp(i)} ceil(R_i^(m) / T_j) * C_j
struct RmsTaskInput {
    std::string name;
    double period_ms; // T_i (sorted ascending: highest priority first)
    double wcet_ms;   // C_i (measured worst-case execution time)
    double measured_wcrt_ms;
};

struct RmsTaskResult {
    std::string name;
    double period_ms        = 0.0;
    double wcet_ms          = 0.0;
    double utilization      = 0.0;
    double rta_wcrt_ms      = 0.0;
    double measured_wcrt_ms = 0.0;
    bool   rta_schedulable  = false;
};

struct RmsSummary {
    double total_utilization = 0.0;
    double ll_bound          = 0.0;
    bool   ll_sufficient     = false;
    bool   rta_schedulable   = true;
    std::vector<RmsTaskResult> tasks;
};

inline RmsSummary computeRmsAnalysis(const std::vector<RmsTaskInput>& tasks_sorted_by_period) {
    RmsSummary out;
    const std::size_t n = tasks_sorted_by_period.size();
    if (n == 0) {
        return out;
    }

    out.ll_bound = static_cast<double>(n) * (std::pow(2.0, 1.0 / static_cast<double>(n)) - 1.0);
    out.tasks.reserve(n);

    for (std::size_t i = 0; i < n; ++i) {
        const auto& ti = tasks_sorted_by_period[i];
        const double u_i = ti.wcet_ms / ti.period_ms;
        out.total_utilization += u_i;

        // Exact fixed-point RTA iteration assuming single-core RMS preemption by higher-priority tasks
        double R = ti.wcet_ms;
        bool converged = false;
        for (int iter = 0; iter < 1000; ++iter) {
            double interference = 0.0;
            for (std::size_t j = 0; j < i; ++j) {
                const auto& tj = tasks_sorted_by_period[j];
                interference += std::ceil(R / tj.period_ms) * tj.wcet_ms;
            }
            const double R_next = ti.wcet_ms + interference;
            if (R_next > ti.period_ms) {
                R = R_next;
                converged = false;
                break;
            }
            if (std::abs(R_next - R) < 1e-9) {
                R = R_next;
                converged = true;
                break;
            }
            R = R_next;
        }

        const bool ok = converged && (R <= ti.period_ms);
        out.rta_schedulable = out.rta_schedulable && ok;
        out.tasks.push_back({ti.name, ti.period_ms, ti.wcet_ms, u_i, R, ti.measured_wcrt_ms, ok});
    }

    out.ll_sufficient = (out.total_utilization <= out.ll_bound);
    return out;
}

inline void printRmsSummary(const RmsSummary& rms) {
    std::cout << "\n=== RATE-MONOTONIC SCHEDULABILITY ANALYSIS (Single-Core RTA Bound) ===\n";
    std::cout << std::left << std::setw(24) << "Task (RMS Priority)"
              << " | " << std::right << std::setw(8) << "T (ms)"
              << " | " << std::setw(9) << "C_wcet"
              << " | " << std::setw(7) << "Util"
              << " | " << std::setw(10) << "RTA WCRT"
              << " | " << std::setw(10) << "Meas WCRT"
              << " | " << "Status\n";
    std::cout << std::string(86, '-') << "\n";
    for (const auto& t : rms.tasks) {
        std::cout << std::left << std::setw(24) << t.name
                  << " | " << std::right << std::fixed << std::setprecision(1) << std::setw(8) << t.period_ms
                  << " | " << std::setprecision(4) << std::setw(9) << t.wcet_ms
                  << " | " << std::setprecision(2) << std::setw(6) << (t.utilization * 100.0) << "%"
                  << " | " << std::setprecision(4) << std::setw(10) << t.rta_wcrt_ms
                  << " | " << std::setprecision(4) << std::setw(10) << t.measured_wcrt_ms
                  << " | " << (t.rta_schedulable ? "PASS" : "FAIL") << "\n";
    }
    std::cout << std::string(86, '-') << "\n";
    std::cout << "Total Utilization U = " << std::fixed << std::setprecision(2)
              << (rms.total_utilization * 100.0) << "%  (Liu-Layland Bound U_LL("
              << rms.tasks.size() << ") = " << (rms.ll_bound * 100.0) << "% -> "
              << (rms.ll_sufficient ? "SUFFICIENT PASS" : "EXCEEDS LL BOUND")
              << "; Exact RTA: " << (rms.rta_schedulable ? "SCHEDULABLE" : "UNSCHEDULABLE") << ")\n";
}

} // namespace rt

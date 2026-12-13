#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mmsystem.h>
#elif defined(__linux__)
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/utsname.h>
#include <time.h>
#include <unistd.h>
#endif

namespace rt {

using Clock     = std::chrono::steady_clock;
using TimePoint = Clock::time_point;
using Ns        = std::chrono::nanoseconds;
using Us        = std::chrono::duration<double, std::micro>;
using Ms        = std::chrono::duration<double, std::milli>;

enum class PriorityLevel {
    Normal,
    Low,    // T3: 10 Hz Online Diagnostics
    Medium, // T2: 50 Hz Outer NMPC
    High    // T1: 500 Hz Fast Inner Servo & Plant I/O
};

struct ThreadConfigResult {
    bool priority_applied = false;
    bool affinity_applied = false;
    std::string note;
};

// RAII guard for process-level real-time setup:
//   - Linux:   mlockall(MCL_CURRENT | MCL_FUTURE) to avoid page-fault WCET spikes
//   - Windows: timeBeginPeriod(1) to increase OS timer resolution
class ProcessRtGuard {
public:
    ProcessRtGuard() {
#ifdef _WIN32
        timer_res_ok_ = (timeBeginPeriod(1) == TIMERR_NOERROR);
#elif defined(__linux__)
        if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
            mem_locked_ = true;
        } else {
            mem_locked_ = false;
            mlock_errno_ = errno;
        }
#endif
    }

    ~ProcessRtGuard() {
#ifdef _WIN32
        if (timer_res_ok_) {
            timeEndPeriod(1);
        }
#elif defined(__linux__)
        if (mem_locked_) {
            munlockall();
        }
#endif
    }

    ProcessRtGuard(const ProcessRtGuard&) = delete;
    ProcessRtGuard& operator=(const ProcessRtGuard&) = delete;

    bool memoryLocked() const { return mem_locked_; }
    bool highResTimerActive() const { return timer_res_ok_; }

    std::string statusString() const {
#ifdef _WIN32
        return timer_res_ok_ ? "timeBeginPeriod(1)=OK" : "timeBeginPeriod(1)=FAILED";
#elif defined(__linux__)
        if (mem_locked_) {
            return "mlockall(MCL_CURRENT|MCL_FUTURE)=LOCKED";
        }
        return std::string("mlockall=FALLBACK (") + std::strerror(mlock_errno_) +
               "; run with sudo or CAP_IPC_LOCK)";
#else
        return "N/A";
#endif
    }

private:
    bool mem_locked_   = false;
    bool timer_res_ok_ = false;
    int  mlock_errno_  = 0;
};

inline const char* platformName() {
#ifdef _WIN32
    return "Windows (Win32 Threads)";
#elif defined(__linux__)
    return "Linux (POSIX SCHED_FIFO / pthreads)";
#else
    return "Generic C++20";
#endif
}

inline std::string osKernelInfo() {
#ifdef __linux__
    utsname uts{};
    if (uname(&uts) == 0) {
        return std::string(uts.sysname) + " " + uts.release + " " + uts.machine;
    }
    return "Linux (unknown kernel)";
#elif defined(_WIN32)
    return "Windows (Win32)";
#else
    return "Unknown OS";
#endif
}

// Configure current thread's real-time priority and optional CPU core affinity.
// Pass core_id < 0 to leave CPU affinity unpinned.
inline ThreadConfigResult configureCurrentThread(PriorityLevel level, int core_id) {
    ThreadConfigResult res;

#ifdef _WIN32
    HANDLE th = GetCurrentThread();
    int win_prio = THREAD_PRIORITY_NORMAL;
    switch (level) {
        case PriorityLevel::High:   win_prio = THREAD_PRIORITY_TIME_CRITICAL; break;
        case PriorityLevel::Medium: win_prio = THREAD_PRIORITY_ABOVE_NORMAL;  break;
        case PriorityLevel::Low:    win_prio = THREAD_PRIORITY_BELOW_NORMAL;  break;
        case PriorityLevel::Normal: win_prio = THREAD_PRIORITY_NORMAL;        break;
    }
    res.priority_applied = (SetThreadPriority(th, win_prio) != 0);

    if (core_id >= 0 && core_id < static_cast<int>(sizeof(DWORD_PTR) * 8)) {
        const DWORD_PTR mask = (static_cast<DWORD_PTR>(1) << core_id);
        res.affinity_applied = (SetThreadAffinityMask(th, mask) != 0);
    }
    if (!res.priority_applied) {
        res.note = "SetThreadPriority failed";
    }
#elif defined(__linux__)
    pthread_t th = pthread_self();
    if (level != PriorityLevel::Normal) {
        sched_param sp{};
        switch (level) {
            case PriorityLevel::High:   sp.sched_priority = 80; break;
            case PriorityLevel::Medium: sp.sched_priority = 60; break;
            case PriorityLevel::Low:    sp.sched_priority = 40; break;
            case PriorityLevel::Normal: sp.sched_priority = 0;  break;
        }
        const int rc = pthread_setschedparam(th, SCHED_FIFO, &sp);
        if (rc == 0) {
            res.priority_applied = true;
            res.note = "SCHED_FIFO prio=" + std::to_string(sp.sched_priority);
        } else {
            res.priority_applied = false;
            res.note = std::string("SCHED_FIFO denied (") + std::strerror(rc) +
                       "; run with sudo or CAP_SYS_NICE); using SCHED_OTHER";
        }
    } else {
        res.priority_applied = true;
        res.note = "SCHED_OTHER";
    }

    if (core_id >= 0 && core_id < CPU_SETSIZE) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(core_id, &cpuset);
        res.affinity_applied = (pthread_setaffinity_np(th, sizeof(cpu_set_t), &cpuset) == 0);
    }
#else
    (void)level;
    (void)core_id;
    res.note = "Unsupported platform RT API";
#endif

    return res;
}

// High-resolution periodic timer sleeper (one instance per periodic thread).
//   - Linux:   clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)
//   - Windows: CreateWaitableTimerExW(CREATE_WAITABLE_TIMER_HIGH_RESOLUTION)
class PeriodicSleeper {
public:
    PeriodicSleeper() {
#ifdef _WIN32
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
        timer_handle_ = CreateWaitableTimerExW(
            nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS
        );
#endif
    }

    ~PeriodicSleeper() {
#ifdef _WIN32
        if (timer_handle_ != nullptr) {
            CloseHandle(timer_handle_);
            timer_handle_ = nullptr;
        }
#endif
    }

    PeriodicSleeper(const PeriodicSleeper&) = delete;
    PeriodicSleeper& operator=(const PeriodicSleeper&) = delete;

    void sleepUntil(TimePoint target, bool spin_wait = false) const {
        const auto now = Clock::now();
        if (target <= now) {
            return;
        }
        if (spin_wait) {
            // Hybrid sleep+spin: sleep coarsely if > 2 ms remain, then busy-spin to exact target
            constexpr auto spin_margin = std::chrono::microseconds(1500);
            if (target - now > std::chrono::microseconds(2000)) {
                sleepUntil(target - spin_margin, false);
            }
            while (Clock::now() < target) {
                // Busy-spin for sub-millisecond release precision
            }
            return;
        }
#ifdef __linux__
        const auto ns_since_epoch =
            std::chrono::duration_cast<Ns>(target.time_since_epoch()).count();
        timespec ts{};
        ts.tv_sec  = static_cast<time_t>(ns_since_epoch / 1'000'000'000LL);
        ts.tv_nsec = static_cast<long>(ns_since_epoch % 1'000'000'000LL);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
            // Resume absolute sleep if interrupted by a signal
        }
#elif defined(_WIN32)
        if (timer_handle_ != nullptr) {
            const auto remaining_ns = std::chrono::duration_cast<Ns>(target - now).count();
            // Negative relative time in 100-ns ticks
            const LONGLONG ticks_100ns = std::max<LONGLONG>(1, remaining_ns / 100);
            LARGE_INTEGER due_time{};
            due_time.QuadPart = -ticks_100ns;
            if (SetWaitableTimer(timer_handle_, &due_time, 0, nullptr, nullptr, FALSE)) {
                WaitForSingleObject(timer_handle_, INFINITE);
                return;
            }
        }
        std::this_thread::sleep_until(target);
#else
        std::this_thread::sleep_until(target);
#endif
    }

private:
#ifdef _WIN32
    HANDLE timer_handle_ = nullptr;
#endif
};

} // namespace rt

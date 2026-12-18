#pragma once

#include <atomic>
#include <chrono>
#include <optional>

namespace zjloc {

class EstimatorStartup {
public:
    using Clock = std::chrono::steady_clock;
    using Deadline = std::chrono::time_point<Clock, std::chrono::duration<double>>;
    enum class Phase { Starting, Running, StartupFault, RuntimeFault, TimedOut };
    static constexpr int kRetryStartupExitCode = 75;

    explicit EstimatorStartup(Deadline deadline) : deadline_(deadline) {}

    // Reserve the odom origin before publishing the first message. A concurrent
    // fault either prevents publication or is classified as a runtime fault.
    bool BeginOutput(Clock::time_point now) {
        auto expected = Phase::Starting;
        return now < deadline_ && phase_.compare_exchange_strong(expected, Phase::Running);
    }

    bool Fail(Clock::time_point now) {
        auto phase = phase_.load();
        while (phase == Phase::Starting || phase == Phase::Running) {
            const auto fault = phase == Phase::Running ? Phase::RuntimeFault :
                now < deadline_ ? Phase::StartupFault : Phase::TimedOut;
            if (phase_.compare_exchange_weak(phase, fault)) return true;
        }
        return false;
    }

    bool Expire(Clock::time_point now) {
        auto expected = Phase::Starting;
        return now >= deadline_ && phase_.compare_exchange_strong(expected, Phase::TimedOut);
    }

    Phase GetPhase() const { return phase_.load(); }
    bool Failed() const {
        const auto phase = GetPhase();
        return phase != Phase::Starting && phase != Phase::Running;
    }

private:
    const Deadline deadline_;
    std::atomic<Phase> phase_{Phase::Starting};
};

class StartupImuWindow {
public:
    using Clock = EstimatorStartup::Clock;

    StartupImuWindow(double duration, double max_receive_gap)
        : duration_(duration), max_receive_gap_(max_receive_gap) {}

    // The caller feeds only samples accepted by ImuQualityGate. Requiring both
    // clocks to advance prevents a backlog of old packets from opening the gate.
    bool Observe(double stamp, Clock::time_point received) {
        if (!first_receive_ || Seconds(received - last_receive_) > max_receive_gap_) {
            first_stamp_ = stamp;
            first_receive_ = received;
        }
        last_receive_ = received;
        return stamp - first_stamp_ >= duration_ && Seconds(received - *first_receive_) >= duration_;
    }

    void Reset() { first_receive_.reset(); }

private:
    static double Seconds(Clock::duration elapsed) {
        return std::chrono::duration<double>(elapsed).count();
    }

    const double duration_;
    const double max_receive_gap_;
    std::optional<Clock::time_point> first_receive_;
    Clock::time_point last_receive_{};
    double first_stamp_ = 0.0;
};

}  // namespace zjloc

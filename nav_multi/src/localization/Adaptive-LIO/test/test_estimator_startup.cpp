#include "apps/estimator_startup.h"

#include <iostream>
#include <stdexcept>

namespace {
using namespace std::chrono_literals;
using Startup = zjloc::EstimatorStartup;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void test_startup_transitions() {
    const Startup::Clock::time_point start{};
    const auto deadline = start + 10s;

    Startup failed_before_output(deadline);
    require(failed_before_output.Fail(start + 1s), "startup fault did not latch");
    require(!failed_before_output.BeginOutput(start + 2s), "startup fault leaked odometry");
    require(failed_before_output.GetPhase() == Startup::Phase::StartupFault, "startup fault lost retry eligibility");

    Startup output_before_fault(deadline);
    require(output_before_fault.BeginOutput(start + 1s), "first output reservation failed");
    require(!output_before_fault.Expire(deadline), "startup deadline stopped running odometry");
    require(output_before_fault.Fail(start + 11s), "runtime fault did not latch");
    require(output_before_fault.GetPhase() == Startup::Phase::RuntimeFault, "runtime fault allowed restart");

    Startup timed_out(deadline);
    require(!timed_out.BeginOutput(deadline), "late output bypassed the deadline");
    require(timed_out.Expire(deadline), "startup timeout did not latch");
    require(!timed_out.Fail(deadline), "startup timeout allowed a retry");
    require(timed_out.GetPhase() == Startup::Phase::TimedOut, "incorrect timeout phase");
}

void test_imu_stability_window() {
    const Startup::Clock::time_point start{};
    zjloc::StartupImuWindow window(0.1, 0.05);
    require(!window.Observe(10.0, start), "first packet opened a non-empty window");
    require(!window.Observe(10.03, start + 1ms), "buffered packet opened the stability window");
    require(!window.Observe(10.06, start + 2ms), "buffered packet opened the stability window");
    require(!window.Observe(10.09, start + 3ms), "buffered packet opened the stability window");
    require(!window.Observe(10.12, start + 4ms), "only sensor time covered the window");

    window.Reset();
    require(!window.Observe(20.0, start + 5ms), "recovered stream kept the old sensor epoch");
    require(!window.Observe(20.04, start + 45ms), "recovered stream opened too early");
    require(!window.Observe(20.08, start + 85ms), "recovered stream opened too early");
    require(window.Observe(20.12, start + 125ms), "continuous recovered stream did not open");
    require(!window.Observe(20.16, start + 250ms), "a receive-side gap did not reset the window");
}
}  // namespace

int main() {
    try {
        test_startup_transitions();
        test_imu_stability_window();
        std::cout << "PASS startup deadline, retry eligibility, and IMU stability window\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
    return 0;
}

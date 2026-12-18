// Exercises the production ROS output adapter and DDS subscriber delivery.
// Sensor-time lag is injected by feeding historical posteriors; it is not a
// wall-clock real-time performance benchmark or a LiDAR registration test.
#include "apps/imu_odom_output.h"
#include <iostream>
#include <stdexcept>
#include <chrono>
#include <vector>

namespace {
using namespace std::chrono_literals;
void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}
zjloc::LioStateUpdate posterior(double stamp, uint64_t sequence) {
    zjloc::ESKFD filter;
    auto state = filter.ExportSnapshot();
    state.nav.timestamp_ = stamp;
    state.gravity = Vec3d(0, 0, -9.81);
    return {state, sequence, stamp, Vec3d::Constant(1e-5)};
}
struct Harness {
    rclcpp::Node::SharedPtr node;
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub;
    std::unique_ptr<ImuOdomOutput> output;
    std::thread spin;
    std::mutex mutex;
    std::condition_variable cv;
    std::vector<nav_msgs::msg::Odometry> odom;
    std::vector<std::string> statuses;
    bool callback_finite = true;
    explicit Harness(const std::string& name, double tf_limit = 0.0, double fault_limit = 0.0) {
        node = std::make_shared<rclcpp::Node>(name);
        const std::string prefix = "/test_" + name;
        odom_pub = node->create_publisher<nav_msgs::msg::Odometry>(prefix + "/odom", 10000);
        path_pub = node->create_publisher<nav_msgs::msg::Path>(prefix + "/path", 1);
        status_pub = node->create_publisher<std_msgs::msg::String>(prefix + "/status", rclcpp::QoS(1).reliable().transient_local());
        odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(prefix + "/odom", 10000,
            [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
                std::lock_guard<std::mutex> lock(mutex);
                const auto& p = message->pose.pose.position;
                const auto& q = message->pose.pose.orientation;
                callback_finite &= std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)
                    && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
                for (double value : message->pose.covariance) callback_finite &= std::isfinite(value);
                for (double value : message->twist.covariance) callback_finite &= std::isfinite(value);
                odom.push_back(*message); cv.notify_all();
            });
        status_sub = node->create_subscription<std_msgs::msg::String>(prefix + "/status",
            rclcpp::QoS(100).reliable().transient_local(), [this](std_msgs::msg::String::ConstSharedPtr message) {
                std::lock_guard<std::mutex> lock(mutex); statuses.push_back(message->data); cv.notify_all();
            });
        output = std::make_unique<ImuOdomOutput>(nav_msgs::msg::Path{}, odom_pub, path_pub, node->get_clock(), nullptr, "odom", "aft_mapped");
        output->SetStatusPublisher(status_pub);
        output->SetMaxPathPoses(0);
        output->SetTfStaleLimit(tf_limit);
        output->SetFaultStaleLimit(fault_limit);
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while ((odom_pub->get_subscription_count() == 0 || status_pub->get_subscription_count() == 0)
               && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(10ms);
        require(odom_pub->get_subscription_count() > 0 && status_pub->get_subscription_count() > 0,
                "DDS subscriptions did not match");
        executor.add_node(node);
        spin = std::thread([this] { executor.spin(); });
        output->Start();
    }
    ~Harness() {
        output->Stop(); executor.cancel();
        if (spin.joinable()) spin.join();
    }
    static double stamp(const nav_msgs::msg::Odometry& value) {
        return value.header.stamp.sec + value.header.stamp.nanosec * 1e-9;
    }
    void sample(double timestamp) {
        output->OnImu(std::make_shared<zjloc::IMU>(timestamp, Vec3d::Zero(), Vec3d(0, 0, 9.81)));
    }
    void initialize() {
        // Initialize before building a backlog; initialization holes are measured
        // separately from steady-state output continuity.
        output->OnState(posterior(1, 1)); sample(1); wait_stamp(1);
    }
    void wait_stamp(double target) {
        std::unique_lock<std::mutex> lock(mutex);
        require(cv.wait_for(lock, 5s, [&] { return !odom.empty() && stamp(odom.back()) >= target - 1e-7; }),
                "timeout waiting for actual ROS odom sample " + std::to_string(target));
    }
    void wait_phase(const std::string& phase, unsigned good = 0) {
        std::unique_lock<std::mutex> lock(mutex);
        const bool observed = cv.wait_for(lock, 2s, [&] {
            return !statuses.empty() &&
                statuses.back().find("\"phase\":\"" + phase + "\"") != std::string::npos &&
                statuses.back().find("\"recovery_confirmations\":" + std::to_string(good)) != std::string::npos;
        });
        require(observed, "timeout waiting for phase " + phase + " count=" + std::to_string(good)
            + " last=" + (statuses.empty() ? "none" : statuses.back()));
    }
    void correct(double from, uint64_t sequence) {
        for (int i=1; i<=20; ++i) sample(from+i*.005);
        wait_stamp(from+.08);
        output->OnState(posterior(from+.1, sequence));
    }
    void wait_status(const std::string& state, bool input_stale = false) {
        std::unique_lock<std::mutex> lock(mutex);
        require(cv.wait_for(lock, 3s, [&] {
            return !statuses.empty() && statuses.back().find("\"state\":\"" + state + "\"") != std::string::npos
                && (!input_stale || statuses.back().find("\"input_stale\":true") != std::string::npos);
        }), "timeout waiting for ROS health state " + state);
    }
    size_t count() { std::lock_guard<std::mutex> lock(mutex); return odom.size(); }
    void check_continuity(const std::string& label) {
        std::lock_guard<std::mutex> lock(mutex);
        require(callback_finite, "nonfinite output pose/covariance");
        require(odom.size() > 100, "too few output samples");
        double maximum_gap = 0;
        for (size_t i = 0; i < odom.size(); ++i) {
            const double t = stamp(odom[i]);
            // Every publication must belong to the actual 200Hz sensor grid.
            require(std::abs((t - 1) / .005 - std::round((t - 1) / .005)) < 1e-5,
                    "output timestamp not on actual IMU grid");
            if (!i) continue;
            const double gap = t - stamp(odom[i-1]);
            require(gap > 0, "duplicate/backward publication timestamp");
            maximum_gap = std::max(maximum_gap, gap);
        }
        require(maximum_gap <= .025001, "sensor-time output gap exceeds 25ms");
        std::cout << "PASS " << label << " received=" << odom.size() << " max_sensor_gap_s=" << maximum_gap
                  << " finite=1 duplicates=0 backwards=0\n";
    }
};
void delay_case(double delay, const std::string& name) {
    Harness h(name); h.initialize();
    uint64_t sequence = 1;
    for (int block = 1; block <= 50; ++block) {
        const double end = 1 + block * .1;
        if (end - delay > 1) h.output->OnState(posterior(end - delay, ++sequence));
        for (int i = (block-1)*20 + 1; i <= block*20; ++i) h.sample(1 + i*.005);
        h.wait_stamp(end - .020001);
    }
    h.wait_status("DEGRADED");
    if (delay > 2) {
        std::unique_lock<std::mutex> lock(h.mutex);
        require(h.cv.wait_for(lock, 2s, [&] {
            return !h.statuses.empty() && h.statuses.back().find("\"history_miss\":0") == std::string::npos;
        }), "expired posterior not reported");
    }
    h.output->OnState(posterior(6, ++sequence));
    h.sample(6.005); h.sample(6.010); h.sample(6.015); h.sample(6.020);
    h.wait_stamp(6.020 - 1e-7);
    h.wait_phase("RECOVERING", 1);
    h.correct(6.020, ++sequence);
    if (delay >= 1.5) {
        h.wait_phase("RECOVERING", 2);
        h.correct(6.120, ++sequence);
    }
    h.wait_status("FRESH");
    h.check_continuity(name);
}
void burst_and_silence() {
    Harness h("burst"); h.initialize();
    for (int i = 1; i <= 800; ++i) h.sample(1 + i*.005);
    h.wait_stamp(5); h.check_continuity("burst_4_sensor_seconds");
    h.output->OnState(posterior(5, 2));
    h.wait_phase("RECOVERING", 1);
    h.correct(5, 3); h.wait_phase("RECOVERING", 2);
    h.correct(5.1, 4); h.wait_status("FRESH");
    const size_t before = h.count();
    h.wait_status("DEGRADED", true);
    require(h.count() == before, "input silence fabricated odometry");
    std::cout << "PASS silence_input_stale=1 synthetic_odom=0\n";
}
void fault_case(bool nonfinite) {
    Harness h(nonfinite ? "nan" : "gap"); h.initialize();
    for (int i = 1; i <= 20; ++i) h.sample(1 + i*.005);
    h.wait_stamp(1.1);
    if (nonfinite) {
        auto bad = std::make_shared<zjloc::IMU>(1.105, Vec3d::Zero(), Vec3d(0, 0, 9.81));
        bad->acce_.x() = std::numeric_limits<double>::quiet_NaN(); h.output->OnImu(bad);
    } else h.sample(1.18);
    h.wait_status("FAULT");
    const size_t count = h.count();
    h.sample(1.185); h.output->OnState(posterior(1.185, 2));
    std::this_thread::sleep_for(150ms);
    require(h.count() == count, "latched fault resumed output");
    std::cout << "PASS " << (nonfinite ? "nonfinite" : "80ms_gap") << " fault_status=1 post_fault_odom=0\n";
}
void rejection_recovery() {
    Harness h("rejections");
    h.initialize();
    h.wait_phase("NORMAL");
    auto reject = [&](int block, double fix) {
        for (int i=1; i<=20; ++i) h.sample(1+(block-1)*.1+i*.005);
        auto prediction = posterior(1+(block-1)*.1+20*.005, block+1);
        prediction.last_accepted_lidar_stamp = fix;
        h.output->OnState(prediction);
    };
    reject(1,1); h.wait_phase("OBS_DEGRADED");
    h.correct(1.1,3); h.wait_phase("RECOVERING",1);
    reject(3,1.1+.1); h.wait_phase("OBS_DEGRADED");
    reject(4,1.1+.1); h.wait_stamp(1.38);
    reject(5,1.1+.1); h.wait_phase("SUSPECT");
    h.correct(1.5,7); h.wait_phase("RECOVERING",1);
    h.correct(1.6,8); h.wait_phase("RECOVERING",2);
    h.correct(1.7,9); h.wait_status("FRESH");
    // Continue with fresh corrections to exercise steady state after recovery.
    for (int block=18; block<34; ++block) h.correct(block*.1, block-8);
    h.wait_stamp(3.38);
    h.wait_status("FRESH");
    h.check_continuity("rejection_recovery");
}
void optional_timeouts() {
    {
        Harness h("stale_tf", .04);
        h.initialize();
        for (int i = 1; i <= 40; ++i) h.sample(1 + i*.005);
        h.wait_status("DEGRADED");
        {
            std::lock_guard<std::mutex> lock(h.mutex);
            require(Harness::stamp(h.odom.back()) <= 1.04 + 1e-7, "odometry continued after TF cutoff");
        }
        h.output->OnState(posterior(1.2, 2));
        for (int i = 41; i <= 46; ++i) h.sample(1 + i*.005);
        h.wait_stamp(1.22);
        h.wait_phase("RECOVERING", 1);
        h.output->OnState(posterior(1.23, 3));
        h.wait_status("FRESH");
    }
    {
        Harness h("input_timeout", 0.0, .3);
        h.initialize();
        h.wait_status("FAULT");
        require(h.count() == 1, "input timeout fabricated odometry");
    }
}
}
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        delay_case(.75, "delay075"); delay_case(1.5, "delay150"); delay_case(2.5, "delay250");
        rejection_recovery(); burst_and_silence(); fault_case(false); fault_case(true); optional_timeouts();
        std::cout << "ALL ROS OUTPUT ADAPTER TESTS PASSED\n";
    } catch (const std::exception& error) { std::cerr << "FAIL " << error.what() << '\n'; result = 1; }
    rclcpp::shutdown(); return result;
}

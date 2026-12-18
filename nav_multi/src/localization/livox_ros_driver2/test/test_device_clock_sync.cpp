//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//

#include "comm/device_clock_sync.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{

void Require(bool ok, const char * msg)
{
  if (!ok) {
    throw std::runtime_error(msg);
  }
}

}  // namespace

int main()
{
  try {
    using livox_ros::DeviceClockSync;

    // 1. PTP / GPS passthrough ignores host jitter completely.
    {
      DeviceClockSync sync;
      const uint64_t dev = 1700000000123456789ULL;
      const uint64_t host = 1800000000000000000ULL;
      Require(
        sync.MapTimestamp(1, DeviceClockSync::kTypeGptpOrPtp, dev, host) == dev,
        "PTP timestamp was modified");
      Require(
        sync.MapTimestamp(1, DeviceClockSync::kTypeGps, dev, host) == dev,
        "GPS timestamp was modified");
    }

    // 2. Host scheduling jitter (0..30ms bursts) must not corrupt 5ms IMU intervals
    // or LiDAR-IMU relative timing on the same handle.
    {
      DeviceClockSync sync;
      const uint64_t host_base = 1765000000000000000ULL;
      const uint64_t dev_base = 50000000000ULL;  // 50s since sensor boot
      const uint64_t dt_ns = 5000000ULL;         // 5ms (200Hz IMU)
      const uint64_t jitter_pattern_ms[] = {0, 1, 25, 30, 18, 0, 2, 28, 12, 0};

      uint64_t prev_imu = 0;
      for (int i = 0; i < 200; ++i) {
        const uint64_t dev_imu = dev_base + static_cast<uint64_t>(i) * dt_ns;
        const uint64_t jitter_ns = jitter_pattern_ms[i % 10] * 1000000ULL;
        const uint64_t host_imu = host_base + static_cast<uint64_t>(i) * dt_ns + jitter_ns;
        const uint64_t mapped_imu =
          sync.MapTimestamp(173, DeviceClockSync::kTypeNoSync, dev_imu, host_imu);

        if (i > 0) {
          Require(mapped_imu > prev_imu, "IMU mapped timestamp went backwards");
          const int64_t diff_ns =
            static_cast<int64_t>(mapped_imu - prev_imu) - static_cast<int64_t>(dt_ns);
          // Slew is <= 500 ppm down / 100 ppm up -> < 5us error on a 5ms interval.
          Require(std::llabs(diff_ns) <= 5000LL, "Host jitter corrupted IMU interval");
        }
        prev_imu = mapped_imu;

        // Interleaved point-cloud UDP packet from the same device arriving 1ms late
        // with device timestamp 1ms earlier than the IMU sample.
        if (i > 0) {
          const uint64_t dev_cloud = dev_imu - 1000000ULL;
          const uint64_t host_cloud = host_imu + 15000000ULL;  // 15ms extra cloud delay
          const uint64_t mapped_cloud =
            sync.MapTimestamp(173, DeviceClockSync::kTypeNoSync, dev_cloud, host_cloud);
          Require(
            mapped_imu - mapped_cloud == 1000000ULL,
            "Cross-socket LiDAR-IMU relative timestamp shifted under host delay");
        }
      }
    }

    // 3. Initial positive host delay spike converges smoothly downward without backwards jump.
    {
      DeviceClockSync sync;
      const uint64_t host_base = 1765000000000000000ULL;
      const uint64_t dev_base = 10000000000ULL;
      // First packet delayed by 20ms.
      uint64_t prev = sync.MapTimestamp(
        173, DeviceClockSync::kTypeNoSync, dev_base, host_base + 20000000ULL);
      uint64_t last = prev;
      for (int i = 1; i <= 10000; ++i) {
        const uint64_t dev = dev_base + static_cast<uint64_t>(i) * 5000000ULL;
        const uint64_t host = host_base + static_cast<uint64_t>(i) * 5000000ULL;
        last = sync.MapTimestamp(173, DeviceClockSync::kTypeNoSync, dev, host);
        Require(last > prev, "Downward slew broke monotonicity");
        prev = last;
      }
      const uint64_t expected_host = host_base + 10000ULL * 5000000ULL;
      const int64_t residual_ns =
        static_cast<int64_t>(last) - static_cast<int64_t>(expected_host);
      Require(std::llabs(residual_ns) < 100000LL, "Initial host spike did not converge");
    }

    // 4. Independent handles maintain independent offsets; genuine reboot re-anchors cleanly.
    {
      DeviceClockSync sync;
      const uint64_t host_t = 1765000000000000000ULL;
      const uint64_t a0 = sync.MapTimestamp(173, DeviceClockSync::kTypeNoSync, 1000000000ULL, host_t);
      const uint64_t b0 = sync.MapTimestamp(160, DeviceClockSync::kTypeNoSync, 90000000000ULL, host_t);
      Require(a0 == host_t && b0 == host_t, "Independent handles collided");

      // Reboot sensor 173: device clock drops back to 10ms while host advances 2s.
      const uint64_t a_reboot = sync.MapTimestamp(
        173, DeviceClockSync::kTypeNoSync, 10000000ULL, host_t + 2000000000ULL);
      Require(a_reboot == host_t + 2000000000ULL, "Device reboot did not re-anchor offset");
      // Sensor 160 offset remains unaffected.
      const uint64_t b1 = sync.MapTimestamp(
        160, DeviceClockSync::kTypeNoSync, 90005000000ULL, host_t + 5000000ULL);
      Require(b1 - b0 == 5000000ULL, "Reboot on handle 173 affected handle 160");
    }

    // 5. Dual-MID360 (173 + 160) with different boot times and asymmetric initial host delay
    // converge smoothly onto the same host clock without breaking monotonicity.
    {
      DeviceClockSync sync;
      const uint64_t host_base = 1765000000000000000ULL;
      const uint64_t dev_173_base = 15000000000ULL;
      const uint64_t dev_160_base = 82000000000ULL;
      // 173 starts cleanly; 160 first packet suffers a 10ms startup burst delay.
      uint64_t prev_173 = sync.MapTimestamp(
        173, DeviceClockSync::kTypeNoSync, dev_173_base, host_base);
      uint64_t prev_160 = sync.MapTimestamp(
        160, DeviceClockSync::kTypeNoSync, dev_160_base, host_base + 10000000ULL);
      for (int i = 1; i <= 2500; ++i) {
        const uint64_t elapsed = static_cast<uint64_t>(i) * 5000000ULL;  // 12.5s total
        const uint64_t t_173 = sync.MapTimestamp(
          173, DeviceClockSync::kTypeNoSync, dev_173_base + elapsed, host_base + elapsed);
        const uint64_t t_160 = sync.MapTimestamp(
          160, DeviceClockSync::kTypeNoSync, dev_160_base + elapsed, host_base + elapsed);
        Require(t_173 > prev_173 && t_160 > prev_160, "Dual-LiDAR slew broke monotonicity");
        prev_173 = t_173;
        prev_160 = t_160;
      }
      const int64_t inter_lidar_skew_ns =
        static_cast<int64_t>(prev_160) - static_cast<int64_t>(prev_173);
      Require(std::llabs(inter_lidar_skew_ns) < 100000LL,
              "Dual-MID360 handles failed to converge onto common host clock");
    }

    std::cout << "PASS DeviceClockSync: PTP passthrough, jitter immunity, cross-socket sync, slew convergence, multi-handle reboot, dual-MID360 alignment\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
  }
}

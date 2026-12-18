//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#ifndef LIVOX_DRIVER_DEVICE_CLOCK_SYNC_H_
#define LIVOX_DRIVER_DEVICE_CLOCK_SYNC_H_

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <mutex>

namespace livox_ros
{

// Maps per-device Livox hardware nanosecond timestamps onto the host epoch when
// external PTP/GPS synchronization is absent. Sharing one offset per device
// handle between IMU and point-cloud UDP streams preserves hardware crystal
// intervals and LiDAR-IMU relative timing under host CPU scheduling jitter.
class DeviceClockSync
{
public:
  static constexpr uint8_t kTypeNoSync = 0;
  static constexpr uint8_t kTypeGptpOrPtp = 1;
  static constexpr uint8_t kTypeGps = 2;

  struct Options
  {
    // Re-anchor offset if the hardware clock jumps backward or forward by >= 1s
    // (e.g. sensor reboot or prolonged link interruption).
    uint64_t reset_threshold_ns = 1000000000ULL;
    // Asymmetric bounded slew to shed initial positive queueing latency and
    // align multiple NoSync LiDARs onto the minimum host-latency envelope while
    // keeping inter-packet dt distortion <= 0.1% (<= 5us on 5ms IMU intervals).
    // Downward slew (measured_offset < offset): at most dt / 1000 (1000 ppm).
    // Upward slew (measured_offset > offset): at most dt / 10000 (100 ppm).
    uint64_t max_down_slew_divisor = 1000ULL;
    uint64_t max_up_slew_divisor = 10000ULL;
  };

  DeviceClockSync() : options_() {}
  explicit DeviceClockSync(const Options & options) : options_(options) {}

  uint64_t MapTimestamp(
    uint32_t handle, uint8_t timestamp_type, uint64_t device_stamp_ns, uint64_t host_now_ns)
  {
    if (timestamp_type == kTypeGptpOrPtp || timestamp_type == kTypeGps) {
      return device_stamp_ns;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    DeviceState & state = states_[handle];
    const int64_t measured_offset_ns =
      static_cast<int64_t>(host_now_ns) - static_cast<int64_t>(device_stamp_ns);

    if (!state.initialized) {
      state.initialized = true;
      state.offset_ns = measured_offset_ns;
      state.max_device_ns = device_stamp_ns;
    } else if (device_stamp_ns >= state.max_device_ns) {
      const uint64_t dt_dev = device_stamp_ns - state.max_device_ns;
      if (dt_dev >= options_.reset_threshold_ns) {
        state.offset_ns = measured_offset_ns;
      } else if (dt_dev > 0) {
        const int64_t err = measured_offset_ns - state.offset_ns;
        if (err < 0 && options_.max_down_slew_divisor > 0) {
          const int64_t max_step = static_cast<int64_t>(dt_dev / options_.max_down_slew_divisor);
          const int64_t step = std::min<int64_t>(-err, max_step);
          state.offset_ns -= step;
        } else if (err > 0 && options_.max_up_slew_divisor > 0) {
          const int64_t max_step = static_cast<int64_t>(dt_dev / options_.max_up_slew_divisor);
          const int64_t step = std::min<int64_t>(err, max_step);
          state.offset_ns += step;
        }
      }
      state.max_device_ns = device_stamp_ns;
    } else {
      const uint64_t backward = state.max_device_ns - device_stamp_ns;
      const uint64_t offset_jump =
        static_cast<uint64_t>(std::llabs(measured_offset_ns - state.offset_ns));
      if (backward >= options_.reset_threshold_ns || offset_jump >= options_.reset_threshold_ns) {
        state.offset_ns = measured_offset_ns;
        state.max_device_ns = device_stamp_ns;
      }
      // Small backward delta (< reset_threshold_ns) without large host-offset jump
      // is expected when IMU and point-cloud UDP sockets interleave slightly out of
      // order; reuse the current per-device offset without resetting or slewing.
    }

    const int64_t mapped = static_cast<int64_t>(device_stamp_ns) + state.offset_ns;
    return mapped > 0 ? static_cast<uint64_t>(mapped) : 0ULL;
  }

  void Reset()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    states_.clear();
  }

private:
  struct DeviceState
  {
    bool initialized = false;
    int64_t offset_ns = 0;
    uint64_t max_device_ns = 0;
  };

  Options options_;
  std::mutex mutex_;
  std::map<uint32_t, DeviceState> states_;
};

}  // namespace livox_ros

#endif  // LIVOX_DRIVER_DEVICE_CLOCK_SYNC_H_

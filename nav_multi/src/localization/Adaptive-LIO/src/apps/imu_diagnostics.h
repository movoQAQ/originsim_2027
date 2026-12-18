#pragma once

#include "tools/imu.h"

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

namespace zjloc {

struct ImuDiagnosticSample {
    double raw_stamp = std::numeric_limits<double>::quiet_NaN();
    double last_raw_stamp = std::numeric_limits<double>::quiet_NaN();
    double last_accepted_stamp = std::numeric_limits<double>::quiet_NaN();
    double receive_dt_ms = std::numeric_limits<double>::quiet_NaN();
    std::uint64_t consecutive_drops = 0;
    std::uint16_t reasons = 0;
    std::uint8_t valid_mask = 0;
    std::uint8_t saturation_mask = 0;
    std::uint8_t held_mask = 0;

    void RecordQuality(const ImuQuality& quality) {
        reasons = quality.reasons;
        valid_mask = quality.valid_mask;
        saturation_mask = quality.saturation_mask;
        held_mask = quality.held_mask;
    }

    bool IsTimeFault() const { return (reasons & ImuQuality::TimeFault) != 0; }

    const char* Type() const {
        if (IsTimeFault())
            return raw_stamp < last_accepted_stamp ? "BACKWARD_JUMP" : "FORWARD_GAP";
        if (reasons & ImuQuality::Stale)
            return raw_stamp == last_accepted_stamp ? "DUPLICATE_STAMP" : "STALE_STAMP";
        if (reasons & ImuQuality::NonFinite)
            return std::isfinite(raw_stamp) ? "NONFINITE_VALUE" : "NONFINITE_STAMP";
        if (reasons & ImuQuality::Saturated) return "SATURATION";
        return "NONE";
    }

    std::string Format(double max_gap_seconds) const {
        std::ostringstream out;
        const auto field = [&](const char* name, double value) {
            out << ' ' << name << '=';
            if (std::isfinite(value)) out << value;
            else out << "n/a";
        };
        out << "type=" << Type() << std::fixed << std::setprecision(9);
        field("raw_stamp", raw_stamp);
        field("last_raw_stamp", last_raw_stamp);
        field("last_accepted_stamp", last_accepted_stamp);

        out << std::setprecision(3);
        const double accepted_dt = raw_stamp - last_accepted_stamp;
        field("raw_dt_ms", (raw_stamp - last_raw_stamp) * 1000.0);
        field("accepted_dt_ms", accepted_dt * 1000.0);
        field("receive_dt_ms", receive_dt_ms);
        field("max_gap_ms", max_gap_seconds * 1000.0);
        if (IsTimeFault()) {
            // Mirror the gate's existing one-second rollback check for display only.
            const double limit = accepted_dt < 0.0 ? 1.0 : max_gap_seconds;
            field("threshold_ms", limit * 1000.0);
            field("excess_ms", (std::abs(accepted_dt) - limit) * 1000.0);
        }
        out << " consecutive_drops=" << consecutive_drops
            << " reason=" << reasons
            << " valid_mask=" << int(valid_mask)
            << " saturation_mask=" << int(saturation_mask)
            << " held_mask=" << int(held_mask);
        return out.str();
    }
};

}  // namespace zjloc

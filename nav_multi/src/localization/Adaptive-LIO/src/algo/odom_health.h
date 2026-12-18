#pragma once
#include <cstdint>
#include <cmath>
#include <limits>

namespace zjloc {
// Output-worker owned. Never feeds back into registration, ESKF or TF.
class OdomHealth {
public:
    enum class Phase { Initializing, Normal, ObsDegraded, Suspect, Recovering, Fault };
    Phase phase() const { return phase_; }
    unsigned confirmations() const { return good_; }
    const char* name() const {
        switch (phase_) {
            case Phase::Initializing: return "INITIALIZING";
            case Phase::Normal: return "NORMAL";
            case Phase::ObsDegraded: return "OBS_DEGRADED";
            case Phase::Suspect: return "SUSPECT";
            case Phase::Recovering: return "RECOVERING";
            case Phase::Fault: return "FAULT";
        }
        return "FAULT";
    }
    const char* state() const {
        if (phase_ == Phase::Fault) return "FAULT";
        if (phase_ == Phase::Initializing) return "UNINITIALIZED";
        return phase_ == Phase::Normal ? "FRESH" : "DEGRADED";
    }

    // sequence and stamps are from the last posterior actually replayed, never
    // from a queued update. Prediction-only frames advance anchor but not fix.
    void update(bool fault, bool valid, bool degraded, bool prolonged,
                uint64_t sequence, double anchor, double fix) {
        if (fault || phase_ == Phase::Fault) {
            phase_ = Phase::Fault;
            good_ = 0;
            return;
        }
        if (!valid) return;
        const bool changed = sequence > sequence_;
        const bool skipped = changed && sequence_ && sequence != sequence_ + 1;
        const bool accepted = changed && fix > fix_ && std::abs(anchor - fix) <= 1e-9;
        if (changed) {
            sequence_ = sequence;
            fix_ = fix;
        }
        if (degraded || prolonged || (changed && !accepted)) {
            good_ = 0;
            if (changed && !accepted && rejects_ < kSuspectAfter) ++rejects_;
            if (accepted) rejects_ = 0;
            suspect_ = suspect_ || prolonged || rejects_ >= kSuspectAfter;
            phase_ = suspect_ ? Phase::Suspect : Phase::ObsDegraded;
            return;
        }
        if (!accepted) return;
        rejects_ = 0;
        if (phase_ == Phase::Initializing || phase_ == Phase::Normal) {
            phase_ = Phase::Normal;
            return;
        }
        if (skipped) good_ = 0;
        if (++good_ < (suspect_ ? 3u : 2u)) {
            phase_ = Phase::Recovering;
            return;
        }
        good_ = 0;
        suspect_ = false;
        phase_ = Phase::Normal;
    }
private:
    static constexpr unsigned kSuspectAfter = 3;
    Phase phase_ = Phase::Initializing;
    unsigned rejects_ = 0, good_ = 0;
    bool suspect_ = false;
    uint64_t sequence_ = 0;
    double fix_ = -std::numeric_limits<double>::infinity();
};
} // namespace zjloc

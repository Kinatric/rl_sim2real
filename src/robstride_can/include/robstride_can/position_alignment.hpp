// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robstride {
// A startup coordinate translation, NOT per-sample wrapping or mechanical zeroing.
// raw = calibrated_motor_position + turns * 2*pi. Immutable after selection.
class PositionAlignment {
public:
    static constexpr double turn = 6.283185307179586476925286766559;
    static PositionAlignment select(double raw, double offset, double direction,
                                    double ratio, double lower, double upper,
                                    double tolerance = 0) {
        if (!std::isfinite(raw) || !std::isfinite(offset) ||
            (direction != 1 && direction != -1) || !std::isfinite(ratio) || ratio <= 0 ||
            !std::isfinite(lower) || !std::isfinite(upper) || lower >= upper ||
            !std::isfinite(tolerance) || tolerance < 0)
            throw std::runtime_error("Invalid startup alignment input");
        const double a = offset + direction * ratio * (lower - tolerance);
        const double b = offset + direction * ratio * (upper + tolerance);
        const double lo = std::min(a, b), hi = std::max(a, b);
        if (!std::isfinite(lo) || !std::isfinite(hi) || hi - lo >= turn)
            throw std::runtime_error("Ambiguous startup alignment: motor window must be less than one turn");
        // Tiny arithmetic tolerance only; the configured feedback tolerance is separate.
        const double first = std::ceil((raw - hi) / turn - 1e-12);
        const double last = std::floor((raw - lo) / turn + 1e-12);
        if (!std::isfinite(first) || !std::isfinite(last) || first != last ||
            first < std::numeric_limits<int>::min() || first > std::numeric_limits<int>::max())
            throw std::runtime_error("No unique startup turn inside joint feedback bounds");
        PositionAlignment result;
        result.turns_ = static_cast<int>(first);
        result.ready_ = true;
        return result;
    }
    bool ready() const { return ready_; }
    int turns() const { check(); return turns_; }
    double shift() const { return turns() * turn; }
    double to_calibration(double raw) const { return raw - shift(); }
    double to_motor(double calibrated) const { return calibrated + shift(); }
private:
    void check() const {
        if (!ready_) throw std::runtime_error("Startup turn alignment is not ready");
    }
    int turns_ = 0;
    bool ready_ = false;
};
}  // namespace robstride

#pragma once
#include "d2/core.hpp"
#include "robstride_can/position_alignment.hpp"

namespace d2 {
// Backend-only mapping: callers keep calibrated joint/motor coordinates, while
// feedback and wire targets share the same startup translation. No YAML mutation.
class StartupPosition {
public:
    void initialize(const Mapping& m, double mech_pos, double feedback_pos) {
        if (ready()) throw std::runtime_error("Startup alignment already selected: " + m.name);
        const auto mech = select(m, mech_pos);
        const auto feedback = select(m, feedback_pos);
        if (std::abs(m.joint_position(mech.to_calibration(mech_pos)) -
                     m.joint_position(feedback.to_calibration(feedback_pos))) > .01)
            throw std::runtime_error("mechPos/Type2 startup angle mismatch: " + m.name);
        // Type2 has its own finite wire range. Do not wrap/clamp outbound targets.
        for (double q : {m.hard_lower-m.feedback_tolerance, m.hard_upper+m.feedback_tolerance}) {
            const double wire = feedback.to_motor(m.motor_position(q));
            if (!std::isfinite(wire) || std::abs(wire) > robstride::P_MAX)
                throw std::runtime_error("Aligned joint window exceeds RS06 wire range: " + m.name);
        }
        alignment_ = feedback;
    }
    bool ready() const { return alignment_.ready(); }
    int turns() const { return alignment_.turns(); }
    double joint_position(const Mapping& m, double raw_feedback) const {
        return m.joint_position(alignment_.to_calibration(raw_feedback));
    }
    double wire_position(double calibrated_motor_target) const {
        const double value = alignment_.to_motor(calibrated_motor_target);
        if (!std::isfinite(value) || std::abs(value) > robstride::P_MAX)
            throw std::runtime_error("Aligned target exceeds RS06 wire range");
        return value;
    }
private:
    static robstride::PositionAlignment select(const Mapping& m, double raw) {
        if(!m.check_transition_feedback_limits) {
            // Without a feedback-angle gate, use the representation nearest
            // the calibrated interval centre. Type17/Type2 still cross-check.
            const double turn=robstride::PositionAlignment::turn;
            const double centre=m.motor_position((m.hard_lower+m.hard_upper)/2);
            const double q=m.joint_position(raw-std::round((raw-centre)/turn)*turn);
            return robstride::PositionAlignment::select(raw,m.offset,m.direction,m.ratio,q-.1,q+.1);
        }
        return robstride::PositionAlignment::select(raw,m.offset,m.direction,m.ratio,
                                                    m.hard_lower,m.hard_upper,m.feedback_tolerance);
    }
    robstride::PositionAlignment alignment_;
};
}  // namespace d2

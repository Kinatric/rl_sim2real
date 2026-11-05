#pragma once
// Kinematic commissioning only. No motor enable or motion commands.
#include <robstride_can/protocol.hpp>
#include <robstride_can/position_alignment.hpp>
#include <yaml-cpp/yaml.h>
#include <mujoco/mujoco.h>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace d2_mapping {
constexpr double stale_seconds = 0.2;
inline const std::array<std::string, 12>& names() {
    static const std::array<std::string, 12> value{
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};
    return value;
}
struct Joint {
    std::string name, bus;
    int id = 0, direction = 1;
    double offset = 0, ratio = 1;
    bool calibrated = false;
    double lower = std::numeric_limits<double>::quiet_NaN();
    double upper = std::numeric_limits<double>::quiet_NaN();
    double feedback_tolerance = 0;
    double position(double raw) const { return direction * (raw - offset) / ratio; }
};
enum class LimitStatus { unavailable, in_range, in_tolerance, outside };
inline LimitStatus limit_status(const Joint& joint, double q) {
    if (!std::isfinite(q) || !std::isfinite(joint.lower) || !std::isfinite(joint.upper))
        return LimitStatus::unavailable;
    if (q >= joint.lower && q <= joint.upper) return LimitStatus::in_range;
    if (q >= joint.lower - joint.feedback_tolerance && q <= joint.upper + joint.feedback_tolerance)
        return LimitStatus::in_tolerance;
    return LimitStatus::outside;
}
inline const char* limit_label(const Joint& joint, double q) {
    switch (limit_status(joint, q)) {
    case LimitStatus::in_range: return "";
    case LimitStatus::in_tolerance: return " LIMIT_TOLERANCE";
    case LimitStatus::outside: return " OUT_OF_URDF_LIMIT";
    default: return "";
    }
}
inline std::vector<Joint> read_config(const std::string& path) {
    const auto cfg = YAML::LoadFile(path);
    const auto entries = cfg["joints"];
    if (!entries.IsSequence() || entries.size() != 12)
        throw std::runtime_error("Mapping configuration must contain 12 joints");
    std::set<std::pair<std::string, int>> endpoints;
    std::vector<Joint> result;
    for (size_t i = 0; i < 12; ++i) {
        const auto e = entries[i];
        Joint j{e["name"].as<std::string>(), e["bus"].as<std::string>(),
                e["can_id"].as<int>(), e["direction"].as<int>(),
                e["offset_rad"].as<double>(), e["external_ratio"].as<double>(),
                e["calibrated"].as<bool>()};
        j.feedback_tolerance = e["feedback_tolerance_rad"].as<double>(0);
        if (j.name != names()[i] || (j.bus != "can1" && j.bus != "can2" &&
            j.bus != "can3" && j.bus != "can0") || j.id < 1 || j.id > 127 ||
            (j.direction != 1 && j.direction != -1) || !std::isfinite(j.offset) ||
            !std::isfinite(j.ratio) || j.ratio <= 0 ||
            !std::isfinite(j.feedback_tolerance) || j.feedback_tolerance < 0 || j.feedback_tolerance > .01 ||
            !endpoints.emplace(j.bus, j.id).second)
            throw std::runtime_error("Invalid/duplicate D2 mapping at " + j.name);
        result.push_back(j);
    }
    return result;
}
// Enforced at the final socket write boundary, not only at the call sites.
inline bool allowed_tx(const robstride::Frame& f, int motor) {
    if (!f.extended || f.remote || f.error || f.size != 8 || motor < 1 || motor > 127)
        return false;
    const std::array<uint8_t, 8> zero{};
    auto read = zero; read[0] = 0x19; read[1] = 0x70;
    return (f.id == ((4u << 24) | unsigned(motor)) && f.data == zero) ||
           (f.id == ((17u << 24) | unsigned(motor)) && f.data == read);
}
struct Sample {
    double raw = std::numeric_limits<double>::quiet_NaN();
    double q = std::numeric_limits<double>::quiet_NaN();
    double stamp = -1, stop_stamp = -1;
    bool stopped = false, fault = false, read_error = false;
    robstride::PositionAlignment alignment;
    std::string alignment_error;
    unsigned turn_updates = 0;
    bool fresh(double now) const {
        return stopped && !fault && !read_error && stamp >= 0 &&
               now >= stamp && now - stamp <= stale_seconds && now - stop_stamp <= 1.5;
    }
};
inline void receive(const std::vector<Joint>& joints, std::vector<Sample>& samples,
                    const std::string& bus, const robstride::Frame& f, double now,
                    bool realign_turn_jumps = false) {
    const auto msg = robstride::decode(f);
    if (msg.host != 0) return;
    for (size_t i = 0; i < joints.size(); ++i) {
        if (joints[i].bus != bus || joints[i].id != msg.motor) continue;
        auto& s = samples[i];
        if (msg.kind == robstride::Kind::feedback) {
            s.stopped = msg.mode == 0;
            s.fault = msg.flags != 0;
            s.stop_stamp = now;
        } else if (msg.kind == robstride::Kind::fault) {
            s.fault = true;
        } else if (msg.kind == robstride::Kind::parameter && msg.index == 0x7019) {
            const double raw = robstride::bits_float(msg.bits);
            const bool was_fresh = s.fresh(now);
            const double previous_raw = s.raw;
            s.read_error = msg.parameter_error || !std::isfinite(raw) || !std::isfinite(joints[i].position(raw));
            if (s.stopped && !s.fault && !s.read_error && now - s.stop_stamp <= 1.5) {
                s.raw = raw;
                try {
                    const auto& j = joints[i];
                    if (!s.alignment.ready())
                        s.alignment = robstride::PositionAlignment::select(raw,j.offset,j.direction,j.ratio,
                                                                           j.lower,j.upper,j.feedback_tolerance);
                    else if (realign_turn_jumps && was_fresh) {
                        // Display-only recovery from a discontinuous encoder turn
                        // change. Continuous physical revolutions remain visible.
                        const double delta = raw - previous_raw;
                        const double residual = std::remainder(delta, robstride::PositionAlignment::turn);
                        if (std::abs(delta-residual) >= robstride::PositionAlignment::turn/2 &&
                            std::abs(residual) <= .25) {
                            try {
                                const auto candidate = robstride::PositionAlignment::select(raw,j.offset,
                                    j.direction,j.ratio,j.lower,j.upper,j.feedback_tolerance);
                                const double q = j.position(candidate.to_calibration(raw));
                                if (std::abs(q-s.q) <= .25/j.ratio) {
                                    s.alignment = candidate;
                                    ++s.turn_updates;
                                }
                            } catch (const std::exception&) {
                                // No valid equivalent pose: retain the measured
                                // angle and the genuine out-of-range diagnostic.
                            }
                        }
                    }
                    s.q = j.position(s.alignment.to_calibration(raw)); s.stamp = now;
                    s.alignment_error.clear();
                } catch (const std::exception& e) {
                    s.read_error = true; s.alignment_error = e.what();
                }
            }
        }
        return;
    }
}
inline bool normalize(std::array<double, 4>& q) {
    double n = 0;
    for (double v : q) { if (!std::isfinite(v)) return false; n += v * v; }
    if (!std::isfinite(n) || n < 1e-12) return false;
    n = std::sqrt(n); for (double& v : q) v /= n;
    return true;
}
struct ModelMap {
    int base;
    std::array<int, 12> qpos{}, joint{};
    // A viewer owns one model/data pair. Retain pose independently of MuJoCo
    // UI reset/drag edits, so stale measurements really hold the last pose.
    mutable std::array<double, 12> last_q{};
    mutable bool has_pose = false;
    explicit ModelMap(const mjModel* model) {
        const int root = mj_name2id(model, mjOBJ_JOINT, "base_free");
        if (root < 0 || model->jnt_type[root] != mjJNT_FREE || model->nq != 19)
            throw std::runtime_error("D2 model must have base_free and 12 hinge joints");
        base = model->jnt_qposadr[root];
        for (size_t i = 0; i < 12; ++i) {
            joint[i] = mj_name2id(model, mjOBJ_JOINT, names()[i].c_str());
            if (joint[i] < 0 || model->jnt_type[joint[i]] != mjJNT_HINGE)
                throw std::runtime_error("Missing D2 hinge: " + names()[i]);
            qpos[i] = model->jnt_qposadr[joint[i]];
        }
    }
    void set_limits(const mjModel* model, std::vector<Joint>& joints) const {
        for (size_t i = 0; i < 12; ++i) {
            auto& j = joints.at(i);
            if (!model->jnt_limited[joint[i]])
                throw std::runtime_error("Startup alignment requires limited joint: " + j.name);
            j.lower = model->jnt_range[2 * joint[i]];
            j.upper = model->jnt_range[2 * joint[i] + 1];
            // Also validate uniqueness/configuration in the offline --check-model path.
            robstride::PositionAlignment::select(j.offset+j.direction*j.ratio*(j.lower+j.upper)/2,
                j.offset,j.direction,j.ratio,j.lower,j.upper,j.feedback_tolerance);
        }
    }
    void apply(const mjModel* m, mjData* d, const std::vector<Sample>& samples,
               const std::array<double, 4>& quat, double now) const {
        d->qpos[base] = 0; d->qpos[base + 1] = 0; d->qpos[base + 2] = 0.4;
        for (int k = 0; k < 4; ++k) d->qpos[base + 3 + k] = quat[k];
        for (size_t i = 0; i < 12; ++i) {
            if (!has_pose) last_q[i] = d->qpos[qpos[i]];
            if (samples[i].fresh(now)) last_q[i] = samples[i].q;
            d->qpos[qpos[i]] = last_q[i];
        }
        has_pose = true;
        mju_zero(d->qvel, m->nv);
        mj_forward(m, d); // Deliberately never mj_step: playback cannot move the robot.
    }
};
} // namespace d2_mapping

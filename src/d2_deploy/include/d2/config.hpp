#pragma once

#include "d2/core.hpp"
#include "d2/battery_guard.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <filesystem>
#include <set>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace d2 {

// D2 host stop ceiling selected on 2026-09-29 for all twelve RS06 motors.
// This is below the manual 260713 default firmware overtemperature of 145 C.
inline constexpr double D2_MAX_TEMPERATURE_C = 120.0;

struct Config {
    BatterySettings battery;
    std::filesystem::path file;
    std::filesystem::path policy_contract;
    std::array<Mapping, N> joints{};
    std::string imu_port;
    // Selected by the entry point, never by an RL YAML override.
    bool imu_required = true;
    std::array<double, 3> mount{};
    // Sensor gyro convention correction, applied before the common mount rotation.
    std::array<double, 3> gyro_sign{1.0, 1.0, 1.0};
    int baud = 2'000'000;
    uint8_t host = 0;
    bool simulation = false, commissioned = false, imu_calibrated = false;
    bool commissioning_test = false;
    bool diagnostic_only = false;
    // Calf feedback checks for the dedicated 31500 profile, including startup
    // and standing. All older entries retain true.
    bool check_calf_feedback_limits = true, check_body_tilt = true;
    bool watchdog_verified = false;
    bool require_model_qualification = true, require_joystick = true;
    int motor_cpu = 4, policy_cpu = 5, motor_priority = 60;
    int can_rx_cpu = 6, can_rx_priority = 70, imu_cpu = 7, imu_priority = 65;
    int command_hz = 200;
    int64_t motor_period_ns() const { return 1'000'000'000LL/command_hz; }
    double active_torque_limit_nm = 36.0, transition_torque_limit_nm = 8.0;
    double temperature_limit_c = D2_MAX_TEMPERATURE_C, tilt_limit_rad = .7853981633974483;
    int tilt_duration_ms = 100, action_timeout_ms = 60;
    std::vector<std::string> incomplete_fields;

    static Config load(const std::filesystem::path& path, bool stand_only=false, bool commissioning_test=false, bool rl31500=false, bool diagnostic_only=false, bool stand_imu=false) {
        Config config;
        if(commissioning_test&&!stand_only&&!rl31500) throw std::runtime_error("Test mode is restricted to the no-policy stand entry");
        config.imu_required=!stand_only||stand_imu;
        config.commissioning_test=commissioning_test;
        config.diagnostic_only=diagnostic_only;
        config.file = std::filesystem::absolute(path);
        const auto yaml = YAML::LoadFile(config.file.string());
        const auto profile=yaml["control_profile"] ? yaml["control_profile"].as<std::string>() : "policy";
        if(profile!=(rl31500?"rl31500":(stand_only?"stand_only":"policy")))
            throw std::runtime_error("D2 configuration belongs to a different control profile");
        if (yaml["schema_version"].as<int>() != 2) {
            throw std::runtime_error("Unsupported D2 hardware schema");
        }
        config.simulation = yaml["simulation"].as<bool>();
        config.battery.enabled=!config.simulation;
        if(const auto b=yaml["battery_protection"]) {
            config.battery.enabled=b["enabled"].as<bool>(!config.simulation);
            config.battery.topic=b["topic"].as<std::string>("/battery/state");
            config.battery.stop_percentage=b["stop_percentage"].as<double>(.05);
            config.battery.start_percentage=b["start_percentage"].as<double>(.08);
            config.battery.confirm_samples=b["confirm_samples"].as<unsigned>(2);
            config.battery.stale_seconds=b["stale_seconds"].as<double>(3);
            config.battery.startup_seconds=b["startup_seconds"].as<double>(5);
            config.battery.lie_timeout_seconds=b["lie_timeout_seconds"].as<double>(12);
            config.battery.joint_error_rad=b["joint_error_rad"].as<double>(.15);
            config.battery.joint_speed_rad_s=b["joint_speed_rad_s"].as<double>(.5);
            config.battery.settle_seconds=b["settle_seconds"].as<double>(.2);
            config.battery.settle_timeout_seconds=b["settle_timeout_seconds"].as<double>(2);
        }
        config.battery.validate();
        config.commissioned = yaml["commissioned"].as<bool>();
        auto resolve=[&](const YAML::Node& value) {
            auto candidate=std::filesystem::path(value.as<std::string>());
            return candidate.is_absolute()?candidate:(config.file.parent_path()/candidate);
        };
        config.policy_contract=resolve(yaml["policy_contract"]);
        config.require_model_qualification=yaml["require_model_qualification"].as<bool>();
        const int host = yaml["host_can_id"].as<int>();
        const auto safety=yaml["safety"];
        if(rl31500) {
            config.check_calf_feedback_limits=safety["check_calf_feedback_limits"] ? safety["check_calf_feedback_limits"].as<bool>() : true;
            config.check_body_tilt=safety["check_body_tilt"] ? safety["check_body_tilt"].as<bool>() : true;
        }
        config.active_torque_limit_nm=safety["active_torque_limit_nm"].as<double>();
        config.transition_torque_limit_nm=safety["transition_torque_limit_nm"].as<double>();
        config.temperature_limit_c=safety["temperature_limit_c"].as<double>();
        if(!std::isfinite(config.temperature_limit_c)||config.temperature_limit_c<=0.0||
           config.temperature_limit_c>D2_MAX_TEMPERATURE_C)
            throw std::runtime_error("D2 temperature_limit_c must be finite and in (0, 120] C");
        if(config.imu_required) {
            config.tilt_limit_rad=safety["tilt_limit_rad"].as<double>();
            config.tilt_duration_ms=safety["tilt_duration_ms"].as<int>();
        }
        config.action_timeout_ms=safety["action_timeout_ms"].as<int>();
        config.watchdog_verified=safety["watchdog_verified"].as<bool>();
        // Legacy overload_state_* YAML keys are ignored for compatibility.
        // No persistent overload file is read or written.
        const auto rt=yaml["real_time"];
        config.motor_cpu=rt["motor_cpu"].as<int>();
        config.policy_cpu=rt["policy_cpu"].as<int>();
        config.motor_priority=rt["motor_priority"].as<int>();
        config.can_rx_cpu=rt["can_rx_cpu"].as<int>(6);
        config.can_rx_priority=rt["can_rx_priority"].as<int>(70);
        if(config.imu_required) {
            config.imu_cpu=rt["imu_cpu"].as<int>(7);
            config.imu_priority=rt["imu_priority"].as<int>(65);
        }
        config.command_hz=yaml["command_hz"].as<int>();
        if (host < 0 || host > 255 || yaml["bitrate"].as<int>() != 1'000'000 ||
            (config.command_hz != 200 && config.command_hz != 500) ||
            config.active_torque_limit_nm!=36.0 ||
            (!stand_only && !rl31500 && config.transition_torque_limit_nm!=8.0) ||
            !std::isfinite(config.transition_torque_limit_nm)||config.transition_torque_limit_nm<=0||config.transition_torque_limit_nm>36||
            (config.imu_required && (config.tilt_limit_rad<=0.0||config.tilt_limit_rad>1.5707963267948966||config.tilt_duration_ms<=0))||
            config.action_timeout_ms<40||config.action_timeout_ms>1000||
            config.motor_priority<1||config.motor_priority>99||config.motor_cpu<0||config.policy_cpu<0||
            config.motor_cpu==config.policy_cpu ||
            config.can_rx_cpu<0||config.can_rx_priority<1||config.can_rx_priority>99||
            config.can_rx_cpu==config.motor_cpu||config.can_rx_cpu==config.policy_cpu||
            (config.imu_required && (config.imu_cpu<0||config.imu_priority<1||config.imu_priority>99||
             config.imu_cpu==config.motor_cpu||config.imu_cpu==config.policy_cpu||config.imu_cpu==config.can_rx_cpu))) {
            throw std::runtime_error("Invalid D2 1Mbps/200-or-500Hz safety profile");
        }
        config.host = static_cast<uint8_t>(host);
        config.require_joystick=yaml["input"]["require_joystick"].as<bool>();
        if(config.imu_required) {
            config.imu_port = yaml["imu"]["device"].as<std::string>();
            config.baud = yaml["imu"]["baud"].as<int>();
            config.imu_calibrated=yaml["imu"]["calibrated"].as<bool>();
            if(const auto signs=yaml["imu"]["gyro_sign"]) {
                if(!signs.IsSequence()||signs.size()!=3)
                    throw std::runtime_error("IMU gyro_sign must contain three values (+1 or -1)");
                for(std::size_t i=0;i<3;++i) {
                    config.gyro_sign[i]=signs[i].as<double>();
                    if(config.gyro_sign[i]!=1.0&&config.gyro_sign[i]!=-1.0)
                        throw std::runtime_error("IMU gyro_sign values must be +1 or -1");
                }
            }
            if (yaml["imu"]["mount_rpy"].size() != 3) {
                throw std::runtime_error("IMU rotation must contain three values");
            }
            for (std::size_t i = 0; i < 3; ++i) {
                config.mount[i] = yaml["imu"]["mount_rpy"][i].as<double>();
                if (!std::isfinite(config.mount[i])) {
                    throw std::runtime_error("IMU rotation must be finite");
                }
            }
        }
        if (yaml["joints"].size() != N) {
            throw std::runtime_error("Exactly twelve D2 joints are required");
        }

        std::set<std::string> buses;
        std::set<std::pair<std::string, int>> addresses;
        static constexpr std::array<double,N> training_soft_lower{
            -.945,-1.317,-2.626,-.945,-1.317,-2.626,
            -.945,-.267,-2.626,-.945,-.267,-2.626};
        static constexpr std::array<double,N> training_soft_upper{
            .945,3.237,-.934,.945,3.237,-.934,
            .945,4.287,-.934,.945,4.287,-.934};
        for (std::size_t i = 0; i < N; ++i) {
            const auto node = yaml["joints"][i];
            auto& mapping = config.joints[i];
            mapping.name = node["name"].as<std::string>();
            mapping.bus = node["bus"].as<std::string>();
            std::string missing;
            for (const auto* field : {"can_id", "firmware", "direction",
                                      "offset_rad", "external_ratio", "hard_lower_rad",
                                      "hard_upper_rad", "soft_lower_rad", "soft_upper_rad",
                                      "max_velocity_rad_s", "watchdog_verified"}) {
                if (!node[field] || node[field].IsNull()) {
                    config.incomplete_fields.push_back(mapping.name+"."+field);
                    if (!missing.empty()) missing += ", ";
                    missing += field;
                }
            }
            if (!missing.empty()) {
                if (!config.simulation && !config.commissioned) {
                    const int id=node["can_id"]&&!node["can_id"].IsNull()?node["can_id"].as<int>():-1;
                    if(mapping.name!=JOINT_NAMES[i]||mapping.bus.empty()||mapping.bus.size()>15||
                       mapping.bus.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_")!=std::string::npos||
                       id!=int(i%3)+1||node["external_ratio"].as<double>()!=1.0||
                       !addresses.insert({mapping.bus,id}).second||
                       (i%3!=0&&mapping.bus!=config.joints[i-i%3].bus))
                        throw std::runtime_error("Invalid draft D2 CAN topology for "+mapping.name);
                    mapping.id=static_cast<uint8_t>(id);
                    // Retain measured direction/offsets even in a draft with
                    // missing firmware or mechanical limits. Never invent them.
                    if(node["direction"]&&!node["direction"].IsNull()) mapping.direction=node["direction"].as<double>();
                    if(node["offset_rad"]&&!node["offset_rad"].IsNull()) mapping.offset=node["offset_rad"].as<double>();
                    if((mapping.direction!=1&&mapping.direction!=-1)||!std::isfinite(mapping.offset))
                        throw std::runtime_error("Invalid draft joint calibration");
                    buses.insert(mapping.bus);
                    continue;
                }
                throw std::runtime_error("D2 mapping incomplete for " + mapping.name +
                                         ": " + missing +
                                         ". Complete physical calibration before hardware startup.");
            }
            const int id = node["can_id"].as<int>();
            mapping.firmware = node["firmware"].as<std::string>();
            mapping.direction = node["direction"].as<double>();
            mapping.offset = node["offset_rad"].as<double>();
            mapping.ratio = node["external_ratio"].as<double>();
            mapping.hard_lower = node["hard_lower_rad"].as<double>();
            mapping.hard_upper = node["hard_upper_rad"].as<double>();
            mapping.soft_lower = node["soft_lower_rad"].as<double>();
            mapping.soft_upper = node["soft_upper_rad"].as<double>();
            mapping.max_velocity = node["max_velocity_rad_s"].as<double>();
            mapping.feedback_tolerance = node["feedback_tolerance_rad"] ? node["feedback_tolerance_rad"].as<double>() : 0.0;
            mapping.check_transition_feedback_limits = config.check_calf_feedback_limits || i%3!=2;
            const double max_feedback_tolerance = i%3==2 ? .06 : .01;
            if(!std::isfinite(mapping.feedback_tolerance)||mapping.feedback_tolerance<0||
               mapping.feedback_tolerance>max_feedback_tolerance||
               (mapping.feedback_tolerance>0&&((!stand_only&&!rl31500)||(!commissioning_test&&!diagnostic_only))))
                throw std::runtime_error("Feedback tolerance requires a stand/RL test or diagnostic profile; maximum "+
                                         std::to_string(max_feedback_tolerance)+" rad: "+mapping.name);
            if (mapping.name != JOINT_NAMES[i] || id < 1 || id > 3 ||
                (mapping.direction != 1.0 && mapping.direction != -1.0) ||
                !std::isfinite(mapping.offset) || !std::isfinite(mapping.ratio) ||
                mapping.ratio != 1.0 ||
                !std::isfinite(mapping.hard_lower) || !std::isfinite(mapping.hard_upper) ||
                !std::isfinite(mapping.soft_lower) || !std::isfinite(mapping.soft_upper) ||
                mapping.hard_lower>=mapping.soft_lower||mapping.soft_lower>=mapping.soft_upper||
                mapping.soft_upper>=mapping.hard_upper||!std::isfinite(mapping.max_velocity) ||
                (!stand_only && !rl31500 && (mapping.soft_lower<training_soft_lower[i]-1e-12||
                mapping.soft_upper>training_soft_upper[i]+1e-12))||
                mapping.max_velocity <= 0.0 || mapping.max_velocity * mapping.ratio > robstride::V_MAX ||
                std::abs(mapping.motor_position(mapping.hard_lower)) > robstride::P_MAX ||
                std::abs(mapping.motor_position(mapping.hard_upper)) > robstride::P_MAX ||
                (!config.simulation&&!config.commissioning_test&&!diagnostic_only&&!node["watchdog_verified"].as<bool>())) {
                throw std::runtime_error("Invalid or uncommissioned D2 mapping: " + mapping.name);
            }
            if (mapping.bus.empty() || mapping.bus.size() > 15 ||
                mapping.bus.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") !=
                    std::string::npos) {
                throw std::runtime_error("Invalid CAN interface name");
            }
            if(diagnostic_only&&!config.simulation&&!config.commissioning_test&&!node["watchdog_verified"].as<bool>())
                config.incomplete_fields.push_back(mapping.name+".watchdog_verified");
            mapping.id = static_cast<uint8_t>(id);
            if (!addresses.insert({mapping.bus, id}).second) {
                throw std::runtime_error("Duplicate D2 CAN address");
            }
            buses.insert(mapping.bus);
            if (i % 3 != 0 && mapping.bus != config.joints[i - i % 3].bus) {
                throw std::runtime_error("Each D2 leg must share one CAN bus");
            }
        }
        if (buses.size() != 4) throw std::runtime_error("Four independent leg buses are required");
        return config;
    }

    void qualify_motion() const {
        if(diagnostic_only) throw std::runtime_error("Diagnostic configuration cannot start hardware motion");
        if(!incomplete_fields.empty())
            throw std::runtime_error("D2 hardware configuration incomplete: "+incomplete_fields.front());
        if (!simulation && !commissioning_test && (!commissioned || (imu_required && !imu_calibrated) || !watchdog_verified)) {
            throw std::runtime_error(imu_required ? "D2 hardware mapping, IMU, or watchdog is not commissioned"
                                                : "D2 hardware mapping or watchdog is not commissioned");
        }
    }
};

}  // namespace d2

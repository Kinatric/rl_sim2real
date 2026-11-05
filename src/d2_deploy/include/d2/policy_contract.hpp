#pragma once

#include "d2/core.hpp"
#include "d2/integrity.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>

namespace d2 {

struct PolicyContract {
    std::filesystem::path path;
    std::string sha256;
    std::array<double,3> command_limits{};

    static PolicyContract load(const std::filesystem::path& input) {
        PolicyContract result;
        result.path=std::filesystem::absolute(input);
        result.sha256=sha256_file(result.path);
        const auto root=YAML::LoadFile(result.path.string());
        if(root["schema_version"].as<int>()!=1 ||
           root["task_id"].as<std::string>()!="RobotLab-D2-v0" ||
           root["observation"]["single_frame_dimension"].as<int>()!=45 ||
           root["observation"]["history_length"].as<int>()!=10 ||
           root["observation"]["flattened_dimension"].as<int>()!=450 ||
           root["observation"]["layout"].as<std::string>()!="term_major_oldest_first" ||
           root["action"]["dimension"].as<int>()!=12 ||
           root["control"]["policy_hz"].as<int>()!=50 ||
           root["control"]["motor_hz"].as<int>()!=200) {
            throw std::runtime_error("Unsupported D2 policy contract");
        }
        const auto joints=root["joint_order"];
        const auto defaults=root["action"]["default_q"];
        const auto limits=root["command_limits"];
        const auto terms=root["observation"]["terms"];
        if(joints.size()!=N||defaults.size()!=N||limits.size()!=3)
            throw std::runtime_error("Invalid D2 policy contract dimensions");
        const std::array<std::string,6> expected_terms{
            "ang_vel","projected_gravity","velocity_command",
            "joint_pos","joint_vel","last_action"};
        if(terms.size()!=expected_terms.size())
            throw std::runtime_error("Invalid D2 observation term list");
        for(std::size_t i=0;i<expected_terms.size();++i)
            if(terms[i].as<std::string>()!=expected_terms[i])
                throw std::runtime_error("D2 observation ordering differs");
        const auto scales=root["observation"]["scales"];
        const std::array<std::pair<const char*,double>,6> expected_scales{{
            {"ang_vel",.25},{"projected_gravity",1.0},{"velocity_command",1.0},
            {"joint_pos",1.0},{"joint_vel",.05},{"last_action",1.0}}};
        for(const auto& expected:expected_scales)
            if(std::abs(scales[expected.first].as<double>()-expected.second)>1e-12)
                throw std::runtime_error("D2 observation scaling differs");
        for(std::size_t i=0;i<N;++i) {
            if(joints[i].as<std::string>()!=JOINT_NAMES[i] ||
               std::abs(defaults[i].as<double>()-DEFAULT_JOINT_Q[i])>1e-12)
                throw std::runtime_error("D2 policy contract joint interface differs");
        }
        if(std::abs(root["action"]["scale"].as<double>()-.25)>1e-12 ||
           std::abs(root["control"]["kp"].as<double>()-25.0)>1e-12 ||
           std::abs(root["control"]["kd"].as<double>()-.5)>1e-12 ||
           std::abs(root["control"]["dq_des"].as<double>())>1e-12 ||
           std::abs(root["control"]["tau_ff"].as<double>())>1e-12 ||
           root["control"]["motor_pd"].as<bool>()!=true) {
            throw std::runtime_error("D2 policy control contract differs");
        }
        for(std::size_t i=0;i<3;++i) {
            result.command_limits[i]=limits[i].as<double>();
            if(!std::isfinite(result.command_limits[i])||result.command_limits[i]<=0.0)
                throw std::runtime_error("Invalid D2 command limit");
        }
        const std::array<double,3> expected{.5,.5,1.0};
        if(result.command_limits!=expected)
            throw std::runtime_error("D2 command limits differ from the frozen training profile");
        if(root["motor_contract"]["model"].as<std::string>()!="RobStride_06"||
           root["motor_contract"]["source_sha256"].as<std::string>()!=
             "1b53b058c6b65dde4ef6e055c4bc73847a9bcb66a9879404e5a746634ab93e52")
            throw std::runtime_error("D2 motor contract differs");
        return result;
    }
};

} // namespace d2

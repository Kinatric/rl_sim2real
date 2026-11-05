#pragma once
#include "d2_sim_fsm.hpp"
#include <deque>
#include <mujoco/mujoco.h>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <vector>

namespace d2_sim {
struct TargetDelay {
    std::deque<Pose> queue;
    int steps=4;
    void clear(const Pose& q) { queue.assign(steps+1,q); }
    Pose push(const Pose& q) {
        if(queue.empty())clear(q);
        queue.push_back(q);
        while(queue.size()>size_t(steps+1))queue.pop_front();
        return queue.front();
    }
};
struct MotorModel {
    double armature{}, friction{}, speed_guard{};
    std::vector<std::pair<double,double>> curve;
    explicit MotorModel(const std::filesystem::path& path) {
        auto y=YAML::LoadFile(path.string());
        if(y["model"].as<std::string>()!="RobStride_06" || y["quantity"].as<int>()!=12)
            throw std::runtime_error("Expected 12 RobStride_06 motors");
        armature=y["mechanical"]["output_equivalent_inertia_kg_m2"].as<double>();
        friction=y["mechanical"]["output_joint_friction_nm"].as<double>();
        speed_guard=y["recommended_limit_layers"]["explicit_actuator_model"]["solver_guard_velocity_limit_rad_s"].as<double>();
        if(!std::isfinite(armature)||armature<0||!std::isfinite(friction)||friction<0||!std::isfinite(speed_guard)||speed_guard<=0)
            throw std::runtime_error("Invalid motor inertia/friction/speed guard");
        for(auto point:y["peak_torque_speed_envelope_rad_s"]){
            if(point.size()!=2)throw std::runtime_error("Invalid torque-speed point");
            double speed=point[0].as<double>(), torque=point[1].as<double>();
            if(!std::isfinite(speed)||!std::isfinite(torque)||speed<0||torque<0||torque>36||
               (!curve.empty()&&(speed<=curve.back().first||torque>curve.back().second)))
                throw std::runtime_error("Invalid torque-speed envelope");
            curve.emplace_back(speed,torque);
        }
        if(curve.size()<2||curve.front().first!=0||curve.back().second!=0)
            throw std::runtime_error("Incomplete torque-speed envelope");
    }
    double envelope(double velocity) const {
        double speed=std::abs(velocity);
        if(!std::isfinite(speed))throw std::runtime_error("Non-finite motor velocity");
        if(speed>=curve.back().first)return 0;
        for(size_t i=1;i<curve.size();++i)if(speed<=curve[i].first){
            auto [x0,y0]=curve[i-1];auto [x1,y1]=curve[i];
            return y0+(y1-y0)*(speed-x0)/(x1-x0);
        }
        return 0;
    }
};
struct BaseKinematics {std::array<mjtNum,6> velocity{};std::array<mjtNum,3> gravity{};};
inline BaseKinematics base_kinematics(const mjModel* m,const mjData* d,int base) {
    BaseKinematics result;
    // XBODY is the robot frame; BODY is its principal-inertia frame.
    mj_objectVelocity(m,d,mjOBJ_XBODY,base,result.velocity.data(),1);
    for(int i=0;i<3;++i)result.gravity[i]=-d->xmat[9*base+6+i];
    return result;
}
} // namespace d2_sim

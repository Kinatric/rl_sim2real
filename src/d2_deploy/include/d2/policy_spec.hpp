#pragma once
#include "d2/policy_types.hpp"
#include "d2/integrity.hpp"
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <string>
#include <vector>
#include <cmath>

namespace d2 {
struct PolicySpec {
    PolicyKind kind=PolicyKind::history450;
    std::filesystem::path model;
    std::string expected_sha256,interface_sha256,contract_version="legacy_history450";
    PolicyAction reference{.1,.8,-1.5,-.1,.8,-1.5,.1,1.,-1.5,-.1,1.,-1.5};
    PolicyAction lower{},upper{};
    double period=.02,kp=25.,kd=.5,action_scale=.25;
    int warmup_steps=10;
    bool recurrent()const{return kind==PolicyKind::lstm45_v4;}
    const char* name()const{return recurrent()?"lstm45_v4":"history450";}

    static void require(bool ok,const std::string& why){if(!ok)throw std::runtime_error("Policy contract: "+why);}
    static void number(const YAML::Node& n,double expected,const char* name){
        const auto value=n.as<double>();require(std::isfinite(value)&&std::abs(value-expected)<1e-10,name);
    }
    static std::string digest(const YAML::Node& n){
        const auto s=n.as<std::string>();
        require(s.size()==64&&s.find_first_not_of("0123456789abcdef")==std::string::npos,"invalid SHA256");return s;
    }
    static std::filesystem::path member(const std::filesystem::path& bundle,const YAML::Node& n){
        const auto p=std::filesystem::path(n.as<std::string>());
        require(!p.empty()&&!p.has_parent_path()&&p!="."&&p!="..","bundle member must be a filename");
        const auto root=std::filesystem::canonical(bundle),file=std::filesystem::canonical(bundle/p);
        require(file.parent_path()==root,"bundle member escapes bundle");return file;
    }
    static void shape(const YAML::Node& n,const std::vector<std::string>& expected){
        require(n.IsSequence()&&n.size()==expected.size(),"interface shape rank");
        for(size_t i=0;i<expected.size();++i)require(n[i].as<std::string>()==expected[i],"interface shape");
    }

    static PolicySpec load(const std::filesystem::path& bundle,const std::string& legacy_sha={}) {
        PolicySpec s;
        s.model=std::filesystem::absolute(bundle/"policy.onnx");
        s.expected_sha256=legacy_sha;
        const auto manifest=bundle/"policy.json";
        if(!std::filesystem::exists(manifest)&&!std::filesystem::is_symlink(manifest))return s;
        const auto m=YAML::LoadFile(manifest.string());
        require(m["schema_version"].as<int>()==1,"manifest version");
        require(m["kind"].as<std::string>()=="lstm45_v4","unsupported adapter");
        s.kind=PolicyKind::lstm45_v4;s.model=member(bundle,m["model_file"]);
        s.expected_sha256=digest(m["model_sha256"]);s.interface_sha256=digest(m["interface_sha256"]);
        const auto file=member(bundle,m["interface_file"]);
        std::ifstream stream(file,std::ios::binary);std::string bytes((std::istreambuf_iterator<char>(stream)),{});
        require(!stream.bad()&&!bytes.empty(),"cannot read interface");
        require(sha256_text(bytes)==s.interface_sha256,"interface SHA256 mismatch");
        const auto description=YAML::Load(bytes),c=description["contract"];
        require(c["schema_version"].as<int>()==1,"contract schema");
        s.contract_version=c["contract_version"].as<std::string>();
        require(s.contract_version=="d2_flat_sar_pose_native_v4","unsupported v4 contract");
        require(c["robot"].as<std::string>()=="d2"&&c["base_body_name"].as<std::string>()=="base"&&
            c["quaternion_order"].as<std::string>()=="wxyz","robot/frame convention");
        const auto joints=c["joint_order"];require(joints.size()==12,"joint count");
        const char* legs[]{"FL","FR","RL","RR"};const char* axes[]{"hip","thigh","calf"};
        for(size_t i=0;i<12;++i)require(joints[i].as<std::string>()==std::string(legs[i/3])+"_"+axes[i%3]+"_joint","joint order");
        const auto obs=c["observation"];
        require(obs["size"].as<int>()==45&&obs["history_length"].as<int>()==1&&obs["frame"].as<std::string>()=="body","observation layout");
        const char* terms[]{"base_angular_velocity","projected_gravity","velocity_command","joint_position_minus_default","joint_velocity","last_action"};
        const int sizes[]{3,3,3,12,12,12};const double scales[]{.25,1,1,1,.05,1};
        require(obs["blocks"].size()==6,"observation blocks");
        for(size_t i=0;i<6;++i){const auto t=obs["blocks"][i];require(t["name"].as<std::string>()==terms[i]&&t["size"].as<int>()==sizes[i],"observation order");number(t["scale"],scales[i],"observation scale");}
        const char* commands[]{"vx_mps","vy_mps","yaw_rate_radps"};
        require(obs["velocity_command_order"].size()==3,"command axes");
        for(size_t i=0;i<3;++i)require(obs["velocity_command_order"][i].as<std::string>()==commands[i],"command order");
        const auto action=c["action"];
        require(action["size"].as<int>()==12&&action["type"].as<std::string>()=="joint_position_offset","action type");
        require(action["clip_actions"].IsNull(),"unexpected global action clip");
        number(action["scale_rad"],.25,"action scale");number(action["target_margin_inside_urdf_rad"],.02,"target margin");
        require(action["default_joint_position_rad"].size()==12&&action["lower"].size()==12&&action["upper"].size()==12,"action vectors");
        const PolicyAction low{-4.52,-9.4,-4.8,-3.72,-9.4,-4.8,-4.52,-6,-4.8,-3.72,-6,-4.8};
        const PolicyAction high{3.72,10.68,2.56,4.52,10.68,2.56,3.72,14.08,2.56,4.52,14.08,2.56};
        for(size_t i=0;i<12;++i){number(action["default_joint_position_rad"][i],s.reference[i],"reference angle");number(action["lower"][i],low[i],"action lower");number(action["upper"][i],high[i],"action upper");}
        s.lower=low;s.upper=high;
        const auto control=c["control"];
        number(control["policy_dt_s"],s.period,"policy period");number(control["physics_dt_s"],.005,"physics period");
        require(control["decimation"].as<int>()==4,"decimation");number(control["kp_nm_per_rad"],s.kp,"Kp");number(control["kd_nm_s_per_rad"],s.kd,"Kd");
        number(c["asset"]["total_mass_kg"],16.1086,"robot mass");
        number(c["actuator"]["armature_kg_m2"],.012,"armature");number(c["actuator"]["coulomb_friction_nm"],.01,"friction");
        const auto physics=c["simulation"];
        require(physics["mujoco_mode"].as<std::string>()=="native"&&!physics["external_velocity_brake"].as<bool>(),"v4 requires native physics");
        number(physics["body_max_angular_velocity_rad_s"],100,"body angular limit");number(physics["body_max_linear_velocity_m_s"],100,"body linear limit");
        shape(description["inputs"]["observation"],{"batch","45"});shape(description["outputs"]["action"],{"batch","12"});
        for(const char* key:{"h","c"})shape(description["inputs"][key],{"1","batch","128"});
        for(const char* key:{"h_next","c_next"})shape(description["outputs"][key],{"1","batch","128"});
        require(description["inputs"].size()==3&&description["outputs"].size()==3,"interface ports");
        return s;
    }
};
} // namespace d2

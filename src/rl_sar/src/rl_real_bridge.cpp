// SPDX-License-Identifier: Apache-2.0
// Dispatch only: exec preserves one PID, stdin and the native cleanup path.
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>
void help() {
    std::cout<<"rl_real_bridge --robot d2 --mode rl|stand [native D2 options]\n"
      <<"  --check-config: configuration/model only; opens no CAN/IMU\n"
      <<"  --simulate: software backend only (not physics simulation)\n"
      <<"  --simulate-rt: requires --simulate; configured thread scheduling/mlock, no CAN/IMU\n"
      <<"  --test: supervised REAL hardware; can enable motors\n"
      <<"Examples:\n"
      <<"  rl_real_bridge --robot d2 --mode rl --test --check-config\n"
      <<"  rl_real_bridge --robot d2 --mode stand --simulate --duration-s 2\n"
      <<"D2W is an interface extension point, not an installed robot backend.\n";
}
int main(int argc,char** argv) {try {
    if(argc==1){help();return 0;}
    std::string robot,mode;std::vector<std::string> options;
    for(int i=1;i<argc;++i) {
        const std::string arg=argv[i];
        if(arg=="--help"||arg=="-h"){help();return 0;}
        if(arg=="--robot"||arg=="--mode") {
            if(++i>=argc)throw std::invalid_argument("Missing value for "+arg);
            auto& destination=arg=="--robot"?robot:mode;
            if(!destination.empty())throw std::invalid_argument("Duplicate "+arg);
            destination=argv[i];
        }else options.push_back(arg);
    }
    if(robot!="d2")throw std::invalid_argument("Unsupported robot '"+robot+"'; only d2 is installed, d2w is not implemented");
    if(mode!="rl"&&mode!="stand")throw std::invalid_argument("Explicit --mode rl or --mode stand is required");
    const auto has=[&](const std::string& value){return std::find(options.begin(),options.end(),value)!=options.end();};
    const bool simulate=has("--simulate"),test=has("--test");
    if(simulate&&test)throw std::invalid_argument("--simulate and --test cannot be combined");
    if(has("--simulate-rt")&&!simulate)throw std::invalid_argument("--simulate-rt requires --simulate");
    const auto prefix=std::filesystem::path(ament_index_cpp::get_package_prefix("d2_deploy"));
    const auto share=std::filesystem::path(ament_index_cpp::get_package_share_directory("d2_deploy"));
    const auto executable=prefix/"lib/d2_deploy"/(mode=="rl"?"rl_real_d2":"rl_real_d2_stand");
    const std::string config=mode=="rl"?(simulate?"rl31500_simulation.yaml":"hardware_rl31500.yaml"):
        (simulate?"stand_simulation.yaml":(test?"hardware_stand_test.yaml":"hardware_stand.yaml"));
    std::vector<std::string> command{executable.string()};
    const auto default_option=[&](const std::string& name,const std::filesystem::path& path){if(!has(name)){command.push_back(name);command.push_back(path.string());}};
    default_option("--config",share/"config"/config);
    default_option("--motion-config",share/"config/d2_motion_v1.yaml");
    default_option("--mapping-config",share/"config/d2_mapping.yaml");
    if(mode=="rl")default_option("--policy-bundle",share/"policy/d2_active");
    command.insert(command.end(),options.begin(),options.end());
    std::vector<char*> arguments;arguments.reserve(command.size()+1);
    for(auto& argument:command) arguments.push_back(argument.data());
    arguments.push_back(nullptr);
    execv(executable.c_str(),arguments.data());
    throw std::runtime_error("exec "+executable.string()+": "+std::strerror(errno));
}catch(const std::exception& e){std::cerr<<"[bridge] "<<e.what()<<'\n';return 2;}}

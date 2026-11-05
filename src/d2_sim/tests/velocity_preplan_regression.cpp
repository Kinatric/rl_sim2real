// Replay every recorded pre-plan failure through the same native regression.
#define D2_VELOCITY_REGRESSION_TESTING
#include "velocity_regression.cpp"

int main(int argc,char** argv){try {
    require(argc==2,"velocity_preplan_regression OUTPUT.json");
    const auto fixture=YAML::LoadFile(std::string(PROJECT_ROOT)+
        "/src/d2_sim/tests/fixtures/velocity_preplan_failures.json");
    d2_terminal::Display display;Options o;o.headless=true;Engine e(o,display);
    require(fixture["model_sha256"].as<std::string>()==e.policy.sha256,
        "Historical failure fixture uses a different model");
    const fs::path output=argv[1];
    if(output.has_parent_path())fs::create_directories(output.parent_path());
    std::ofstream f(output);require(bool(f),"Cannot open historical regression report");
    f<<std::boolalpha<<std::setprecision(12)<<"{\"model_sha256\":"<<std::quoted(e.policy.sha256)
     <<",\"shared_native_controller\":true,\"cases\":[\n";
    int count=0,passed=0,software=0;
    for(const auto& previous:fixture["failed_cases"]) {
        require(previous["failed"].as<bool>()&&previous["T"].as<std::string>()=="t100",
            "Invalid historical failure fixture");
        std::array<double,3> command{};
        require(previous["v"].size()==command.size(),"Invalid fixture command");
        for(int i=0;i<3;++i)command[i]=previous["v"][i].as<double>();
        // Preserve every failed speed/friction/delay/phase combination. The
        // slower startup needs three more seconds before the same release
        // phase; run_case still requires >=1 s at the settled target.
        const auto r=run_case(e,command,"release",previous["mu"].as<double>(),
            previous["delay"].as<int>(),previous["release_s"].as<double>()+3.);
        if(count)f<<",\n";
        write_result(f,r);f.flush();++count;passed+=r.passed;
        software+=r.command_pass&&r.transition_pass;
    }
    require(count>0,"Historical failure fixture is empty");
    f<<"\n],\"total\":"<<count<<",\"passed\":"<<passed
     <<",\"command_and_transition_passed\":"<<software
     <<",\"matrix_passed\":"<<(count==passed)<<",\"real_robot_full_range_accepted\":false}\n";
    std::cout<<"PREPLAN_RESULT cases="<<count<<" passed="<<passed
        <<" command_and_transition="<<software<<std::endl;
    return count==passed?0:1;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}

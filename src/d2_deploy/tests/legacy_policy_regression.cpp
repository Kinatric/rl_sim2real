#include "d2_sim_policy.hpp"
#include <fstream>
#include <cstring>
int main(int argc,char**argv){try{
    if(argc!=3)throw std::runtime_error("bundle and pre-refactor baseline required");
    d2_sim::Policy p;p.load(argv[1],"a749be09cec7a10d73ae33d43076fe28ceccee38f102236317bde2085f07dc45");
    if(!p.ready()||p.spec().recurrent())throw std::runtime_error("active legacy model identity mismatch");
    std::ifstream expected(argv[2],std::ios::binary);if(!expected)throw std::runtime_error("missing pre-refactor baseline");
    double maximum=0;
    for(int k=0;k<1200;++k){
        if(k%137==0)p.clear(k*.02);
        std::array<double,3> gyro{.13*std::sin(k*.03),-.2*std::cos(k*.07),.1};
        std::array<double,3> gravity{.01*std::sin(k*.02),.02*std::cos(k*.01),-.9997};
        std::array<double,3> command{.3*std::sin(k*.006),.2*std::cos(k*.009),.4*std::sin(k*.008)};
        d2_sim::Pose q{},dq{};
        for(int j=0;j<12;++j){q[j]=d2_sim::policy_reference[j]+.08*std::sin(k*.09+j);dq[j]=.4*std::cos(k*.09+j);}
        p.observation=d2_sim::make_observation(gyro,gravity,command,q,dq,p.action,p.spec());
        const auto input=p.prepare_input(false);p.action=p.infer(input);p.target=p.target_for(p.action);
        auto compare=[&](const auto& actual,bool exact){
            auto reference=actual;expected.read(reinterpret_cast<char*>(reference.data()),sizeof(reference));
            if(!expected)throw std::runtime_error("truncated legacy baseline");
            if(exact&&std::memcmp(actual.data(),reference.data(),sizeof(actual)))throw std::runtime_error("legacy observation/history not bitwise identical at frame "+std::to_string(k));
            for(size_t i=0;i<actual.size();++i){double error=std::abs(double(actual[i])-reference[i]);maximum=std::max(maximum,error);
                if(!std::isfinite(actual[i])||error>1e-5+1e-4*std::abs(reference[i]))throw std::runtime_error("legacy output regression");}
        };
        compare(p.observation,true);compare(input.values,true);compare(p.action,false);compare(p.target,false);
    }
    if(expected.peek()!=std::char_traits<char>::eof())throw std::runtime_error("unexpected reference tail");
    std::cout<<"{\"frames\":1200,\"inputs_bitwise_equal\":true,\"max_error\":"<<maximum<<"}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

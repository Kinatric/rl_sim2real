#include "d2/async_policy.hpp"
#include <algorithm>
#include <iomanip>
using namespace d2;
void stats(const char* name,std::vector<double> values){
    std::sort(values.begin(),values.end());auto q=[&](double x){return values[std::min(values.size()-1,size_t(x*(values.size()-1)))];};
    std::cout<<"\""<<name<<"\":{\"p50\":"<<q(.5)<<",\"p95\":"<<q(.95)<<",\"p99\":"<<q(.99)<<",\"max\":"<<values.back()<<"}";
}
int main(int argc,char**argv){try{
    if(argc!=3)throw std::runtime_error("bundle seconds required");const double seconds=std::stod(argv[2]);
    d2_sim::Policy p;AsyncPolicy worker(p,load_policy(argv[1]));p.clear(0);
    std::vector<double> inference,age;inference.reserve(size_t(seconds*50)+1);age.reserve(inference.capacity());
    const auto start=std::chrono::steady_clock::now();auto next=start;uint64_t last=0;
    while(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<seconds){
        const double t=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        p.observation.fill(0);p.observation[5]=-1;p.observation[6]=float(.2*std::sin(.1*t));p.observation[8]=float(.1*std::sin(.2*t));
        worker.observed_ns=policy_clock();p.sample(t,p.warm_frames<10);
        if(p.fault)throw std::runtime_error(worker.failure);
        if(worker.result_sequence()!=last){last=worker.result_sequence();inference.push_back(p.latency_ms);age.push_back(worker.end_to_end_ns/1e6);}
        next+=std::chrono::milliseconds(5);std::this_thread::sleep_until(next);
    }
    if(inference.size()<size_t(seconds*49))throw std::runtime_error("missing normal samples");
    std::cout<<std::setprecision(8)<<"{\"passed\":true,\"seconds\":"<<seconds<<",\"samples\":"<<inference.size()<<",\"unit\":\"ms\",";
    stats("inference",inference);std::cout<<',';stats("end_to_end",age);std::cout<<"}\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

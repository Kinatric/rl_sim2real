#include "d2/backend.hpp"
#include <cstdlib>

// This executable deliberately never calls prepare(), send(), or restore().
// Construction opens receivers only; the exercised production path is stop().
int main(int argc,char** argv) {try {
    if(argc!=4||std::string(argv[1])!="--confirmed-lying-stop-only")
        throw std::runtime_error("Requires --confirmed-lying-stop-only CONFIG PAIRS (1..50)");
    const std::string count=argv[3];
    if(count.empty()||count.find_first_not_of("0123456789")!=std::string::npos)
        throw std::runtime_error("Invalid pair count");
    const int pairs=std::stoi(count);
    if(pairs<1||pairs>50)throw std::runtime_error("Pair count must be 1..50");
    auto config=d2::Config::load(argv[2],false,true,true);
    if(config.simulation||config.host!=0)throw std::runtime_error("Expected the real host=0 D2 configuration");
    // No pose, inference, or IMU is needed to confirm STOP.
    config.imu_required=false;
    d2::RealBackend backend(config);
    unsigned passed=0;
    double longest_ms=0;
    const auto deadline=d2::now_ns()+30'000'000'000;
    for(int pair=0;pair<pairs;++pair) {
        for(int repeat=0;repeat<2;++repeat) {
            if(d2::now_ns()>=deadline)throw std::runtime_error("Probe exceeded 30s deadline");
            const auto start=d2::now_ns();
            const bool stopped=backend.stop();
            const double ms=double(d2::now_ns()-start)/1e6;
            longest_ms=std::max(longest_ms,ms);
            std::cout<<"{\"pair\":"<<pair<<",\"repeat\":"<<repeat
                     <<",\"confirmed\":"<<(stopped?"true":"false")<<",\"elapsed_ms\":"<<ms<<"}\n";
            if(!stopped) {
                std::cout<<'{'<<backend.statistics()<<"}\n";
                throw std::runtime_error("Production STOP failed; ending hardware probe");
            }
            ++passed;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::cout<<"{\"passed\":"<<passed<<",\"max_elapsed_ms\":"<<longest_ms
             <<','<<backend.statistics()<<"}\n";
} catch(const std::exception& e){std::cerr<<"STOP-only probe: "<<e.what()<<'\n';return 1;}}

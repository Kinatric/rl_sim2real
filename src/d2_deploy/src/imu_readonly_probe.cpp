// Read-only IMU production-path timing probe. No CAN backend is instantiated.
#include "d2/backend.hpp"
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <vector>

namespace {
volatile std::sig_atomic_t stop_signal = 0;
void on_signal(int value) { stop_signal = value; }
constexpr int64_t period_ns = 5'000'000;
constexpr size_t queue_capacity = 32768;
#ifdef ATOM_IMU_BASELINE
constexpr bool metadata_available = false;
constexpr const char* version = "baseline";
#else
constexpr bool metadata_available = true;
constexpr const char* version = "candidate";
#endif

struct Options {
    std::string device, output;
    double duration = 0;
    int baud = 2000000;
    std::array<double,3> mount{};
};
double number(const std::string& value) {
    size_t used = 0;
    const double result = std::stod(value, &used);
    if(used != value.size() || !std::isfinite(result)) throw std::runtime_error("Invalid numeric argument");
    return result;
}
Options arguments(int argc, char** argv) {
    Options result;
    for(int i=1;i<argc;++i) {
        const std::string key=argv[i];
        auto take=[&]() {if(++i>=argc)throw std::runtime_error("Missing value for "+key);return std::string(argv[i]);};
        if(key=="--device") result.device=take();
        else if(key=="--duration-s") result.duration=number(take());
        else if(key=="--output") result.output=take();
        else if(key=="--baud") {const double baud=number(take());if(baud<1||baud>2000000||baud!=int(baud))throw std::runtime_error("Invalid baud");result.baud=int(baud);}
        else if(key=="--mount-rpy") for(auto& v:result.mount)v=number(take());
        else throw std::runtime_error("Unknown argument: "+key);
    }
    if(result.duration<=0 || result.duration>86400 || result.output.empty() ||
       (result.device!="auto" && std::filesystem::path(result.device).parent_path()!=std::filesystem::path("/dev/serial/by-id")))
        throw std::runtime_error("Required: --device auto|/dev/serial/by-id/NAME --duration-s (0,86400] --output DIR");
    if(result.baud!=115200&&result.baud!=921600&&result.baud!=1000000&&result.baud!=2000000)
        throw std::runtime_error("Unsupported baud");
    return result;
}
std::string quote(const std::string& value) {
    std::string out="\"";
    for(unsigned char c:value) {
        if(c=='"'||c=='\\') {out+='\\';out+=char(c);}
        else if(c<32) {char escaped[7];std::snprintf(escaped,sizeof escaped,"\\u%04x",unsigned(c));out+=escaped;}
        else out+=char(c);
    }
    return out+'"';
}
struct Record {
    uint64_t index=0;
    int64_t scheduled=0,now=0,stamp=0,receipt=0,wake=0;
    uint64_t device=0,sequence=0;
    bool connected=false,finite=false;
    double norm=0;
};
struct Queue {
    std::unique_ptr<Record[]> entries{new Record[queue_capacity]{}};
    alignas(64) std::atomic<uint64_t> head{0};
    alignas(64) std::atomic<uint64_t> tail{0};
    bool push(const Record& record) {
        const auto h=head.load(std::memory_order_relaxed);
        if(h-tail.load(std::memory_order_acquire)==queue_capacity)return false;
        entries[h%queue_capacity]=record;head.store(h+1,std::memory_order_release);return true;
    }
    bool pop(Record& record) {
        const auto t=tail.load(std::memory_order_relaxed);
        if(t==head.load(std::memory_order_acquire))return false;
        record=entries[t%queue_capacity];tail.store(t+1,std::memory_order_release);return true;
    }
};
struct Histogram {
    std::vector<uint64_t> bins=std::vector<uint64_t>(200001,0);
    uint64_t count=0,overflow=0,negative=0;
    int64_t maximum=std::numeric_limits<int64_t>::min();
    void add(int64_t value) {
        ++count;maximum=std::max(maximum,value);
        if(value<0){++negative;return;}
        const auto bucket=uint64_t(value/1000+(value%1000!=0));
        if(bucket>=bins.size())++overflow;else ++bins[bucket];
    }
    std::string json() const {
        if(!count)return "{\"count\":0,\"max_ns\":null,\"p99_9_upper_ns\":null}";
        const uint64_t target=(count*999+999)/1000;
        uint64_t cumulative=negative;int64_t quantile=0;
        for(size_t i=0;i<bins.size()&&cumulative<target;++i){cumulative+=bins[i];quantile=int64_t(i)*1000;}
        std::ostringstream out;
        out<<"{\"count\":"<<count<<",\"max_ns\":"<<maximum<<",\"p99_9_upper_ns\":";
        if(cumulative<target)out<<"null";else out<<quantile;
        out<<",\"negative\":"<<negative<<",\"overflow_above_200ms\":"<<overflow<<"}";
        return out.str();
    }
    bool p999_within(int64_t limit) const {
        if(!count)return false;
        uint64_t total=negative;
        for(size_t i=0;i<bins.size()&&int64_t(i)*1000<=limit;++i)total+=bins[i];
        return total>=(count*999+999)/1000;
    }
};
struct State {
    Queue queue;
    std::atomic<bool> done{false},failed{false};
    std::atomic<int> writer_ready{0};
    std::atomic<uint64_t> sampled{0},dropped{0},skipped{0},expected{0};
    std::atomic<int64_t> started{0},finish{0},ended{0};
    bool completed=false;
    int signal=0;
    std::string error;
#ifndef ATOM_IMU_BASELINE
    // Published after construction; owner survives until this writer is joined.
    std::atomic<d2::Imu*> observed_imu{nullptr};
#endif
};
void background_thread() {
    pthread_setname_np(pthread_self(),"imu-writer");
    sched_param parameter{};
    if(pthread_setschedparam(pthread_self(),SCHED_OTHER,&parameter))throw std::runtime_error("Writer OTHER setup failed");
    cpu_set_t cpus;CPU_ZERO(&cpus);for(int cpu=0;cpu<4;++cpu)CPU_SET(cpu,&cpus);
    if(pthread_setaffinity_np(pthread_self(),sizeof cpus,&cpus))throw std::runtime_error("Writer CPU0-3 setup failed");
}
void writer(State& state,const Options& options) {
    std::FILE* csv=nullptr;
    // Keep setvbuf storage alive through both successful close and error cleanup.
    std::vector<char> csv_buffer(256*1024);
    try {
        background_thread();
        Histogram age,receipt_age,wake;
        uint64_t rows=0,no_sample=0,disconnected=0,invalid=0,invalid_quaternion=0,missing_receipt=0,age_limit=0,receipt_limit=0;
        const auto output=std::filesystem::path(options.output);
        csv=std::fopen((output/"samples.csv").c_str(),"wx");
        if(!csv)throw std::runtime_error("Cannot exclusively create samples.csv");
#ifndef ATOM_IMU_BASELINE
        std::ofstream reader_log(output/"reader_stats.jsonl");
        if(!reader_log)throw std::runtime_error("Cannot create reader_stats.jsonl");
        std::ofstream receive_log(output/"receive_diagnostics.jsonl");
        if(!receive_log)throw std::runtime_error("Cannot create receive_diagnostics.jsonl");
        int64_t last_receive_log=0;
        const auto log_receive=[&](bool final) {
            if(auto* imu=state.observed_imu.load(std::memory_order_acquire)) {
                const auto stats=imu->statistics();
                receive_log<<"{\"sampled_at_ns\":"<<d2::now_ns()<<",\"final\":"<<(final?"true":"false")
                    <<",\"reader_stats\":"<<atom_imu::reader_statistics_json(stats)<<"}\n";
                receive_log.flush();
                if(!receive_log)throw std::runtime_error("Receive diagnostics write failed");
            }
        };
#endif
        if(std::setvbuf(csv,csv_buffer.data(),_IOFBF,csv_buffer.size()))throw std::runtime_error("CSV buffer setup failed");
        std::fprintf(csv,"index,scheduled_ns,now_ns,imu_stamp_ns,imu_receipt_ns,imu_device_us,imu_sequence,imu_connected,metadata_available,age_ns,receipt_age_ns,wake_lateness_ns,finite,quaternion_norm,quaternion_valid\n");
        state.writer_ready=1;
        auto last_progress=d2::now_ns();
        const auto report=[&](bool final) {
            std::ofstream stream(output/(final?"summary.json":"progress.json"));
            stream<<std::setprecision(17)<<"{\n\"schema_version\":1,\"variant\":"<<quote(version)<<",\"device\":"<<quote(options.device)
                <<",\"requested_duration_s\":"<<options.duration<<",\"warmup_s\":1,\"consumer_hz\":200,\"reader_cpu\":7,\"reader_fifo\":65,\"consumer_cpu\":4,\"consumer_fifo\":60,\"writer_cpus\":[0,1,2,3],\"writer_policy\":\"SCHED_OTHER\",\"metadata_available\":"<<(metadata_available?"true":"false")
                <<",\"started_ns\":"<<state.started.load()<<",\"finish_ns\":"<<state.finish.load()<<",\"ended_ns\":"<<state.ended.load()
                <<",\"completed\":"<<(final&&state.completed?"true":"false")<<",\"signal\":"<<(final?state.signal:0)
                <<",\"error\":"<<quote(final?state.error:"")<<",\"sampled\":"<<state.sampled.load()<<",\"records\":"<<rows
                <<",\"dropped_records\":"<<state.dropped.load()<<",\"skipped_periods\":"<<state.skipped.load()<<",\"expected_records\":"<<state.expected.load()
                <<",\"no_sample\":"<<no_sample<<",\"disconnected\":";
            if(metadata_available)stream<<disconnected;else stream<<"null";
            stream<<",\"invalid_values\":"<<invalid<<",\"invalid_quaternions\":"<<invalid_quaternion<<",\"missing_receipt\":";
            if(metadata_available)stream<<missing_receipt;else stream<<"null";
            stream<<",\"age_over_20ms\":"<<age_limit<<",\"receipt_age_over_20ms\":";
            if(metadata_available)stream<<receipt_limit;else stream<<"null";
            stream<<",\"age\":"<<age.json()<<",\"receipt_age\":";
            if(metadata_available)stream<<receipt_age.json();else stream<<"null";
            stream<<",\"wake\":"<<wake.json()<<",\"histogram_resolution_ns\":1000,\"reader_stats\":";
#ifdef ATOM_IMU_BASELINE
            stream<<"null";
#else
            if(auto* imu=state.observed_imu.load(std::memory_order_acquire)) {
                const auto stats=imu->statistics();
                std::ostringstream encoded;
                encoded<<"{\"sampled_at_ns\":"<<d2::now_ns()<<",\"final\":"<<(final?"true":"false")<<",\"includes_warmup\":true,\"valid\":"<<stats.valid
                    <<",\"crc_errors\":"<<stats.crc_errors<<",\"invalid\":"<<stats.invalid<<",\"discarded\":"<<stats.discarded
                    <<",\"duplicates\":"<<stats.duplicates<<",\"overruns\":"<<stats.overruns
                    <<",\"clock_resets\":"<<stats.clock_resets<<",\"io_errors\":"<<stats.io_errors
                    <<",\"receive\":"<<atom_imu::receive_diagnostics_json(stats)<<"}";
                stream<<encoded.str();reader_log<<encoded.str()<<'\n';reader_log.flush();
                if(!reader_log)throw std::runtime_error("Reader statistics write failed");
            } else stream<<"null";
#endif
            stream<<",\"gates\":{\"complete_records\":"
                <<(final&&state.completed&&state.expected>0&&state.dropped==0&&state.skipped==0&&rows==state.sampled&&rows==state.expected?"true":"false")
                <<",\"no_skipped_periods\":"<<(final&&state.expected>0&&state.skipped==0&&state.sampled==state.expected?"true":"false")
                <<",\"age_p99_9_le_5ms\":"<<(age.p999_within(5'000'000)?"true":"false")
                <<",\"age_max_lt_20ms\":"<<(age.count&&age.maximum<20'000'000?"true":"false")
                <<",\"all_samples_present\":"<<(rows&&no_sample==0?"true":"false")
                <<",\"all_values_finite\":"<<(rows&&invalid==0?"true":"false")
                <<",\"all_quaternions_normalized\":"<<(rows&&invalid_quaternion==0?"true":"false")
                <<",\"no_future_timestamps\":"<<(age.negative==0&&receipt_age.negative==0?"true":"false")
                <<",\"all_connected\":";
            if(metadata_available)stream<<(rows&&disconnected==0?"true":"false");else stream<<"null";
            stream<<",\"receipt_present_and_fresh\":";
            if(metadata_available)stream<<(rows&&missing_receipt==0&&receipt_limit==0&&receipt_age.negative==0?"true":"false");else stream<<"null";
            stream
                <<",\"wake_p99_9_le_0_5ms\":"<<(wake.p999_within(500'000)?"true":"false")
                <<",\"wake_max_le_2_5ms\":"<<(wake.count&&wake.maximum<=2'500'000?"true":"false")<<"}}\n";
            stream.close();if(!stream)throw std::runtime_error("Cannot write probe JSON");
        };
        while(true) {
#ifndef ATOM_IMU_BASELINE
            if(d2::now_ns()-last_receive_log>=100'000'000LL) {
                log_receive(false);last_receive_log=d2::now_ns();
            }
#endif
            Record row;
            bool consumed=false;
            while(state.queue.pop(row)) {
                consumed=true;++rows;
                wake.add(row.wake);
                const bool present=row.stamp>0;
                if(present){age.add(row.now-row.stamp);if(row.now-row.stamp>=20'000'000)++age_limit;}else ++no_sample;
                if(present&&!row.finite)++invalid;
                const bool quaternion_valid=std::isfinite(row.norm)&&std::abs(row.norm-1)<=.01;
                if(present&&!quaternion_valid)++invalid_quaternion;
                if(metadata_available){if(!row.connected)++disconnected;if(row.receipt>0){receipt_age.add(row.now-row.receipt);if(row.now-row.receipt>=20'000'000)++receipt_limit;}else ++missing_receipt;}
                std::fprintf(csv,"%llu,%lld,%lld,%lld,",(unsigned long long)row.index,(long long)row.scheduled,(long long)row.now,(long long)row.stamp);
                if(metadata_available)std::fprintf(csv,"%lld,%llu,%llu,%d,1,",(long long)row.receipt,(unsigned long long)row.device,(unsigned long long)row.sequence,int(row.connected));
                else std::fprintf(csv,",,,,0,");
                if(present)std::fprintf(csv,"%lld,",(long long)(row.now-row.stamp));else std::fputc(',',csv);
                if(metadata_available&&row.receipt>0)std::fprintf(csv,"%lld,",(long long)(row.now-row.receipt));else std::fputc(',',csv);
                if(std::fprintf(csv,"%lld,%d,%.17g,%d\n",(long long)row.wake,int(row.finite),row.norm,int(quaternion_valid))<0)throw std::runtime_error("CSV write failed");
            }
            if(state.done.load(std::memory_order_acquire)&&state.queue.tail==state.queue.head)break;
            if(d2::now_ns()-last_progress>=5'000'000'000LL){if(std::fflush(csv))throw std::runtime_error("CSV flush failed");report(false);last_progress=d2::now_ns();}
            if(!consumed)std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const int close_result=std::fclose(csv);csv=nullptr;
        if(close_result)throw std::runtime_error("CSV close failed");
#ifndef ATOM_IMU_BASELINE
        log_receive(true);
#endif
        report(true);
    } catch(const std::exception& error) {
        if(csv)std::fclose(csv);
        state.failed=true;state.writer_ready=-1;
        std::fprintf(stderr,"probe writer: %s\n",error.what());
    }
}
bool sleep_until(int64_t target) {
    timespec time{time_t(target/1'000'000'000),long(target%1'000'000'000)};
    while(!stop_signal){const int e=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&time,nullptr);if(!e)return true;if(e!=EINTR)throw std::runtime_error("clock_nanosleep failed");}
    return false;
}
}
int main(int argc,char** argv) {
    try {
        const Options options=arguments(argc,argv);
        for(int signal:{SIGINT,SIGTERM,SIGHUP}){struct sigaction action{};action.sa_handler=on_signal;sigemptyset(&action.sa_mask);if(sigaction(signal,&action,nullptr))throw std::runtime_error("sigaction failed");}
        const auto output=std::filesystem::path(options.output);
        std::filesystem::create_directories(output);
        for(const char* name:{"samples.csv","summary.json","progress.json","reader_stats.jsonl","receive_diagnostics.jsonl"})if(std::filesystem::exists(output/name))throw std::runtime_error("Output already contains probe files");
        State state;
        std::thread output_thread([&]{writer(state,options);});
        while(state.writer_ready==0)std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if(state.writer_ready!=1){output_thread.join();return 2;}
#ifndef ATOM_IMU_BASELINE
        std::unique_ptr<d2::Imu> observed_imu;
#endif
        try {
            pthread_setname_np(pthread_self(),"imu-probe-io");
            d2::Config config;config.imu_port=options.device;config.baud=options.baud;config.mount=options.mount;
            config.imu_cpu=7;config.imu_priority=65;
            d2::RealtimeGuard rt(4,60);
            // The only hardware object: production IMU reader, never RealBackend/CanBus.
#ifdef ATOM_IMU_BASELINE
            d2::Imu imu(config);
#else
            observed_imu=std::make_unique<d2::Imu>(config);
            auto& imu=*observed_imu;
            state.observed_imu.store(&imu,std::memory_order_release);
#endif
            pthread_setname_np(pthread_self(),"imu-consumer");
            volatile unsigned char prefault[64*1024]{};
            for(size_t i=0;i<sizeof prefault;i+=4096)prefault[i]=0;
            const int64_t start=d2::now_ns()+1'000'000'000LL;
            const int64_t finish=start+int64_t(options.duration*1e9);
            state.started=start;state.finish=finish;state.expected=uint64_t((finish-start+period_ns-1)/period_ns);
            for(int64_t scheduled=start;scheduled<finish&&!stop_signal&&!state.failed;scheduled+=period_ns) {
                if(!sleep_until(scheduled))break;
                const int64_t woke=d2::now_ns();
                d2::Snapshot snapshot;imu.copy(snapshot);
                Record row;row.index=state.sampled.fetch_add(1);row.scheduled=scheduled;row.now=d2::now_ns();row.stamp=snapshot.imu_stamp;row.wake=woke-scheduled;
#ifndef ATOM_IMU_BASELINE
                row.receipt=snapshot.imu_receipt_ns;row.device=snapshot.imu_device_us;row.sequence=snapshot.imu_sequence;row.connected=snapshot.imu_connected;
#endif
                row.finite=true;double square=0;
                for(double v:snapshot.quaternion){row.finite=row.finite&&std::isfinite(v);square+=v*v;}
                for(double v:snapshot.gyro)row.finite=row.finite&&std::isfinite(v);
                row.norm=std::sqrt(square);
                if(!state.queue.push(row))++state.dropped;
                const int64_t after=d2::now_ns();
                if(after>=scheduled+period_ns){const auto missed=std::min((after-scheduled)/period_ns,(finish-1-scheduled)/period_ns);state.skipped+=uint64_t(missed);scheduled+=missed*period_ns;}
            }
            if(!stop_signal&&!state.failed)sleep_until(finish);
            state.ended=d2::now_ns();state.completed=!stop_signal&&!state.failed&&state.ended>=finish;
        } catch(const std::exception& error) {state.error=error.what();state.ended=d2::now_ns();}
        state.signal=stop_signal;
#ifndef ATOM_IMU_BASELINE
        if(observed_imu)observed_imu->stop();
#endif
        state.done.store(true,std::memory_order_release);output_thread.join();
#ifndef ATOM_IMU_BASELINE
        state.observed_imu=nullptr;
        observed_imu.reset();
#endif
        if(!state.error.empty())std::fprintf(stderr,"probe: %s\n",state.error.c_str());
        return state.failed||!state.error.empty()?2:(stop_signal?128+stop_signal:0);
    } catch(const std::exception& error) {std::fprintf(stderr,"probe: %s\n",error.what());return 2;}
}

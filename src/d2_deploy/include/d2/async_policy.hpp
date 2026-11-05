#pragma once
#include "d2/concurrency.hpp"
#include "d2/realtime.hpp"
#include "d2_sim_policy.hpp"
#include <openssl/evp.h>
#include <limits>
#include <thread>

namespace d2 {
inline int64_t policy_clock(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
inline std::shared_ptr<d2_sim::Policy> load_policy(const std::filesystem::path& bundle, FSMLogSink log_sink = {},const std::string& expected_sha256={}) {
    auto p=std::make_shared<d2_sim::Policy>();p->log_sink=std::move(log_sink);p->load(bundle,expected_sha256);
    if(!p->ready())throw std::runtime_error(p->unavailable);
    return p;
}
struct AsyncResult {PolicyActionPacket data;bool warming=false;int error=0;};
struct AsyncInput {PolicyInputPacket data;bool warming=false;};
class AsyncPolicy {
    struct Shared {
        SpscQueue<AsyncInput> inputs;SpscQueue<AsyncResult> outputs;
        std::atomic<bool> stop{false},done{false},started{false},in_flight{false};
        std::atomic<uint64_t> epoch{0};
        std::shared_ptr<d2_sim::Policy> inference;
    };
    std::shared_ptr<Shared> shared=std::make_shared<Shared>();
    std::thread worker;
    d2_sim::Policy& p;
    uint64_t epoch=0,sequence=0,accepted=0;
    int64_t pending=0,last_action=0;
public:
    std::string failure;
    int64_t observed_ns=0,action_age_ns=0,end_to_end_ns=0;
    uint64_t stale_results=0;
    AsyncPolicy(d2_sim::Policy& policy,std::shared_ptr<d2_sim::Policy> inference,int cpu=-1,std::string inject={}):p(policy) {
        p.configure(inference->spec());shared->inference=std::move(inference);auto state=shared;
        worker=std::thread([state,cpu,inject]{
            try {
                sched_param ordinary{};
                if(pthread_setschedparam(pthread_self(),SCHED_OTHER,&ordinary))
                    throw std::runtime_error("Policy SCHED_OTHER setup failed");
                if(cpu>=0)pin_current_thread(cpu);
                const bool recurrent=state->inference->spec().recurrent();
                uint64_t worker_epoch=std::numeric_limits<uint64_t>::max(),worker_sequence=0;
                state->started=true;int count=0;
                while(!state->stop){
                    if(recurrent&&worker_epoch!=state->epoch.load()){
                        state->inference->reset_memory();worker_epoch=state->epoch.load();worker_sequence=0;
                    }
                    AsyncInput in;
                    const bool available=recurrent?state->inputs.pop(in):state->inputs.pop_latest(in);
                    if(!available){std::this_thread::sleep_for(std::chrono::microseconds(200));continue;}
                    if(in.data.epoch!=state->epoch)continue;
                    AsyncResult out;out.data.epoch=in.data.epoch;out.data.sequence=in.data.sequence;
                    out.data.observed_ns=in.data.observed_ns;out.warming=in.warming;
                    const auto began=policy_clock();
                    state->in_flight=true;
                    try {
                        if(recurrent&&worker_epoch!=in.data.epoch){
                            state->inference->reset_memory();worker_epoch=in.data.epoch;worker_sequence=0;
                        }
                        if(recurrent&&inject=="missing_task"&&count==13)++in.data.sequence;
                        if(recurrent&&in.data.sequence!=worker_sequence+1)throw std::runtime_error("LSTM input sequence gap");
                        if(count==0&&inject=="reset_inflight")std::this_thread::sleep_for(std::chrono::milliseconds(30));
                        if(++count==14){
                            if(inject=="slow_inference")std::this_thread::sleep_for(std::chrono::milliseconds(30));
                            if(inject=="stuck_inference")std::this_thread::sleep_for(std::chrono::seconds(5));
                        }
                        const auto action=state->inference->infer(in.data.input);
                        worker_sequence=in.data.sequence;
                        for(size_t i=0;i<N;++i)out.data.action[i]=action[i];
                        if(count==14&&inject=="nan")out.data.action[0]=std::numeric_limits<float>::quiet_NaN();
                        if(count==14&&inject=="stale_epoch")--out.data.epoch;
                    }catch(...){out.error=1;}
                    out.data.produced_ns=policy_clock();out.data.inference_ns=out.data.produced_ns-began;
                    if(in.data.epoch==state->epoch&&!state->stop){
                        if(!state->outputs.push(out)&&recurrent)throw std::runtime_error("LSTM output queue full");
                    }else if(recurrent){
                        // An old computation can finish after reset. Only this thread owns h/c.
                        state->inference->reset_memory();worker_epoch=std::numeric_limits<uint64_t>::max();
                    }
                    state->in_flight=false;
                }
            }catch(...){state->done=true;state->started=true;}
            state->done=true;
        });
        for(int i=0;i<200&&!shared->started;++i)std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if(!shared->started||shared->done){shutdown();throw std::runtime_error("Policy worker startup failed");}
        p.external_ready=true;p.unavailable.clear();
        p.clear_hook=[this]{reset();};p.sample_hook=[this](double now,bool warming){sample(now,warming);};
    }
    ~AsyncPolicy(){p.clear_hook={};p.sample_hook={};shutdown();}
    void shutdown(){
        shared->stop=true;++shared->epoch;
        if(worker.joinable()){
            if(shared->done)worker.join();
            else worker.detach(); // Owns Shared/ORT by value; never touches motors or stack data.
        }
    }
    void reset(){++epoch;shared->epoch=epoch;shared->outputs.clear();pending=last_action=0;
        if(p.spec().recurrent())sequence=accepted=0;else accepted=sequence;}
    void fail(const std::string& why){
        if(failure.empty())p.message("ERROR",why+"; damping, policy disabled until restart");
        failure=why;p.unavailable=why;p.external_ready=false;p.fault=true;++shared->epoch;
    }
    bool accept(const AsyncResult& out,int64_t now) {
        if(out.data.epoch!=epoch||out.data.sequence<=accepted){++stale_results;return false;}
        if(p.spec().recurrent()&&out.data.sequence!=accepted+1){fail("LSTM result sequence gap");return false;}
        if(out.error){fail("inference exception");return false;}
        const char* deadline=nullptr;
        if(out.data.inference_ns>20'000'000)deadline="20ms inference duration deadline";
        else if(now-out.data.observed_ns>20'000'000)deadline="20ms observation age deadline";
        else if(out.data.observed_ns>now)deadline="future observation timestamp";
        else if(out.data.produced_ns>now)deadline="future result timestamp";
        if(deadline){
            fail(std::string(deadline)+" inference_ns="+std::to_string(out.data.inference_ns)+
                 " observation_age_ns="+std::to_string(now-out.data.observed_ns)+
                 " produced_age_ns="+std::to_string(now-out.data.produced_ns));
            return false;
        }
        for(float x:out.data.action)if(!std::isfinite(x)){fail("non-finite action");return false;}
        if(p.spec().recurrent())for(size_t i=0;i<N;++i)
            if(out.data.action[i]<p.spec().lower[i]-1e-5||out.data.action[i]>p.spec().upper[i]+1e-5){fail("LSTM action outside declared bounds");return false;}
        accepted=out.data.sequence;pending=0;last_action=out.data.observed_ns;
        p.latency_ms=out.data.inference_ns/1e6;end_to_end_ns=now-out.data.observed_ns;++p.inferences;
        if(out.warming){++p.warm_frames;p.action.fill(0);}
        else{for(size_t i=0;i<N;++i)p.action[i]=p.spec().recurrent()?
            std::clamp(double(out.data.action[i]),p.spec().lower[i],p.spec().upper[i]):out.data.action[i];p.target=p.target_for(p.action);}
        return true;
    }
    void sample(double now,bool warming) {
        if(!failure.empty()){p.fault=true;return;}
        AsyncResult result;const bool available=p.spec().recurrent()?shared->outputs.pop(result):shared->outputs.pop_latest(result);
        // The worker can publish between any two instructions. Read the clock
        // after acquiring its result, so a valid result cannot appear future-dated.
        const auto clock=policy_clock();
        if(available)accept(result,clock);
        if(p.fault)return;
        action_age_ns=last_action?clock-last_action:0;
        if(action_age_ns>60'000'000){fail("60ms action timeout");return;}
        if(pending&&clock-pending>20'000'000){fail("20ms pending inference deadline");return;}
        if(shared->done){fail("policy worker stopped");return;}
        // The FSM transitions after sample() returns. Do not enqueue an eleventh
        // warmup when the tenth completion arrives exactly on a sampling boundary.
        if(p.spec().recurrent()&&warming&&p.warmup_ready())return;
        if(now+1e-9<p.next_sample)return;
        if(p.spec().recurrent()){
            if(pending){fail("LSTM previous input still pending at next sample");return;}
            if(now-p.next_sample>=p.spec().period){fail("LSTM missed policy sample");return;}
        }
        p.next_sample+=.02;if(p.next_sample<=now)p.next_sample=now+.02;
        AsyncInput in;in.data.input=p.prepare_input(warming);in.data.epoch=epoch;in.data.sequence=++sequence;
        in.data.observed_ns=observed_ns?observed_ns:clock;in.warming=warming;
        if(!shared->inputs.push(in)){fail("policy input queue full");return;}
        if(!pending)pending=in.data.observed_ns;
    }
    uint64_t session()const{return epoch;}
    uint64_t result_sequence()const{return accepted;}
    bool in_flight()const{return shared->in_flight;}
};
} // namespace d2

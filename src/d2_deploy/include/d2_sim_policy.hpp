#pragma once
// The FSM sees a policy facade; tensor layouts and ONNX sessions stay in backends.
#include "d2_sim_fsm.hpp"
#include "d2_policy_common.hpp"
#include "d2/policy_backend.hpp"
#include <functional>
#include <chrono>
#include <memory>

namespace d2_sim {
inline double smooth(double x) {x=std::clamp(x,0.,1.);return x*x*(3-2*x);}
struct Policy {
    FSMLogSink log_sink;
    std::string unavailable="policy not loaded",checkpoint,sha256;
    History history; // Control-thread history; retained for legacy diagnostics.
    Observation observation{};
    Pose action{},target=policy_reference;
    int warm_frames=0,requests=0;
    long inferences=0;
    double next_sample=0,latency_ms=0,return_kp=25,return_kd=.5;
    bool fault=false,external_ready=false;
    std::function<void(double,bool)> sample_hook;
    std::function<void()> clear_hook;
private:
    std::shared_ptr<const d2::PolicySpec> spec_=std::make_shared<const d2::PolicySpec>();
    std::unique_ptr<d2::PolicyBackend> backend_;
    bool disabled_=false;
public:
    void message(const char* level,const std::string& text)const {
        if(log_sink)log_sink(level,text);
        else(std::string(level)=="ERROR"?std::cerr:std::cout)<<"[D2 RL] "<<text<<'\n';
    }
    const d2::PolicySpec& spec()const{return *spec_;}
    bool ready()const{return !disabled_&&(bool(backend_)||external_ready);}
    bool warmup_ready()const{return warm_frames>=spec().warmup_steps;}
    void configure(const d2::PolicySpec& value){spec_=std::make_shared<const d2::PolicySpec>(value);target=value.reference;}
    // Called only by the owner of the backend (synchronous simulation or worker).
    void reset_memory(){if(backend_)backend_->reset();}
    d2::RecurrentState recurrent_state()const{return backend_?backend_->state():d2::RecurrentState{};}
    void clear(double now) {
        if(clear_hook)clear_hook();
        else reset_memory();
        history.clear();action.fill(0);target=spec().reference;
        warm_frames=0;next_sample=now;fault=false;latency_ms=0;
    }
    void load(const std::filesystem::path& bundle,const std::string& legacy_sha256={}) {
        try {
            backend_.reset();external_ready=false;disabled_=false;
            configure(d2::PolicySpec::load(bundle,legacy_sha256));
            backend_=d2::make_policy_backend(spec());sha256=backend_->sha256();
            d2::PolicyInput zero;zero.kind=spec().kind;infer(zero);reset_memory();
            checkpoint=spec().model.filename().string();unavailable.clear();
            message("INFO","D2 policy "+spec().model.string()+" SHA256="+sha256+
                "; adapter="+spec().name()+"; 50 Hz, CPU; startup inference PASS");
        }catch(const std::exception& e){backend_.reset();unavailable=e.what();message("WARNING","disabled: "+unavailable);}
    }
    Pose infer(const d2::PolicyInput& input) {
        if(!backend_)throw std::runtime_error("Policy backend unavailable");
        const auto begin=std::chrono::steady_clock::now();auto result=backend_->infer(input);
        latency_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
        ++inferences;return result;
    }
    Pose infer(const std::array<float,450>& input) {
        d2::PolicyInput frame;frame.values=input;return infer(frame);
    }
    d2::PolicyInput prepare_input(bool warming) {
        d2::PolicyInput frame;frame.kind=spec().kind;
        if(!spec().recurrent()){history.push(observation);frame.values=history.values;}
        else {
            std::copy(observation.begin(),observation.end(),frame.values.begin());
            // Async completion can be accepted after the sensor observation was built.
            for(int i=0;i<12;++i)frame.values[33+i]=warming?0:float(action[i]);
        }
        return frame;
    }
    Pose target_for(const Pose& value)const{return action_target(value,spec());}
    void sample(double now,bool warming) {
        if(sample_hook){sample_hook(now,warming);return;}
        if(disabled_){fault=true;return;}
        if(now+1e-9<next_sample)return;
        next_sample=now+spec().period;
        try {
            const auto result=infer(prepare_input(warming));
            if(warming){++warm_frames;action.fill(0);}
            else{action=result;target=target_for(action);}
        }catch(const std::exception& e){
            fault=true;
            if(spec().recurrent()){disabled_=true;unavailable=e.what();reset_memory();}
            message("ERROR",std::string("inference failure: ")+e.what()+"; damping");
        }
    }
};

class PolicyState : public State {
    Context& b;Policy& p;
    bool rl()const {return state_name_=="Warmup"||state_name_=="Blend"||state_name_=="RL";}
public:
    PolicyState(Context& c,Policy& policy,const std::string& name):State(c,name),b(c),p(policy){}
    void Enter()override {
        if(state_name_=="ReturnStand") {
            p.return_kp=b.config.smooth_lie_down?b.previous_kp:b.kp;
            p.return_kd=b.config.smooth_lie_down?b.previous_kd:b.kd;
        }
        State::Enter();
        if(state_name_=="Warmup" || !rl()) {p.clear(b.now);b.velocity_command.fill(0);}
        // Keep the 20 ms sampling deadline across Warmup -> Blend -> RL.
    }
    void Run()override {
        if(state_name_=="ReturnStand"&&b.config.stand_up.adaptive()){State::Run();return;}
        if(rl()) {
            p.sample(b.now,state_name_=="Warmup");
            double alpha=state_name_=="Warmup"?0:(state_name_=="RL"?1:smooth((b.now-b.began)/.25));
            b.kp=(1-alpha)*b.config.kp+alpha*p.spec().kp;b.kd=(1-alpha)*b.config.kd+alpha*p.spec().kd;
            for(int i=0;i<N;++i)b.target[i]=(1-alpha)*b.config.stand[i]+alpha*p.target[i];
        } else if(state_name_=="ReturnStand") {
            double x=std::clamp((b.now-b.began)/2.,0.,1.);
            double alpha=x*x*x*(10+x*(-15+6*x));
            b.kp=(1-alpha)*p.return_kp+alpha*b.config.kp;b.kd=(1-alpha)*p.return_kd+alpha*b.config.kd;
            for(int i=0;i<N;++i){b.target[i]=(1-alpha)*b.from[i]+alpha*b.config.stand[i];
                if(b.config.lie.v3()){double d=b.config.stand[i]-b.from[i];b.reference_velocity[i]=d*15*x*x*(1-x)*(1-x);b.reference_acceleration[i]=d*15*x*(1-x)*(1-2*x);}}
        } else State::Run();
    }
    std::string CheckChange()override {
        if(b.key=='p'||b.key=='P'||p.fault)return "Passive";
        if(b.key=='1') {
            ++p.requests;
            if(state_name_=="Stand") {
                if(p.ready())return "Warmup";
                p.message("WARNING","unavailable: "+p.unavailable);
            } else if(!rl())p.message("NOTE","Wait for Stand before key 1.");
            b.key=0;
        }
        if(rl()||state_name_=="ReturnStand") {
            if(b.config.lie.adaptive()&&b.key=='9')return "GetDown";
            if(state_name_=="ReturnStand"&&b.config.stand_up.adaptive())return rise_sent_done(b)?"Stand":"ReturnStand";
            // The smooth descent was qualified from a supported standing pose.
            // Finish a continuous return first instead of freezing an arbitrary
            // policy/return pose and immediately folding the legs underneath it.
            if(b.config.smooth_lie_down) {
                if(b.key=='9') {
                    b.lie_after_return=true;
                    if(rl())return "ReturnStand";
                }
                if(state_name_=="ReturnStand") {
                    if(b.key=='0')b.lie_after_return=false;
                    if(b.now-b.began+1e-9>=2)return b.lie_after_return?"GetDown":"Stand";
                    return state_name_;
                }
            }
            if(b.key=='9')return "GetDown";
            if(b.key=='0'&&state_name_!="ReturnStand")return "ReturnStand";
            if(state_name_=="Warmup"&&p.warmup_ready())return "Blend";
            if(state_name_=="Blend"&&b.now-b.began+1e-9>=.25)return "RL";
            if(state_name_=="ReturnStand"&&b.now-b.began+1e-9>=2)return "Stand";
            return state_name_;
        }
        return State::CheckChange();
    }
};
class PolicyFactory : public FSMFactory {
    Policy& p;
public:
    explicit PolicyFactory(Policy& policy):p(policy){}
    std::shared_ptr<FSMState>CreateState(void* context,const std::string& name)override {
        return std::make_shared<PolicyState>(*static_cast<Context*>(context),p,name);
    }
    std::string GetType()const override{return "d2";}
    std::vector<std::string>GetSupportedStates()const override{return {"Passive","Prepare","GetUp","Stand","Warmup","Blend","RL","ReturnStand","GetDown"};}
    std::string GetInitialState()const override{return "Passive";}
};
} // namespace d2_sim

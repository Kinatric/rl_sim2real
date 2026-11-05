#pragma once
#include "d2/policy_spec.hpp"
#include <onnxruntime_cxx_api.h>
#include <algorithm>
#include <memory>

namespace d2 {
class PolicyBackend {
public:
    virtual ~PolicyBackend()=default;
    virtual PolicyAction infer(const PolicyInput&)=0;
    virtual void reset()=0;
    virtual RecurrentState state()const{return {};}
    virtual const PolicySpec& spec()const=0;
    virtual const std::string& sha256()const=0;
};

class OnnxPolicyBase : public PolicyBackend {
protected:
    const PolicySpec spec_;
    Ort::Env env_{ORT_LOGGING_LEVEL_WARNING,"d2_policy"};
    std::unique_ptr<Ort::Session> session_;
    Ort::MemoryInfo memory_=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);
    std::string sha_;
    void check_port(bool input,size_t index,const char* name,const std::vector<int64_t>& shape,int batch_axis=-1) {
        Ort::AllocatorWithDefaultOptions a;
        auto actual_name=input?session_->GetInputNameAllocated(index,a):session_->GetOutputNameAllocated(index,a);
        auto info=input?session_->GetInputTypeInfo(index):session_->GetOutputTypeInfo(index);
        const auto tensor=info.GetTensorTypeAndShapeInfo();
        auto actual=tensor.GetShape();
        if(batch_axis>=0&&actual.size()==shape.size()&&(actual[batch_axis]==-1||actual[batch_axis]==1))actual[batch_axis]=shape[batch_axis];
        if(std::string(actual_name.get())!=name||tensor.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT||actual!=shape)
            throw std::runtime_error(std::string("Unexpected ONNX port: ")+name);
    }
    static void finite(const float* p,size_t n,const char* what) {
        for(size_t i=0;i<n;++i)if(!std::isfinite(p[i]))throw std::runtime_error(what);
    }
public:
    explicit OnnxPolicyBase(const PolicySpec& spec):spec_(spec) {
        std::ifstream f(spec.model,std::ios::binary);
        if(!f)throw std::runtime_error("Cannot read ONNX model: "+spec.model.string());
        std::vector<char> bytes((std::istreambuf_iterator<char>(f)),{});
        if(f.bad()||bytes.empty())throw std::runtime_error("Empty or unreadable ONNX model");
        Sha256 hash;hash.update(reinterpret_cast<const uint8_t*>(bytes.data()),bytes.size());sha_=hash.finish();
        if(!spec.expected_sha256.empty()&&sha_!=spec.expected_sha256)
            throw std::runtime_error("Policy SHA256 differs from selected model: "+sha_);
        Ort::SessionOptions opts;opts.SetIntraOpNumThreads(1);opts.SetInterOpNumThreads(1);
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        session_=std::make_unique<Ort::Session>(env_,bytes.data(),bytes.size(),opts);
    }
    const PolicySpec& spec()const override{return spec_;}
    const std::string& sha256()const override{return sha_;}
};

class HistoryOnnxBackend final : public OnnxPolicyBase {
    std::array<float,450> input_{};
    std::array<float,12> output_{};
    Ort::Value input_tensor_{nullptr},output_tensor_{nullptr};
public:
    explicit HistoryOnnxBackend(const PolicySpec& s):OnnxPolicyBase(s) {
        if(session_->GetInputCount()!=1||session_->GetOutputCount()!=1)throw std::runtime_error("Expected one ONNX input/output");
        check_port(true,0,"history",{1,450});check_port(false,0,"action",{1,12});
        const std::array<int64_t,2> in{1,450},out{1,12};
        input_tensor_=Ort::Value::CreateTensor<float>(memory_,input_.data(),input_.size(),in.data(),in.size());
        output_tensor_=Ort::Value::CreateTensor<float>(memory_,output_.data(),output_.size(),out.data(),out.size());
    }
    void reset()override{}
    PolicyAction infer(const PolicyInput& input)override {
        if(input.kind!=PolicyKind::history450)throw std::runtime_error("Policy input kind mismatch");
        finite(input.values.data(),450,"Non-finite observation");input_=input.values;
        const char* inputs[]{"history"};const char* outputs[]{"action"};
        session_->Run(Ort::RunOptions{nullptr},inputs,&input_tensor_,1,outputs,&output_tensor_,1);
        finite(output_.data(),12,"Non-finite action");PolicyAction a{};
        std::copy(output_.begin(),output_.end(),a.begin());return a;
    }
};

class LstmOnnxBackend final : public OnnxPolicyBase {
    std::array<float,45> observation_{};
    RecurrentState current_{},next_{};
    std::array<float,12> action_{};
    std::array<Ort::Value,3> inputs_{Ort::Value{nullptr},Ort::Value{nullptr},Ort::Value{nullptr}};
    std::array<Ort::Value,3> outputs_{Ort::Value{nullptr},Ort::Value{nullptr},Ort::Value{nullptr}};
public:
    explicit LstmOnnxBackend(const PolicySpec& s):OnnxPolicyBase(s) {
        if(session_->GetInputCount()!=3||session_->GetOutputCount()!=3)throw std::runtime_error("Expected three LSTM inputs/outputs");
        check_port(true,0,"observation",{1,45},0);check_port(true,1,"h",{1,1,128},1);check_port(true,2,"c",{1,1,128},1);
        check_port(false,0,"action",{1,12},0);check_port(false,1,"h_next",{1,1,128},1);check_port(false,2,"c_next",{1,1,128},1);
        const std::array<int64_t,2> obs_shape{1,45},action_shape{1,12};const std::array<int64_t,3> state_shape{1,1,128};
        inputs_[0]=Ort::Value::CreateTensor<float>(memory_,observation_.data(),45,obs_shape.data(),2);
        inputs_[1]=Ort::Value::CreateTensor<float>(memory_,current_.h.data(),128,state_shape.data(),3);
        inputs_[2]=Ort::Value::CreateTensor<float>(memory_,current_.c.data(),128,state_shape.data(),3);
        outputs_[0]=Ort::Value::CreateTensor<float>(memory_,action_.data(),12,action_shape.data(),2);
        outputs_[1]=Ort::Value::CreateTensor<float>(memory_,next_.h.data(),128,state_shape.data(),3);
        outputs_[2]=Ort::Value::CreateTensor<float>(memory_,next_.c.data(),128,state_shape.data(),3);
    }
    void reset()override{current_={};next_={};}
    RecurrentState state()const override{return current_;}
    PolicyAction infer(const PolicyInput& input)override {
        if(input.kind!=PolicyKind::lstm45_v4)throw std::runtime_error("Policy input kind mismatch");
        finite(input.values.data(),45,"Non-finite observation");
        std::copy_n(input.values.begin(),45,observation_.begin());
        const char* inputs[]{"observation","h","c"};const char* outputs[]{"action","h_next","c_next"};
        session_->Run(Ort::RunOptions{nullptr},inputs,inputs_.data(),3,outputs,outputs_.data(),3);
        // Validate every output before committing any recurrent state.
        finite(action_.data(),12,"Non-finite action");finite(next_.h.data(),128,"Non-finite LSTM h");finite(next_.c.data(),128,"Non-finite LSTM c");
        PolicyAction result{};
        for(size_t i=0;i<12;++i){
            if(action_[i]<spec_.lower[i]-1e-5||action_[i]>spec_.upper[i]+1e-5)throw std::runtime_error("LSTM action outside declared bounds");
            result[i]=std::clamp(double(action_[i]),spec_.lower[i],spec_.upper[i]);
        }
        current_=next_;return result;
    }
};
inline std::unique_ptr<PolicyBackend> make_policy_backend(const PolicySpec& s) {
    if(s.recurrent())return std::make_unique<LstmOnnxBackend>(s);
    return std::make_unique<HistoryOnnxBackend>(s);
}
} // namespace d2

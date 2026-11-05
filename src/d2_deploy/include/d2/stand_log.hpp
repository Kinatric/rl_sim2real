#pragma once
#include "d2/stand.hpp"
#include "d2/async_csv.hpp"
#include <iomanip>

namespace d2 {
struct StandLogRow {
    BatteryStatus battery;
    StandMotionLog stand;
    double time=0,kp=0,kd=0;int requests=0;
    std::string state,protection_reason;
    std::string lie_phase="idle";
    LieSupportLog lie_support;LieEstimate lie_estimate;LiePhaseLog lie_v3;
    double lie_duration=0;
    int64_t motor_period_ns=0,wake_lateness_ns=0,feedback_age_ns=0;
    int64_t imu_receipt_age_ns=0,imu_sample_age_ns=0;
    std::array<double,N> q{},target{},wire{};Snapshot feedback;StandCommands sent;
};
class StandLog {
    AsyncCsv<StandLogRow> csv_;
public:
    explicit StandLog(const std::filesystem::path& path):csv_(path,
        [](std::ostream& f) {
            f<<"time,state,kp,kd,policy_requests,motor_period_ns,wake_lateness_ns,feedback_age_ns";
            for(const char* name:JOINT_NAMES)for(const char* suffix:{"_q","_target","_sent_q","_dq","_tau","_motor_q","_motor_kp","_motor_kd"})f<<','<<name<<suffix;
            f<<",imu_receipt_age_ns,imu_sample_age_ns,imu_device_us,imu_sequence,imu_connected";
            f<<",battery_soc,battery_age_s,battery_fresh,battery_latched,battery_phase,battery_lie_completed,lie_phase,lie_duration";
            for(auto name:JOINT_NAMES)f<<','<<name<<"_sent_dq";
            for(auto name:JOINT_NAMES)f<<','<<name<<"_sent_kp,"<<name<<"_sent_kd";
            StandMotionLog::header(f);LieSupportLog::header(f);LieEstimate::header(f);LiePhaseLog::header(f);f<<",imu_ax,imu_ay,imu_az,imu_acceleration_valid";
            f<<",protection_reason";
            f<<'\n'<<std::setprecision(12);
        },[](std::ostream& f,const StandLogRow& r) {
            f<<r.time<<','<<r.state<<','<<r.kp<<','<<r.kd<<','<<r.requests<<','<<r.motor_period_ns<<','<<r.wake_lateness_ns<<','<<r.feedback_age_ns;
            for(size_t i=0;i<N;++i)f<<','<<r.q[i]<<','<<r.target[i]<<','<<r.sent.joint[i].q
                <<','<<r.feedback.joints[i].dq<<','<<r.feedback.joints[i].tau<<','<<r.wire[i]
                <<','<<r.sent.motor[i].kp<<','<<r.sent.motor[i].kd;
            f<<','<<r.imu_receipt_age_ns<<','<<r.imu_sample_age_ns<<','<<r.feedback.imu_device_us
             <<','<<r.feedback.imu_sequence<<','<<r.feedback.imu_connected
             <<','<<r.battery.percentage<<','<<r.battery.age_seconds<<','<<r.battery.fresh
             <<','<<r.battery.latched<<','<<r.battery.phase<<','<<r.battery.lie_completed<<','<<r.lie_phase<<','<<r.lie_duration;
            for(const auto& t:r.sent.joint)f<<','<<t.dq;
            for(const auto& t:r.sent.joint)f<<','<<t.kp<<','<<t.kd;
            r.stand.write(f);r.lie_support.write(f);r.lie_estimate.write(f);r.lie_v3.write(f);for(double a:r.feedback.acceleration)f<<','<<a;f<<','<<r.feedback.acceleration_valid;
            auto reason=r.protection_reason;for(char& c:reason)if(c==','||c=='\n'||c=='\r')c=';';
            f<<','<<reason;
            f<<'\n';
        }){}
    bool push(const StandLogRow& r){return csv_.push(r);}
    uint64_t dropped()const{return csv_.dropped();}
    bool close(){return csv_.close();}
};
} // namespace d2

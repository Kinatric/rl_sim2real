#pragma once
#include "d2/rl31500.hpp"
#include "d2/async_csv.hpp"
#include <fstream>
#include <iomanip>
#include <thread>

namespace d2 {
struct RLLogRow {
    BatteryStatus battery;
    StandMotionLog stand;
    double time=0,latency=0,age=0,end_to_end=0;
    int64_t motor_period_ns=0,wake_lateness_ns=0,feedback_age_ns=0;
    int64_t imu_receipt_age_ns=0,imu_sample_age_ns=0;
    uint64_t epoch=0,sequence=0;bool transmitted=false;
    int64_t feedback_checked_ns=0;
    uint16_t transmitted_mask=0,damping_mask=0;
    std::string state,reason,input_source,input_gate,stop_reason;
    std::array<std::string,3> velocity_phase{},velocity_fallback{};
    std::string velocity_mode;
    std::string lie_phase="idle";
    LieSupportLog lie_support;LieEstimate lie_estimate;LiePhaseLog lie_v3;
    double lie_requested_at=0,lie_began=0,lie_duration=0,lie_plan_us=0,lie_release_at=-1;
    d2_sim::Pose target_acceleration{};
    std::array<double,3> command_acceleration{},velocity_planning_us{};
    std::array<unsigned long,3> velocity_fallback_count{},velocity_clamps{};
    int64_t input_stamp=0,joystick_reader_stamp=0,joystick_event_stamp=0;
    Snapshot feedback;std::array<double,3> requested{},applied{};
    d2_sim::Pose action{},raw{},policy_target{},wire{};StandCommands sent;
};
class RLLog {
    AsyncCsv<RLLogRow> csv_;
public:
    explicit RLLog(const std::filesystem::path& path):csv_(path,
        [](std::ostream& f) {
            f<<"time,state,protection_reason,transmitted,epoch,sequence,inference_ms,action_age_ms,end_to_end_ms,motor_period_ns,wake_lateness_ns,feedback_age_ns,requested_vx,requested_vy,requested_wz,cmd_vx,cmd_vy,cmd_wz,qw,qx,qy,qz,wx,wy,wz";
            for(auto name:JOINT_NAMES)for(auto suffix:{"_q","_dq","_tau","_temperature","_action","_policy_target","_raw_target","_sent_target","_sent_kp","_sent_kd","_motor_q","_motor_kp","_motor_kd"})f<<','<<name<<suffix;
            f<<",imu_receipt_age_ns,imu_sample_age_ns,imu_device_us,imu_sequence,imu_connected,transmitted_mask,damping_mask";
            for(auto name:JOINT_NAMES)f<<','<<name<<"_feedback_age_ns";
            f<<",input_source,input_stamp_ns,input_gate,stop_reason,velocity_phase_x,velocity_phase_y,velocity_phase_yaw,joystick_reader_stamp_ns,joystick_event_stamp_ns,wireless_link_status";
            f<<",velocity_mode,cmd_ax,cmd_ay,cmd_aw,velocity_plan_us_x,velocity_plan_us_y,velocity_plan_us_yaw,velocity_fallback_x,velocity_fallback_y,velocity_fallback_yaw,velocity_fallback_count_x,velocity_fallback_count_y,velocity_fallback_count_yaw,velocity_clamps_x,velocity_clamps_y,velocity_clamps_yaw";
            f<<",battery_soc,battery_age_s,battery_fresh,battery_latched,battery_phase,battery_lie_completed";
            f<<",lie_phase,lie_requested_at,lie_began,lie_duration,lie_plan_us,lie_release_at";
            for(auto name:JOINT_NAMES)for(auto suffix:{"_sent_dq","_target_ddq"})f<<','<<name<<suffix;
            StandMotionLog::header(f);LieSupportLog::header(f);LieEstimate::header(f);LiePhaseLog::header(f);f<<",imu_ax,imu_ay,imu_az,imu_acceleration_valid";
            f<<'\n'<<std::setprecision(12);
        },[](std::ostream& f,const RLLogRow& r) {
            auto reason=r.reason;for(char& x:reason)if(x==','||x=='\n'||x=='\r')x=';';
            f<<r.time<<','<<r.state<<','<<reason<<','<<r.transmitted<<','<<r.epoch<<','<<r.sequence<<','<<r.latency<<','<<r.age<<','<<r.end_to_end
             <<','<<r.motor_period_ns<<','<<r.wake_lateness_ns<<','<<r.feedback_age_ns;
            for(double x:r.requested)f<<','<<x;
            for(double x:r.applied)f<<','<<x;
            for(double x:r.feedback.quaternion)f<<','<<x;
            for(double x:r.feedback.gyro)f<<','<<x;
            for(size_t i=0;i<N;++i){const auto& s=r.feedback.joints[i];const auto& t=r.sent.joint[i];const auto& m=r.sent.motor[i];
                f<<','<<s.q<<','<<s.dq<<','<<s.tau<<','<<s.temperature<<','<<r.action[i]<<','<<r.policy_target[i]<<','<<r.raw[i]<<','<<t.q<<','<<t.kp<<','<<t.kd<<','<<r.wire[i]<<','<<m.kp<<','<<m.kd;
            }f<<','<<r.imu_receipt_age_ns<<','<<r.imu_sample_age_ns<<','<<r.feedback.imu_device_us
              <<','<<r.feedback.imu_sequence<<','<<r.feedback.imu_connected<<','<<r.transmitted_mask<<','<<r.damping_mask;
            for(const auto& s:r.feedback.joints)f<<','<<(r.feedback_checked_ns-s.stamp);
            f<<','<<r.input_source<<','<<r.input_stamp<<','<<r.input_gate<<','<<r.stop_reason;
            for(const auto& phase:r.velocity_phase)f<<','<<phase;
            f<<','<<r.joystick_reader_stamp<<','<<r.joystick_event_stamp<<",unknown";
            f<<','<<r.velocity_mode;
            for(double a:r.command_acceleration)f<<','<<a;
            for(double us:r.velocity_planning_us)f<<','<<us;
            for(const auto& reason:r.velocity_fallback)f<<','<<reason;
            for(auto n:r.velocity_fallback_count)f<<','<<n;
            for(auto n:r.velocity_clamps)f<<','<<n;
            f<<','<<r.battery.percentage<<','<<r.battery.age_seconds<<','<<r.battery.fresh
             <<','<<r.battery.latched<<','<<r.battery.phase<<','<<r.battery.lie_completed;
            f<<','<<r.lie_phase<<','<<r.lie_requested_at<<','<<r.lie_began<<','<<r.lie_duration<<','<<r.lie_plan_us<<','<<r.lie_release_at;
            for(size_t i=0;i<N;++i)f<<','<<r.sent.joint[i].dq<<','<<r.target_acceleration[i];
            r.stand.write(f);r.lie_support.write(f);r.lie_estimate.write(f);r.lie_v3.write(f);for(double a:r.feedback.acceleration)f<<','<<a;f<<','<<r.feedback.acceleration_valid;
            f<<'\n';
        }){}
    bool push(const RLLogRow& row){return csv_.push(row);}
    uint64_t dropped()const{return csv_.dropped();}
    bool close(){return csv_.close();}
};
} // namespace d2

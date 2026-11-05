#include "robot_core/hardware_interface.hpp"
#include <iostream>
#include <limits>
using namespace robot_core;
void check(bool value,const char* message) {if(!value) throw std::runtime_error(message);}
template<class F> void rejects(F action) {bool rejected=false;try {action();}catch(const std::invalid_argument&) {rejected=true;}check(rejected,"Invalid command was accepted");}
class FakeHardware:public HardwareInterfaceBase {
public:
    explicit FakeHardware(size_t count) {
        descriptor.model="test-only";
        for(size_t i=0;i<count;++i) descriptor.actuators.push_back({"actuator_"+std::to_string(i),
            i<12?ActuatorKind::leg_joint:ActuatorKind::wheel,
            i<12?std::vector<CommandMode>{CommandMode::position_pd,CommandMode::passive_damping}:
                 std::vector<CommandMode>{CommandMode::velocity,CommandMode::passive_damping}});
        validate_descriptor(descriptor);
    }
    const RobotDescriptor& describe() const override {return descriptor;}
    void prepare(const std::function<bool()>& cancelled={}) override {
        if(cancelled&&cancelled()) throw std::runtime_error("Cancelled");prepared=true;
    }
    void read_state(RobotState& s) override {
        check(s.actuators.size()==descriptor.actuators.size(),"State shape");
        for(size_t i=0;i<s.actuators.size();++i) s.actuators[i]={double(i),.1,.2,30,123456,0,2,true};
        s.transport_ok=true;s.imu.stamp_ns=123456;s.imu.orientation_valid=true;
    }
    void write_command(const RobotCommand& c,CommandResult& r) override {
        validate_command(descriptor,c,r);++writes;std::fill(r.accepted.begin(),r.accepted.end(),1);
        if(fail_last) r.accepted.back()=0;
    }
    bool stop() override {return stopped=true;}
    bool restore() override {return stopped;}
    std::string statistics() const override {return std::to_string(writes);}
    RobotDescriptor descriptor;int writes=0;bool prepared=false,stopped=false,fail_last=false;
};
int main() {try {
    for(size_t count:{12U,16U,20U}) {
        FakeHardware fake(count);HardwareInterfaceBase& hardware=fake;
        RobotCommand command(count);CommandResult result(count);RobotState state(count);
        for(size_t i=12;i<count;++i) command[i].mode=CommandMode::velocity;
        const auto* command_memory=command.data();const auto* result_memory=result.accepted.data();
        hardware.prepare();hardware.read_state(state);hardware.write_command(command,result);
        check(result.accepted.back()&&state.actuators.back().position==double(count-1),"Variable-sized hardware");
        fake.fail_last=true;hardware.write_command(command,result);check(!result.accepted.back(),"Per-actuator send failure");
        check(command.data()==command_memory&&result.accepted.data()==result_memory,"Buffers changed in control path");
        command[0].mode=CommandMode::velocity;rejects([&]{hardware.write_command(command,result);});
        command[0].mode=CommandMode::position_pd;command[0].position=std::numeric_limits<double>::quiet_NaN();
        rejects([&]{hardware.write_command(command,result);});command[0].position=0;
        auto shortened=command;shortened.pop_back();rejects([&]{hardware.write_command(shortened,result);});
        check(fake.writes==2,"Invalid batch reached transport");
        check(!hardware.restore(),"Restore before STOP should fail in fake");
        check(hardware.stop()&&hardware.restore(),"Lifecycle confirmation");
    }
    FakeHardware duplicate(16);duplicate.descriptor.actuators.back().id=duplicate.descriptor.actuators.front().id;
    rejects([&]{validate_descriptor(duplicate.describe());});
    std::cout<<"PASS: 12/16/20 actuators, wheel modes, invalid batches, per-actuator failure and lifecycle\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

#include "d2/config.hpp"
#include "d2/position_mapping.hpp"
#include <iostream>
#include <limits>

namespace {
int checks=0;
void require(bool value,const char* message) { ++checks; if(!value) throw std::runtime_error(message); }
void near(double a,double b,const char* message,double tolerance=1e-9) { require(std::abs(a-b)<tolerance,message); }
template<class F> void rejects(F f,const char* message) {
    bool failed=false; try { f(); } catch(const std::exception&) { failed=true; } require(failed,message);
}
double quantized_feedback(uint8_t id,double position) {
    auto frame=robstride::control(id,{position,0,0,0,0});
    frame.id=(2u<<24)|(unsigned(id)<<8);
    return robstride::decode(frame).position;
}
}
int main(int argc,char** argv) {
    try {
        require(argc==2,"usage: position_alignment_test hardware_stand_test.yaml");
        const auto config=d2::Config::load(argv[1],true,true);
        // Actual Type17 measurements, 2026-09-23 15:25:09 +08, after power cycle.
        const std::array<double,12> degrees{30.2197246053,105.2734461302,.0415032643,
            328.9306815968,254.3139794807,.0146484796,330.1147631913,188.3373983627,.0585931580,
            29.4165046042,164.6948351545,-.0659189161};
        const std::array<int,12> turns{0,0,0,1,1,0,1,0,0,0,1,0};
        const std::array<double,12> expected{17.7802754,62.2265539,-156.0415033,
            -16.9306816,61.8139795,-155.9853515,18.1147632,69.1626016,-156.0585932,
            -18.5834954,62.1948352,-156.0659189};
        constexpr double rad=robstride::PositionAlignment::turn/360;
        for(size_t i=0;i<12;++i) {
            const auto& m=config.joints[i]; const double raw=degrees[i]*rad;
            const double feedback=quantized_feedback(m.id,raw);
            d2::StartupPosition p; p.initialize(m,raw,feedback);
            require(p.turns()==turns[i],"startup selects expected per-bus/per-ID turn");
            const double q=p.joint_position(m,feedback);
            near(q,expected[i]*rad,"measured joint angle",.0004);
            require(m.accepts_feedback_position(q),"aligned pose inside unchanged feedback bounds");
            const auto command=m.to_motor({q,0,60,1.5,0});
            near(p.wire_position(command.position),feedback,"hold target equals actual feedback; no full-turn error");
            const auto desired=m.to_motor({i%3==0?0.:i%3==1?.8:-1.5,0,60,1.5,0});
            auto wire=desired; wire.position=p.wire_position(wire.position);
            (void)robstride::control(m.id,wire);
            near(wire.position-feedback,m.motor_position(m.joint_position(desired.position))-m.motor_position(q),
                 "PD position error is invariant under startup translation");
            require(wire.velocity==desired.velocity&&wire.kp==desired.kp&&wire.kd==desired.kd&&wire.torque==desired.torque,
                    "only position coordinate changes");
            require(!m.accepts_feedback_position(p.joint_position(m,feedback+robstride::PositionAlignment::turn)),
                    "runtime full-turn jump is NOT silently realigned");
            rejects([&]{p.initialize(m,raw,feedback);},"alignment cannot be reseeded while running");
            // A new process / another boot may choose the signed startup representation.
            const double next_raw=std::remainder(raw,robstride::PositionAlignment::turn);
            d2::StartupPosition reboot; reboot.initialize(m,next_raw,quantized_feedback(m.id,next_raw));
            near(reboot.joint_position(m,quantized_feedback(m.id,next_raw)),q,"new boot reselects coordinates",.0004);
            const double old_raw=raw-turns[i]*robstride::PositionAlignment::turn;
            d2::StartupPosition old; old.initialize(m,old_raw,quantized_feedback(m.id,old_raw));
            require(old.turns()==0,"original signed calibration remains valid");
            d2::StartupPosition different_feedback_ranges;
            different_feedback_ranges.initialize(m,raw+4*robstride::PositionAlignment::turn,feedback);
            require(different_feedback_ranges.turns()==p.turns(),"wire translation follows Type2, not Type17 turn count");
            near(different_feedback_ranges.wire_position(command.position),feedback,"different feedback ranges retain hold target");
            rejects([&]{d2::StartupPosition bad;bad.initialize(m,raw,feedback+.02);},"Type17/Type2 disagreement rejected");
            std::cout<<m.name<<" raw_deg="<<degrees[i]<<" turns="<<p.turns()<<" q_deg="<<q/rad<<'\n';
        }
        using A=robstride::PositionAlignment;
        {
            auto m=config.joints[5];
            m.check_transition_feedback_limits=true; // Test the enabled gate independently of the selected profile.
            const double q=-2.73594824046;
            const double raw=m.motor_position(q);
            require(m.feedback_tolerance==.06,"calf feedback tolerance is 0.06 rad");
            require(m.accepts_feedback_position(q),"measured folded pose inside enlarged feedback tolerance");
            d2::StartupPosition widened;
            widened.initialize(m,raw,quantized_feedback(m.id,raw));
            near(widened.joint_position(m,quantized_feedback(m.id,raw)),q,"strict startup accepts measured folded angle with 0.06 tolerance",.0004);
            for(double accepted:{m.hard_lower-.05,m.hard_upper+.05}) {
                require(m.accepts_feedback_position(accepted),"new 0.06 allowance accepts 0.05 feedback excursion");
                const double sample=m.motor_position(accepted);
                d2::StartupPosition aligned;aligned.initialize(m,sample,quantized_feedback(m.id,sample));
                near(aligned.joint_position(m,quantized_feedback(m.id,sample)),accepted,"new allowance selects consistent turn",.0004);
            }
            for(double outside:{m.hard_lower-m.feedback_tolerance-.001,m.hard_upper+m.feedback_tolerance+.001}) {
                require(!m.accepts_feedback_position(outside),"feedback beyond enlarged tolerance remains rejected");
                const double outside_raw=m.motor_position(outside);
                rejects([&]{d2::StartupPosition p;p.initialize(m,outside_raw,quantized_feedback(m.id,outside_raw));},"startup beyond enlarged tolerance rejected");
            }
            m.feedback_tolerance=.01; // Preserve the old-boundary regression independently of deployed settings.
            rejects([&]{d2::StartupPosition p;p.initialize(m,raw,quantized_feedback(m.id,raw));},"strict startup rejects measured folded pose");
            m.check_transition_feedback_limits=false;
            d2::StartupPosition p;p.initialize(m,raw,quantized_feedback(m.id,raw));
            near(p.joint_position(m,quantized_feedback(m.id,raw)),q,"disabled feedback gate keeps measured folded angle",.0004);
            near(p.wire_position(m.motor_position(q)),raw,"disabled feedback gate preserves motor coordinates");
            require(!m.accepts_feedback_position(q),"runtime bounds remain distinct from the transition setting");
            require(!m.accepts_feedback_position(NAN),"nonfinite feedback still rejected");
        }
        // The disabled calf gate accepts finite positions outside both old boundaries,
        // while keeping startup coordinate consistency and the other health checks.
        for(size_t calf:{2,5,8,11}) {
            auto m=config.joints[calf];m.check_transition_feedback_limits=false;
            for(double q:{m.hard_lower-.1,m.hard_upper+.1}) {
                const double raw=m.motor_position(q),feedback=quantized_feedback(m.id,raw);
                d2::StartupPosition p;p.initialize(m,raw,feedback);
                near(p.joint_position(m,feedback),q,"disabled calf gate preserves out-of-range measurement",.0004);
                near(p.wire_position(m.motor_position(p.joint_position(m,feedback))),feedback,"disabled gate preserves hold target");
                d2::Sensor s{q,0,0,25,1,0,2};
                require(d2::joint_health_fault(s,m,1,36,120,false)==0,"disabled calf runtime gate accepts excursion");
                require(d2::joint_health_fault(s,m,1,36,120,true)==4,"enabled calf runtime gate still rejects excursion");
                s.mode=0;
                require(d2::stopped_joint_error(s,m,1,120).empty(),"disabled calf gate permits stopped startup");
                s.mode=2;s.q=NAN;
                require(d2::joint_health_fault(s,m,1,36,120,false)==4,"nonfinite calf feedback remains rejected");
                s.q=q;s.flags=1;
                require(d2::joint_health_fault(s,m,1,36,120,false)==3,"motor faults remain rejected");
                s.flags=0;s.stamp=0;
                require(d2::joint_health_fault(s,m,1,36,120,false)==2,"missing calf feedback remains rejected");
                rejects([&]{d2::StartupPosition bad;bad.initialize(m,raw,feedback+.02);},"disabled gate retains Type17/Type2 cross-check");
            }
        }
        for(double side:{-.0001,.0001}) {
            const auto a=A::select(side,0,1,1,-1,1);
            const double reboot_raw=side<0?side+A::turn:side;
            const auto b=A::select(reboot_raw,0,1,1,-1,1);
            near(a.to_calibration(side),b.to_calibration(reboot_raw),"0/360 startup boundary");
        }
        const auto ratio=A::select(1.3+A::turn,.3,-1,2,-.8,.1);
        require(ratio.turns()==1,"external ratio and negative direction");
        near(-1*(ratio.to_calibration(1.3+A::turn)-.3)/2,-.5,"ratio feedback conversion");
        near(ratio.to_motor(.3-2*(-.5)),1.3+A::turn,"ratio command inverse");
        rejects([]{A::select(3,0,1,1,-1,1);},"no valid turn rejected");
        rejects([]{A::select(0,0,1,1,-4,4);},"ambiguous multi-turn window rejected");
        rejects([]{A::select(0,0,1,1,-3.14,3.14,.01);},"tolerance cannot introduce ambiguous window");
        rejects([]{A::select(std::numeric_limits<double>::quiet_NaN(),0,1,1,-1,1);},"NaN rejected");
        rejects([]{A::select(std::numeric_limits<double>::infinity(),0,1,1,-1,1);},"infinity rejected");
        rejects([]{A::select(0,0,0,1,-1,1);},"invalid direction rejected");
        rejects([]{A::select(0,0,1,0,-1,1);},"invalid ratio rejected");
        rejects([]{A().to_motor(0);},"no commands before alignment");
        auto m=config.joints[0];
        rejects([&]{d2::StartupPosition p;p.initialize(m,100,100);},"wire window overflow rejected");
        d2::StartupPosition p;p.initialize(m,.3,.3);
        rejects([&]{p.wire_position(20);},"outbound overflow rejected, never clipped");
        std::cout<<"PASS "<<checks<<" startup alignment checks; no hardware opened\n";
    } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}

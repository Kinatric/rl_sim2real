#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace d2 {
// Experimental v3.1. Distances are measured stop envelopes, never simulator
// truth at runtime. Unknown or sparsely sampled cells use the global envelope.
struct LieApproachSettings {
    bool continuous=false,binned=false;
    double soft_speed=.08,soft_off=.06,hard_speed=.18,min_scale=.25;
    double soft_margin=0,low_entry_scale=1,low_entry_gap=.015;
    std::array<double,24> distances{};
    std::array<unsigned,24> samples{};
    static int support_class(double kp,double kd){return kp>=38&&kd>=1.4?1:0;}
    static int height_class(double height){return height<.14?0:height<.24?1:2;}
    static int speed_class(double speed){return speed<=.05?0:speed<=.12?1:speed<=.25?2:speed<=.5?3:-1;}
    static int cell(double height,double speed,double kp,double kd){
        const int v=speed_class(speed);
        return v<0?-1:12*support_class(kp,kd)+4*height_class(height)+v;
    }
    double distance(double fallback,double height,double sigma,double speed,double kp,double kd,bool confident,int& selected)const{
        selected=-1;
        if(!binned||!confident||!std::isfinite(height)||!std::isfinite(speed)||speed<0||height<.06||height>.4)return fallback;
        // Across a height boundary, require coverage of both possible classes.
        double bound=0;
        for(double h:{height-3*sigma,height+3*sigma}){
            int c=cell(h,speed,kp,kd);
            if(c<0||samples[c]<3||distances[c]<=0){selected=-1;return fallback;}
            selected=c;bound=std::max(bound,distances[c]);
        }
        return bound;
    }
    void validate()const{
        for(double v:{soft_speed,soft_off,hard_speed,min_scale,low_entry_scale,low_entry_gap})if(!std::isfinite(v)||v<=0)throw std::runtime_error("Invalid continuous approach setting");
        if(soft_off>=soft_speed||soft_speed>=hard_speed||hard_speed>.3||min_scale>1)throw std::runtime_error("Invalid approach hysteresis/limits");
        if(!std::isfinite(soft_margin)||soft_margin<0||soft_margin>.1||low_entry_scale>1||low_entry_gap>.03)throw std::runtime_error("Invalid approach distance/entry cap");
        for(double d:distances)if(!std::isfinite(d)||d<0||d>.5)throw std::runtime_error("Invalid braking cell");
    }
};
struct LieApproach {
    double scale=1,soft_since=-1,last_replan=-1,recovery_until=0;
    unsigned soft_replans=0,stops=0;
    int brake_cell=-1;
    bool slow_latched=false;
    // Speed only decreases within one request, including after protective stops.
    bool soften(double now,const LieApproachSettings&s,double closing,bool near){
        if(!near||closing<s.soft_off){soft_since=-1;slow_latched=false;return false;}
        if(closing>s.soft_speed&&!slow_latched){soft_since=now;slow_latched=true;}
        if(!slow_latched||now-soft_since<.025||now-last_replan<.12||now<recovery_until)return false;
        const double next=std::max(s.min_scale,scale*std::clamp(s.soft_speed/std::max(closing,s.soft_speed),.8,1.));
        if(next>=scale-.01)return false;
        scale=next;last_replan=now;++soft_replans;return true;
    }
};
}

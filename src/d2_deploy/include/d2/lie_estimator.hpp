#pragma once
#include "d2/lie_geometry.hpp"
#include "d2/lie_approach.hpp"
#include <ostream>
#include <stdexcept>
namespace d2 {
struct LieV3Settings {
    LieApproachSettings continuous;
    bool estimator=true,approach=true,monitor=true,observe_only=false;
    double speed_scale=.4,margin=.02,latency=.04,brake_distance=.08;
    bool brake_calibrated=false,simulation_qualified=false;
    double height_noise=.008,velocity_noise=.06,accel_noise=1.5;
    double height_gate=.03,velocity_gate=.25,max_sigma=.015,coast_seconds=.05;
    double landing_gap=.015,landing_speed=.03;
    double probe_progress=-1; // simulation brake-envelope experiment only
    void validate()const{
        continuous.validate();
        for(double x:{speed_scale,margin,latency,brake_distance,height_noise,velocity_noise,accel_noise,height_gate,velocity_gate,max_sigma,coast_seconds,landing_gap,landing_speed})
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid lie v3 estimator/approach setting");
        if(speed_scale>1||margin>.1||latency>.2||brake_distance>.5||coast_seconds>.2||landing_gap>.03||landing_speed>.1||
            !std::isfinite(probe_progress)||probe_progress>1)throw std::runtime_error("Unsafe lie v3 setting");
    }
};
struct LieEstimate {
    bool initialized=false,valid=false,confident=false,near_ground=false;
    double height=0,velocity=0,bias=0,sigma=1,residual=0,last=-1,last_observation=-1;
    int feet=0;const char* reason="uninitialized";
    double body_clearance=0;
    std::array<double,4> clearance{},closing{},foot_residual{};
    lie_geometry::Sample geometry;
    std::array<double,9> covariance{.0001,0,0,0,.01,0,0,0,.25};
    void correct(int index,double value,double noise){
        const double innovation=value-(index==0?height:velocity),s=covariance[3*index+index]+noise*noise;
        std::array<double,3> k{};auto old=covariance;
        for(int i=0;i<3;++i)k[i]=old[3*i+index]/s;
        height+=k[0]*innovation;velocity+=k[1]*innovation;bias=std::clamp(bias+k[2]*innovation,-1.,1.);
        // Scalar Joseph update avoids loss of symmetry/positive covariance.
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)covariance[3*i+j]=old[3*i+j]-k[i]*old[3*index+j]-old[3*i+index]*k[j]+k[i]*k[j]*s;
    }
    void update(double now,const LieV3Settings&s,const std::array<double,12>&q,const std::array<double,12>&dq,
                const lie_geometry::Quat& r,const lie_geometry::Vec&gyro,const lie_geometry::Vec&accel,bool fresh,bool stable){
        valid=fresh;for(double x:r)valid&=std::isfinite(x);for(double x:gyro)valid&=std::isfinite(x);for(double x:accel)valid&=std::isfinite(x);
        for(double x:q)valid&=std::isfinite(x);for(double x:dq)valid&=std::isfinite(x);
        double norm=0;for(double x:r)norm+=x*x;valid&=std::abs(norm-1)<.02;
        if(!valid){confident=false;reason="invalid_feedback";return;}
        const double dt=last<0?.005:now-last;last=now;
        if(dt<0||dt>.02){initialized=confident=false;reason="time_gap";return;}
        geometry=lie_geometry::calculate(q,dq,r,gyro);
        std::array<double,4> heights{},speeds{};double floor_height=-geometry.body_bottom;
        for(int l=0;l<4;++l){heights[l]=.022-geometry.feet[l][2];speeds[l]=-geometry.feet_v[l][2];floor_height=std::max({floor_height,heights[l],-geometry.knee_bottom[l]});}
        if(!initialized){
            if(!stable){confident=false;reason="await_supported_stable_entry";return;}
            // Explicit flat-ground/supported-start assumption. Not a hanging detector.
            height=floor_height;velocity=0;bias=0;initialized=true;last_observation=now;
        }
        auto aw=lie_geometry::rotate(lie_geometry::unit(r),accel);double az=aw[2]-9.80665-bias;
        height+=velocity*dt+.5*az*dt*dt;velocity+=az*dt;
        std::array<double,9> A{1,dt,-.5*dt*dt,0,1,-dt,0,0,1},ap{},p{};
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)for(int k=0;k<3;++k)ap[3*i+j]+=A[3*i+k]*covariance[3*k+j];
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)for(int k=0;k<3;++k)p[3*i+j]+=ap[3*i+k]*A[3*j+k];
        p[0]+=std::pow(.5*s.accel_noise*dt*dt,2);p[4]+=std::pow(s.accel_noise*dt,2);p[8]+=1e-5*dt;covariance=p;
        feet=0;residual=0;double h=0,v=0;
        for(int l=0;l<4;++l){
            foot_residual[l]=heights[l]-height;residual=std::max(residual,std::abs(foot_residual[l]));
            int agrees=0;for(int k=0;k<4;++k)if(std::abs(heights[l]-heights[k])<s.height_gate&&std::abs(speeds[l]-speeds[k])<s.velocity_gate)++agrees;
            if(agrees>=2&&std::abs(foot_residual[l])<s.height_gate&&std::abs(speeds[l]-velocity)<s.velocity_gate){++feet;h+=heights[l];v+=speeds[l];}
        }
        reason="inertial_coast";
        if(feet>=2){correct(0,h/feet,s.height_noise);correct(1,v/feet,s.velocity_noise);last_observation=now;reason="feet_consensus";}
        double gap=height+geometry.body_bottom,surface_v=geometry.body_v;
        for(int l=0;l<4;++l)if(height+geometry.knee_bottom[l]<gap){gap=height+geometry.knee_bottom[l];surface_v=geometry.knee_v[l];}
        // Once the already-established plane is reached, accept a stationary
        // body/knee surface only with independent joint/IMU stability evidence.
        if(feet<2&&stable&&std::abs(gap)<s.landing_gap&&std::abs(velocity+surface_v)<s.landing_speed){
            correct(0,height-gap,s.height_noise*2);correct(1,-surface_v,s.velocity_noise);last_observation=now;reason="stationary_body_surface";
        }
        sigma=std::sqrt(std::max(0.,covariance[0]));confident=now-last_observation<=s.coast_seconds&&sigma<=s.max_sigma;
        near_ground=false;
        for(int l=0;l<4;++l){clearance[l]=height+geometry.knee_bottom[l];closing[l]=std::max(0.,-velocity-geometry.knee_v[l]);near_ground|=std::abs(clearance[l])<=s.landing_gap;}
        body_clearance=height+geometry.body_bottom;
        near_ground|=std::abs(body_clearance)<=s.landing_gap;
        if(!confident)reason="uncertain_support";
    }
    static void header(std::ostream& f){f<<",lie_est_height,lie_est_vz,lie_est_bias,lie_est_sigma,lie_est_confident,lie_est_feet,lie_est_reason";for(int l=0;l<4;++l)f<<",lie_clearance_"<<l<<",lie_closing_"<<l;f<<",lie_body_clearance,lie_near_ground";}
    void write(std::ostream& f)const{f<<','<<height<<','<<velocity<<','<<bias<<','<<sigma<<','<<confident<<','<<feet<<','<<reason;for(int l=0;l<4;++l)f<<','<<clearance[l]<<','<<closing[l];f<<','<<body_clearance<<','<<near_ground;}
};
}

#pragma once
#include <array>
#include <algorithm>
#include <cmath>
namespace d2::lie_geometry {
using Vec=std::array<double,3>;
using Quat=std::array<double,4>;
inline Vec add(Vec a,const Vec& b){for(int i=0;i<3;++i)a[i]+=b[i];return a;}
inline Vec scale(Vec a,double s){for(auto& x:a)x*=s;return a;}
inline Vec cross(const Vec&a,const Vec&b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline Quat mul(const Quat&a,const Quat&b){return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};}
inline Quat unit(Quat r){double n=0;for(auto x:r)n+=x*x;for(auto& x:r)x/=std::sqrt(n);return r;}
inline Vec rotate(const Quat&r,const Vec&v){auto a=mul(mul(r,{0,v[0],v[1],v[2]}),{r[0],-r[1],-r[2],-r[3]});return {a[1],a[2],a[3]};}
struct Frame {
    Vec p{},v{},w{};Quat r{1,0,0,0};
    void child(const Vec& offset,const Quat& fixed,double q,double dq){
        auto d=rotate(r,offset);p=add(p,d);v=add(v,cross(w,d));
        r=mul(r,unit(fixed));w=add(w,scale(rotate(r,{0,0,1}),dq));
        r=mul(r,{std::cos(q/2),0,0,std::sin(q/2)});
    }
    Vec point(Vec offset)const{return add(p,rotate(r,offset));}
    Vec speed(Vec offset)const{return add(v,cross(w,rotate(r,offset)));}
};
struct Sample {std::array<Vec,4> feet{},feet_v{},knees{};std::array<double,4> knee_bottom{},knee_v{};double body_bottom=0,body_v=0;};
}
#include "d2/lie_geometry_data.hpp"
namespace d2::lie_geometry {
inline Sample calculate(const std::array<double,12>&q,const std::array<double,12>&dq,const Quat&r,const Vec&gyro){
    Sample s;
    auto wr=unit(r);auto w=rotate(wr,gyro);
    for(int l=0;l<4;++l){
        const auto& m=legs[l];Frame f;f.r=wr;f.w=w;
        const std::array<FixedFrame,3> parts{m.hip,m.thigh,m.calf};
        for(int j=0;j<3;++j)f.child(parts[j].p,parts[j].r,q[3*l+j],dq[3*l+j]);
        s.feet[l]=f.point(m.foot);s.feet_v[l]=f.speed(m.foot);s.knees[l]=f.point(m.knee);
        const auto axis=rotate(mul(f.r,unit(m.knee_r)),{0,0,1});
        // Support point of the *cylinder*, not its joint origin. Its vertical
        // velocity is the envelope derivative, including changing orientation.
        const double az=axis[2],rad=std::sqrt(std::max(0.,1-az*az));
        const double extent=.06*std::abs(az)+.013*rad;
        const double da=cross(f.w,axis)[2];
        const double de=.06*(az>0?1:az<0?-1:0)*da-(rad>1e-8?.013*az*da/rad:0);
        s.knee_bottom[l]=s.knees[l][2]-extent;s.knee_v[l]=f.speed(m.knee)[2]-de;
    }
    // base_body box, rotated 90 degrees about body Z in the source model.
    auto center=rotate(wr,{0,0,.0175});double extent=0,de=0;
    for(int j=0;j<3;++j){Vec e{};e[j]=1;auto axis=rotate(wr,e);double h=j==0?.138:j==1?.1:.057;extent+=h*std::abs(axis[2]);de+=h*(axis[2]>0?1:axis[2]<0?-1:0)*cross(w,axis)[2];}
    s.body_bottom=center[2]-extent;s.body_v=cross(w,center)[2]-de;return s;
}
}

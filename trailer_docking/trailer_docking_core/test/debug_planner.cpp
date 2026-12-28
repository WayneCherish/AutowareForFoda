#include <iostream>
#include <cmath>
#include "trailer_docking_core/planner.hpp"
#include "trailer_docking_core/kinematics.hpp"
using namespace trailer_docking;
int main(){
  Config cfg;
  State s; s.x=0; s.y=0; s.theta=0; s.beta=0;
  HitchPose h; h.valid=true; h.confidence=.95; h.x=-5; h.y=.3; h.z=0; h.roll=h.pitch=h.yaw=0; h.d_center=std::hypot(5,.3); h.status=HitchPose::Status::FAR;
  double d,b; hitchRelativePose(s,h,d,b);
  std::cout<<"start dist="<<d<<" bearing="<<b<<"\n";
  State cur=s; double t=0;
  for(int i=0;i<150;i++){
    hitchRelativePose(cur,h,d,b);
    bool aligned=(d<cfg.align_dist && std::fabs(b)<cfg.align_yaw_tol);
    double delta=0,v=-cfg.v_reverse_max;
    if(d<2){v=-cfg.v_creep;delta=-b*.5;delta=std::max(-.6,std::min(.6,delta));}
    cur=stepKinematics(cur,delta,v,cfg,cfg.dt); t+=cfg.dt;
    if(i<15 || i%10==0) std::cout<<"i="<<i<<" d="<<d<<" bearing="<<b<<" delta="<<delta<<" v="<<v<<" x="<<cur.x<<" y="<<cur.y<<" theta="<<cur.theta<<" beta="<<cur.beta<<" safe="<<isBetaSafe(cur,cfg)<<" aligned="<<aligned<<"\n";
    if(aligned){std::cout<<"aligned at "<<i<<"\n";return 0;}
    if(!isBetaSafe(cur,cfg)){std::cout<<"unsafe at "<<i<<" beta="<<cur.beta<<"\n";return 1;}
  }
  return 2;
}

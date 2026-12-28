#include <iostream>
#include <cmath>
#include "trailer_docking_core/kinematics.hpp"
using namespace trailer_docking;
static double wrap(double a){while(a>M_PI)a-=2*M_PI;while(a<=-M_PI)a+=2*M_PI;return a;}
int main(){
  Config cfg; State s; double hitch_x=-5,hitch_y=.3;
  for(int sign=-1;sign<=1;sign+=2){
    s={0,0,0,0}; bool unsafe=false; int aligned=-1;
    for(int i=0;i<300;i++){
      double dx=hitch_x-s.x,dy=hitch_y-s.y; double d=std::hypot(dx,dy); double b=wrap(std::atan2(dy,dx)-s.theta);
      bool al=d<cfg.align_dist && std::fabs(b)<cfg.align_yaw_tol;
      double delta=0,v=-cfg.v_reverse_max;
      if(d<2){v=-cfg.v_creep;delta=sign*b*.5;delta=std::max(-.6,std::min(.6,delta));}
      s=stepKinematics(s,delta,v,cfg,cfg.dt);
      if(al){aligned=i;break;}
      if(!isBetaSafe(s,cfg)){unsafe=true;break;}
    }
    std::cout<<"sign="<<sign<<" aligned="<<aligned<<" unsafe="<<unsafe<<" final x="<<s.x<<" y="<<s.y<<" theta="<<s.theta<<" beta="<<s.beta<<"\n";
  }
}

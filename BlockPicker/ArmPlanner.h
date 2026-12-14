#pragma once
#include "Kinematics.h"

static bool airPose(const Pose &p) {
  return legal(p) && aboveTable(p);
}
static Pose interpolatePose(const Pose &a,const Pose &b,float f) {
  Pose p;
  for(uint8_t i=0;i<4;i++) p.q[i]=a.q[i]+f*(b.q[i]-a.q[i]);
  return p;
}
// Sample the joint path to check servo limits and modeled clearance.
static bool airPath(const Pose &a,const Pose &b,bool (*stop)()) {
  uint16_t n=(uint16_t)ceilf(maxJointDelta(a,b)/PATH_SAMPLE_DEG);
  if(!n)n=1;
  for(uint16_t k=0;k<=n;k++) {
    if(!(k%16) && stop && stop())return false;
    if(!airPose(interpolatePose(a,b,(float)k/n)))return false;
  }
  return true;
}
static bool validTarget(const Point &x) {
  return isfinite(x.x)&&isfinite(x.y)&&isfinite(x.z)&&x.z>=MIN_TCP_Z_MM;
}

// Find limiting pitches analytically. A grid alone can miss a fully extended
// arm or a very narrow feasible interval near a mechanical stop.
struct Angles {
  float v[40];
  uint8_t count=0;
  void add(float a) {
    a=fmodf(a+720,360);
    if(!isfinite(a)||count>=40)return;
    uint8_t i=count++;
    while(i && v[i-1]>a){ v[i]=v[i-1]; --i; }
    v[i]=a;
  }
  // End of a two-link chain: first link length L, final length M.
  // offset is tool pitch minus the final composite link's direction.
  void triangle(float r,float h,float L,float M,float offset=0) {
    float d=hypotf(r,h);
    if(d<0.0001f || M<0.0001f)return;
    float c=(d*d+M*M-L*L)/(2*d*M);
    if(fabsf(c)>1.00001f)return;
    float mid=toDeg(atan2f(h,r))+offset;
    float spread=toDeg(acosf(fminf(1,fmaxf(-1,c))));
    add(mid+spread);add(mid-spread);
  }
  void limits(float r,float h) {
    const float A=UPPER_ARM_MM,B=FOREARM_MM,C=TOOL_MM;
    for(uint8_t i=0;i<3;i++) {
      const int *u=i?MAX_PULSE_US:MIN_PULSE_US;
      float a=toRad(angleOf(1,u[1]));
      float b=i==2?0:toRad(angleOf(2,u[2]));
      float w=i==2?0:toRad(angleOf(3,u[3]));
      if(i!=2)triangle(r-A*cosf(a),h-A*sinf(a),B,C);
      triangle(r,h,hypotf(A+B*cosf(b),B*sinf(b)),C);
      float dx=C+B*cosf(w),dy=B*sinf(w);
      triangle(r,h,A,hypotf(dx,dy),toDeg(atan2f(dy,dx)));
    }
  }
};

struct Plan { Pose goal,via; bool useVia; };
struct Search {
  Point x;
  Pose start;
  bool (*stop)();
  float best;
  Plan result;
  bool test(float pitch) {
    if(stop && stop())return false;
    Pose options[4];
    uint16_t n=solutionsAt(x,pitch,options,4);
    for(uint8_t i=0;i<n && i<4;i++) {
      Pose p=options[i];
      if(hypotf(x.x,x.y)<0.001f)p.q[0]=start.q[0];
      if(!airPose(p))continue;
      // Prefer downward tools and the previous up/up configuration, while
      // discouraging large flips and solutions exactly at mechanical limits.
      float score=maxJointDelta(start,p)*0.35f+50*(1+sinf(toRad(pitch)));
      if(p.q[2]>0.01f)score+=16;
      if(p.q[3]<-0.01f)score+=10;
      for(uint8_t j=1;j<4;j++){
        float u=pulseOf(j,p.q[j]);
        if(u<MIN_PULSE_US[j]+20 || u>MAX_PULSE_US[j]-20)score+=4;
      }
      if(score>=best)continue;
      bool via=false;
      Pose mid=interpolatePose(start,p,0.5f);
      // Avoid a lateral sweep with the tool on the tabletop.
      bool sweep=x.z<1 && forward(start).z<1 && distance(forward(start),x)>0.1f;
      if(sweep || !airPath(start,p,stop)) {
        if(score+100>=best)continue;
        Pose upright={{start.q[0],90,0,0}};
        for(uint8_t k=1;k<=4;k++) {
          mid=interpolatePose(interpolatePose(start,p,0.5f),upright,k*0.25f);
          if(forward(mid).z<20)continue;
          if(airPath(start,mid,stop)&&airPath(mid,p,stop)){via=true;break;}
        }
        if(!via)continue;
        score+=100;
      }
      best=score;
      result.goal=p;result.via=mid;result.useVia=via;
    }
    return true;
  }
};

// Used by manual CHECK and MOVE. Automatic cycles use Cycle.h instead.
static bool choosePose(const Point &x,const Pose &start,Plan &plan,bool (*stop)()=nullptr) {
  if(!validTarget(x)||!airPose(start))return false;
  float r=hypotf(x.x,x.y),h=x.z+toolZOffset-BASE_HEIGHT_MM;
  if(hypotf(r,h)>UPPER_ARM_MM+FOREARM_MM+TOOL_MM+0.001f)return false;
  if(distance(forward(start),x)<0.001f){
    plan.goal=start;plan.useVia=false;return true;
  }
  Search s;
  s.x=x;s.start=start;s.stop=stop;s.best=1e9f;
  Angles a;
  a.add(-90);a.add(90);a.add(pitchOf(start));
  if(x.z+toolZOffset<=TOOL_MM) {
    float edge=toDeg(asinf((x.z+toolZOffset)/TOOL_MM));
    a.add(edge);a.add(180-edge); // wrist center at table height
  }
  if(x.y>=0)a.limits(r,h);
  if(x.y<=0 && r>0)a.limits(-r,h);
  for(uint8_t i=0;i<a.count;i++) {
    float next=i+1<a.count?a.v[i+1]:a.v[0]+360;
    if(!s.test(a.v[i]))return false;
    if(next-a.v[i]>0.0001f && !s.test((a.v[i]+next)*0.5f))return false;
  }
  // Supplement the analytic candidates for path feasibility and ranking.
  for(int p=-180;p<180;p+=5)if(!s.test(p))return false;
  if(s.best>=1e9f)for(int p=-180;p<180;p++)if(p%5 && !s.test(p))return false;
  if(s.best>=1e9f || (stop && stop()))return false;
  plan=s.result;return true;
}

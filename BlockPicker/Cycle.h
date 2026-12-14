#pragma once
#include "ArmPlanner.h"

// Plan in closed-tip coordinates throughout. With the jaws open the same
// joint poses are commanded; closing must not lower the model a second time.
// Camera reports unadjusted cube centers. Apply this trim only once.
constexpr float PICK_DX=10.0f, PICK_DY=20.0f, PICK_DZ=-10.0f;
// Additional rightward pickup correction in mm, based on untrimmed camera X.
// Keep the center and left side unchanged. Cap beyond the measured blue cube.
constexpr float RIGHT_TRIM_MM=12.5f;
static float rightTrim(float x){
  if(x<=0.0f)return 0.0f;
  if(x>=88.0f)return RIGHT_TRIM_MM;
  return RIGHT_TRIM_MM*(x/88.0f);
}
constexpr float GRASP_Z=12.5f+PICK_DZ, RELEASE_Z=14.5f, LIFT_MM=60;
static_assert(GRASP_Z>=0, "Grasp below table");
const uint8_t STEPS=6;
// q[0] is the grasp or release pose; q[STEPS] is the hover pose.
struct Column {Pose q[STEPS+1];};
struct Cycle {Column pick,drop; Pose home;};

// Check sampled poses against the minimum tip height for this segment.
static bool segmentOK(const Pose &a,const Pose &b,float floorZ,bool (*stop)()){
  int n=1+(int)ceilf(maxJointDelta(a,b)/PATH_SAMPLE_DEG);
  for(int i=0;i<=n;i++){
    if(i%16==0 && stop())return false;
    Pose p=interpolatePose(a,b,float(i)/n);
    if(!airPose(p)||forward(p).z<floorZ-0.01f)return false;
  }
  return true;
}

// Solve each vertical column on a continuous elbow branch, preferring
// vertical fingers. Reject large jumps, and only use front-facing yaw.
static bool column(float x,float y,float z,float lift,const Pose &from,Column &out,bool (*stop)()){
  if(y<=0 || hypotf(x,y)>UPPER_ARM_MM+FOREARM_MM+TOOL_MM)return false;
  float yaw=toDeg(atan2f(x,y));
  // Start vertical, then try both directions in 5-degree steps up to 35 degrees.
  for(int k=0;k<=14;k++){
    int pitch=-90+((k+1)/2)*(k%2?5:-5);
    for(int branch=0;branch<2;branch++){
      bool ok=true;
      for(int i=STEPS;i>=0;i--){
        if(stop())return false;
        Point t={x,y,z+lift*i/STEPS};
        Pose options[4];
        int n=solutionsAt(t,pitch,options,4);
        bool found=false;
        for(int j=0;j<n && j<4;j++){
          Pose &q=options[j];
          if(fabsf(q.q[0]-yaw)>0.01f || !airPose(q))continue;
          if(branch?q.q[2]<-0.01f:q.q[2]>0.01f)continue;
          const Pose &prev=i==STEPS?from:out.q[i+1];
          if(i<STEPS && maxJointDelta(prev,q)>22)continue;
          if(!segmentOK(prev,q,i==STEPS?45.0f:z-0.5f,stop))continue;
          out.q[i]=q;found=true;break;
        }
        if(!found){ok=false;break;}
      }
      if(ok)return true;
    }
  }
  return false;
}
static bool buildCycle(Cycle &c,const float *xy,const Pose &start,bool (*stop)()){
  c.home=start;
  // Check the drop exclusion radius before and after pickup correction.
  if(hypotf(xy[0]-xy[2],xy[1]-xy[3])<55)return false;
  const float px=xy[0]+PICK_DX+rightTrim(xy[0]), py=xy[1]+PICK_DY;
  if(hypotf(px-xy[2],py-xy[3])<55)return false;
  // Keep original hover height while lowering the bottom of the approach.
  if(!column(px,py,GRASP_Z,LIFT_MM-PICK_DZ,start,c.pick,stop))return false;
  // Check the transfer into the drop column, plus the return to the start.
  if(!column(xy[2],xy[3],RELEASE_Z,LIFT_MM,c.pick.q[STEPS],c.drop,stop))return false;
  return segmentOK(c.drop.q[STEPS],start,45,stop);
}

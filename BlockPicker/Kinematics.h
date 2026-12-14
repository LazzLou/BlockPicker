#pragma once
#include "ArmConfig.h"
#include <math.h>

static float toRad(float x) { return x * 0.017453292519943295f; }
static float toDeg(float x) { return x * 57.29577951308232f; }
static float pitchOf(const Pose &p) { return p.q[1]+p.q[2]+p.q[3]; }
// Convert between commanded pulses and modeled joint angles.
static float angleOf(uint8_t i,float us) {
  float slope=us<=REF_US[i]?DEG_PER_US_LOW[i]:DEG_PER_US_HIGH[i];
  return REF_DEG[i]+(us-REF_US[i])*slope;
}
static float pulseOf(uint8_t i,float q) {
  float delta=q-REF_DEG[i];
  float lowDelta=delta/DEG_PER_US_LOW[i];
  return REF_US[i]+(lowDelta<=0?lowDelta:delta/DEG_PER_US_HIGH[i]);
}
static bool legal(const Pose &p) {
  for (uint8_t i=0;i<4;i++) {
    float u=pulseOf(i,p.q[i]);
    if (!isfinite(u) || u<MIN_PULSE_US[i]-0.01f || u>MAX_PULSE_US[i]+0.01f) return false;
  }
  return true;
}
static Pose fromPulses(const float *u) {
  Pose p;
  for(uint8_t i=0;i<4;i++) p.q[i]=angleOf(i,u[i]);
  return p;
}
// Find the tip in the arm plane, then rotate that plane by the base yaw.
static Point forward(const Pose &p) {
  float a=toRad(p.q[1]), b=toRad(p.q[1]+p.q[2]);
  float t=toRad(pitchOf(p)), yaw=toRad(p.q[0]);
  float r=UPPER_ARM_MM*cosf(a)+FOREARM_MM*cosf(b)+TOOL_MM*cosf(t);
  Point x={r*sinf(yaw),r*cosf(yaw),BASE_HEIGHT_MM+UPPER_ARM_MM*sinf(a)+FOREARM_MM*sinf(b)+TOOL_MM*sinf(t)-toolZOffset};
  return x;
}
static float distance(const Point &a,const Point &b) {
  return sqrtf((a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y)+(a.z-b.z)*(a.z-b.z));
}
static float maxJointDelta(const Pose &a,const Pose &b) {
  float m=0;
  for(uint8_t i=0;i<4;i++) m=fmaxf(m,fabsf(a.q[i]-b.q[i]));
  return m;
}
// Reject a link crossing the vertical pedestal axis below the shoulder.
// This models zero thickness, not the real diameter of the base.
static bool crossesPost(float r1,float z1,float r2,float z2) {
  if(z1>BASE_HEIGHT_MM && z2>BASE_HEIGHT_MM)return false;
  if((r1>0 && r2>0)||(r1<0 && r2<0))return false;
  if(fabsf(r2-r1)<0.0001f)return true;
  return z1-r1*(z2-z1)/(r2-r1)<=BASE_HEIGHT_MM;
}
// It is NOT collision checking for brackets, fingers, cables, base or objects.
static bool aboveTable(const Pose &p) {
  float z2=BASE_HEIGHT_MM+UPPER_ARM_MM*sinf(toRad(p.q[1]));
  float z3=z2+FOREARM_MM*sinf(toRad(p.q[1]+p.q[2]));
  float tip=z3+TOOL_MM*sinf(toRad(pitchOf(p)));
  // One micron of numeric tolerance at contact, not a negative target.
  if(z2<0 || z3< -0.001f || tip-toolZOffset<MIN_TCP_Z_MM-0.001f)return false;
  if(z3>BASE_HEIGHT_MM && tip>BASE_HEIGHT_MM)return true;
  float r2=UPPER_ARM_MM*cosf(toRad(p.q[1]));
  float r3=r2+FOREARM_MM*cosf(toRad(p.q[1]+p.q[2]));
  float rt=r3+TOOL_MM*cosf(toRad(pitchOf(p)));
  return !crossesPost(r2,z2,r3,z3) && !crossesPost(r3,z3,rt,tip);
}
// For fixed pitch, enumerate two radial/base branches and +/- elbow branches.
// Joint turn equivalents are filtered by the calibrated pulse limits.
// Origin yaw is singular: choose yaw 0 as a representative, not all yaw values.
static uint16_t solutionsAt(const Point &x,float pitch,Pose *out,uint8_t capacity) {
  uint16_t count=0;
  if (!isfinite(x.x)||!isfinite(x.y)||!isfinite(x.z)||!isfinite(pitch)) return 0;
  float radius=hypotf(x.x,x.y);
  float yaw0=radius<0.001f?0:toDeg(atan2f(x.x,x.y));
  for(uint8_t radial=0;radial<2;radial++) {
    if(radius<0.001f && radial) continue;
    // With the calibrated +/-90 base, only the signed radius matching
    // the target half-plane is possible. At Y=0 both may work.
    if(radius>=0.001f && (radial?x.y>0:x.y<0))continue;
    float signedR=radial?-radius:radius;
    float yaw=yaw0+(radial?180:0);
    // Subtract the tool from the target to find the wrist position.
    float rw=signedR-TOOL_MM*cosf(toRad(pitch));
    float zw=x.z+toolZOffset-BASE_HEIGHT_MM-TOOL_MM*sinf(toRad(pitch));
    // Use the cosine rule for the two elbow configurations.
    float d=(rw*rw+zw*zw-UPPER_ARM_MM*UPPER_ARM_MM-FOREARM_MM*FOREARM_MM)/(2*UPPER_ARM_MM*FOREARM_MM);
    if(d < -1.000001f || d > 1.000001f) continue;
    d=fmaxf(-1,fminf(1,d));
    float bend=toDeg(acosf(d));
    for(uint8_t e=0;e<2;e++) {
      if(e && (bend<0.0001f || fabsf(bend-180)<0.0001f)) continue;
      float b=e?-bend:bend;
      float a=toDeg(atan2f(zw,rw)-atan2f(FOREARM_MM*sinf(toRad(b)),UPPER_ARM_MM+FOREARM_MM*cosf(toRad(b))));
      // Listed servos span less than 360 deg, so at most one equivalent per joint.
      Pose p; float raw[4]={yaw,a,b,pitch-a-b}; bool valid=true;
      for(uint8_t j=0;j<4;j++) {
        bool found=false;
        for(int8_t k=-2;k<=2;k++) {
          float q=raw[j]+360.0f*k, u=pulseOf(j,q);
          if(u>=MIN_PULSE_US[j]-0.01f && u<=MAX_PULSE_US[j]+0.01f) { p.q[j]=q;found=true;break; }
        }
        if(!found) { valid=false;break; }
      }
      if(!valid || !legal(p) || distance(forward(p),x)>0.5f) continue;
      bool duplicate=false;
      for(uint16_t j=0;j<count && j<capacity;j++) if(maxJointDelta(p,out[j])<0.001f) duplicate=true;
      if(duplicate) continue;
      if(count<capacity) out[count]=p;
      ++count;
    }
  }
  return count;
}

#pragma once
#include "flip_core.h"
#include "scenario.h"
#include <string.h>
#include <math.h>
// Synthetic closed-loop plant for the STM32 bench. No physical I/O.
#include "guard.h"
#include "bowl_limits.h"
typedef struct {
  float p[3],v[3],q[4],w[3],s[4],last[4],command[4];
  float xy,xy2,att[3],peakRoll,lowest,highest,cmd[49];
  float peakRadius,peakStep,firstStep;
  unsigned limits;
} Twin29;
static Twin29 sim;
static float sq(float x){return x*x;}
static void matrix(const float *q,float r[3][3]){
  const float x=q[0],y=q[1],z=q[2],w=q[3];
  r[0][0]=1-2*(y*y+z*z);r[0][1]=2*(x*y-z*w);r[0][2]=2*(x*z+y*w);
  r[1][0]=2*(x*y+z*w);r[1][1]=1-2*(x*x+z*z);r[1][2]=2*(y*z-x*w);
  r[2][0]=2*(x*z-y*w);r[2][1]=2*(y*z+x*w);r[2][2]=1-2*(x*x+y*y);
}
static void advanceQuaternion(const float *q,const float *a,const float *b,float dt,float *out){
  float x=(a[0]+b[0])*.25f*dt,y=(a[1]+b[1])*.25f*dt,z=(a[2]+b[2])*.25f*dt;
  // Small-angle quaternion exponential at the midpoint body rate.
  float t=x*x+y*y+z*z,w=1-.5f*t;
  x*=1-t/6;y*=1-t/6;z*=1-t/6;
  out[0]=w*q[0]+x*q[3]+z*q[1]-y*q[2];
  out[1]=w*q[1]+y*q[3]+x*q[2]-z*q[0];
  out[2]=w*q[2]+z*q[3]+y*q[0]-x*q[1];
  out[3]=w*q[3]-x*q[0]-y*q[1]-z*q[2];
  float s=1/sqrtf(sq(out[0])+sq(out[1])+sq(out[2])+sq(out[3]));
  for(int j=0;j<4;j++)out[j]*=s;
}
static void bodyVel(float r[3][3],float *v){
  for(int j=0;j<3;j++)v[j]=r[0][j]*sim.v[0]+r[1][j]*sim.v[1]+r[2][j]*sim.v[2];
}
static float force29(float s){return s*(-.0433191f+s*(.56176458f-.23009526f*s));}
static void plantStep(void){
  const float *p=bodyCoeffs[0];
  float s[4],w[3],r[3][3],v[3],thrust=0;
  matrix(sim.q,r);bodyVel(r,v);
  for(int j=0;j<4;j++){
    float t=sim.command[j]*p[6+j];
    s[j]=t+(sim.s[j]-t)*initial[3][j];
    thrust+=.5f*(force29(s[j])+force29(sim.s[j]));
  }
  for(int j=0;j<3;j++){
    float rotor=.5f*(mix26(sim.s,j,1)+mix26(s,j,1));
    float air=j==0?v[1]:(j==1?-v[0]:0);
    float a=rotor*p[j]+p[3+j]+air*p[16+j]+p[19+j]*sim.w[j]+priorTerm26(sim.w,j);
    w[j]=sim.w[j]+.002f*a;
  }
  w[2]+=3*(mix26(s,2,0)-mix26(sim.s,2,0));
  float qm[4],qn[4];
  advanceQuaternion(sim.q,sim.w,w,.001f,qm);
  advanceQuaternion(sim.q,sim.w,w,.002f,qn);
  matrix(qm,r);
  for(int j=0;j<3;j++){
    float a=r[j][2]*(thrust/TEST_MASS)-(j==2?9.81f:0);
    sim.p[j]+=.002f*(sim.v[j]+.001f*a);sim.v[j]+=.002f*a;
  }
  memcpy(sim.s,s,sizeof s);memcpy(sim.q,qn,sizeof qn);memcpy(sim.w,w,sizeof w);
}

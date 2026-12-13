#pragma once
#include <stdint.h>
#include "train26.h"
#include <stdbool.h>
#include <math.h>
#include <string.h>
// Natural motor order M1..M4, mechanical angular velocity divided by 2900 rad/s.
// Coefficients fitted to the Busetto training flights only.
static const float signs26[3][4]={{-1,-1,1,1},{-1,1,1,-1},{-1,1,-1,1}};

static const float cross26[3]={-.48f,.50f,-.06f};
static inline float clamp26(float x,float lo,float hi){return fminf(hi,fmaxf(lo,x));}
typedef struct { float xx,xu,uu,xy,uy,a,beta,gain,lag; } Rotor26;
typedef struct {
 Rotor26 motor[4];
 float speed[4],rate[3],theta[3][4],P[3][4][4];
 float f[3],vel[2],w0[3],elapsed,spin;unsigned len;
 uint32_t last,n,valid,motorN,miss;
} Id26;
static inline void reset26(Id26 *s){
 memset(s,0,sizeof *s);
 for(int i=0;i<4;i++){
  s->motor[i].gain=1.f;s->motor[i].lag=.05f;s->motor[i].beta=.18126925f;
 }
 memcpy(s->theta,prior26,sizeof prior26);
 for(int j=0;j<3;j++)for(int i=0;i<4;i++)
    s->P[j][i][i]=i==3?.2f:(i==0?.12f:.04f);
}
static inline float mix26(const float v[4],int j,int squared){
 float r=0;
 for(int i=0;i<4;i++)r+=signs26[j][i]*v[i]*(squared?v[i]:1.f);
 return r;
}
// x=command - previous speed. Fit delta = beta*x + gamma*command.
// beta=1-exp(-dt/tau), gamma=beta*(gain-1). Prior centered at 50 ms.
static inline void motor26(Rotor26 *a,float u,float start,float end,float t){
 float x=u-start,y=(end-start)*(.01f/t)-.18126925f*x;
 a->xx+=x*x;a->xu+=x*u;a->uu+=u*u;a->xy+=x*y;a->uy+=u*y;
 float m=a->xx+.025f,n=a->uu+.25f,z=m*n-a->xu*a->xu;
 float b=clamp26(.18126925f+(a->xy*n-a->uy*a->xu)/z,.055f,.535f);
 float gamma=(a->uy-a->xu*(b-.18126925f))/n;
 a->beta=b;a->gain=clamp26(1+gamma/b,.65f,1.4f);a->lag=-.01f/log1pf(-b);
}
static inline float priorTerm26(const float w[3],int j){
 return cross26[j]*w[(j+1)%3]*w[(j+2)%3];
}
// Three-sample impulse regression, updated after scoring each interval.
// Effective torque scale, body-frame velocity, angular drag, trim acceleration.
static inline void body26(Id26 *s,int axis,const float x[4],float y){
 float (*P)[4]=s->P[axis],*a=s->theta[axis];
 float v[4]={0},den=1.f;
 for(int i=0;i<4;i++){
    for(int j=0;j<4;j++)v[i]+=P[i][j]*x[j];
    den+=v[i]*x[i]; y-=a[i]*x[i];
 }
 for(int i=0;i<4;i++){
    float k=v[i]/den;
    a[i]+=k*y;
    for(int j=0;j<4;j++)P[i][j]-=k*v[j];
 }
 a[0]=clamp26(a[0],.10f*prior26[axis][0],2.5f*prior26[axis][0]);
 a[1]=clamp26(a[1],-30.f,45.f);
 a[2]=clamp26(a[2],-36.f,0.f);
 a[3]=clamp26(a[3],-50.f,50.f);
}
static inline bool step26(Id26 *s,uint32_t now,const float* cmd,const float r[4],const float w[3],const float vel[2],bool learn){
 bool ok=isfinite(vel[0])&&isfinite(vel[1]);
 for(int i=0;i<4;i++)if(!(r[i]>.025f && r[i]<1.55f) || (cmd && !(cmd[i]>=0 && cmd[i]<=1)))ok=false;
 for(int j=0;j<3;j++)if(!isfinite(w[j])||fabsf(w[j])>40)ok=false;
 uint32_t dt=now-s->last;
 if(!ok || (s->n && (dt<7000 || dt>13000))){
  s->n=0;s->miss++;
  if(!ok)return false;
 }
 float t=dt*1e-6f;
 if(s->n && learn){
  if(cmd){
   for(int i=0;i<4;i++)motor26(&s->motor[i],cmd[i],s->speed[i],r[i],t);
   s->motorN++;
  }
  for(int j=0;j<3;j++)s->f[j]+=t*.5f*(mix26(s->speed,j,1)+mix26(r,j,1));
  s->elapsed+=t;
  if(++s->len==3){
    for(int j=0;j<3;j++){
      float x[4]={10*s->f[j]/s->elapsed,j==0?s->vel[1]:(j==1?-s->vel[0]:0.f),s->w0[j]/3.f,1.f};
      float y=w[j]-s->w0[j];
      if(j==2)y-=3.f*(mix26(r,2,0)-s->spin);
      body26(s,j,x,y/s->elapsed-priorTerm26(s->w0,j));
    }
    s->len=0;
  }
  s->valid++;
 }
 if(!s->n||!s->len||!learn){
    s->len=0;s->elapsed=0;memset(s->f,0,sizeof s->f);s->spin=mix26(r,2,0);
    memcpy(s->vel,vel,sizeof s->vel);memcpy(s->w0,w,sizeof s->w0);
 }
 s->n++;s->last=now;
 memcpy(s->speed,r,sizeof s->speed);memcpy(s->rate,w,sizeof s->rate);
 return true;
}

#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "bowl_limits.h"
#include "guard.h"
enum {IDLE31, TRIM31, RUN31, HOME31, FAULT31};
enum {CLEAR31, DISARM31, SETPOINT31, ENVELOPE31, LATE31, ORDER31, ROTOR31_FAULT,
      INVALID31, STOP31, LEASE31, CAL31, QUEUE31, BADPID31, OUTLIER31};
enum {TRIM_COUNT=32, LAST_DECISION=798, TRANSITION=10};
typedef struct {
  uint32_t epoch,us;
  int k;
  float prev[4],queued[4],rpm[4],w[3],v[2],e[12],backup[4];
  uint16_t age[4];
  float trim[4],gain[4];
} Sample31;
typedef struct {
  uint32_t epoch,us,elapsed;
  int k,status;
  float cmd[4];
} Result31;
typedef struct {
  uint32_t epoch,submitted,lease;
  unsigned pending,sub,count,lastBeat;
  int k;
  uint8_t state,reason;
  float rpmSum[4],cmdSum[4],speed[4],gain[4],sum[4],hold[4],weight;
} Route31;
static inline bool engaged31(const Route31 *p){
  return p->state==TRIM31||p->state==RUN31;
}
static inline void finish31(Route31 *p,int reason){
  p->state=reason?FAULT31:HOME31;p->reason=reason;
  p->pending=0;p->weight=0;
}
static inline void begin31(Route31 *p,uint32_t now,unsigned beat){
  uint32_t next=p->epoch+1U;
  memset(p,0,sizeof *p);
  p->state=TRIM31;p->epoch=next;p->lastBeat=beat;p->lease=now;
}
static inline bool ratio31(float x){return x>=0.f && x<=1.f;}
static inline float weight31(int k){
  int n=k< LAST_DECISION-k?k:LAST_DECISION-k;
  if(n<=0)return 0;
  if(n>=TRANSITION)return 1;
  float a=(float)n/TRANSITION;
  return a*a*(3.f-2.f*a);
}
// Consume on exactly the next 100 Hz boundary. A stale result never re-enters.
static inline void accept31(Route31 *p,const Result31 *r,uint32_t now,float idle){
  if(p->state!=RUN31 || !p->pending)return;
  p->pending=0;
  if(!r || r->elapsed>=10000 || now-p->submitted>13000u || now-p->submitted<7000u){
    finish31(p,LATE31);return;
  }
  if(r->epoch!=p->epoch || r->k!=p->k-1 || r->us!=p->submitted){
    finish31(p,ORDER31);return;
  }
  if(r->status!=DIRECT30 && r->status!=ESTIMATED30){finish31(p,ROTOR31_FAULT);return;}
  for(int j=0;j<4;j++)if(!(r->cmd[j]>=idle && r->cmd[j]<1.f)){
    finish31(p,INVALID31);return;
  }
  if(r->k==LAST_DECISION){finish31(p,CLEAR31);return;}
  p->weight=weight31(r->k);
  memcpy(p->hold,r->cmd,sizeof p->hold);
}
// Each 1 ms tick selects PID unless a complete valid solution owns the interval.
static inline bool output31(Route31 *p,const float pid[4],float out[4]){
  if(p->state!=RUN31 || p->weight<=0.f)return false;
  for(int j=0;j<4;j++){
    out[j]=p->weight*p->hold[j]+(1.f-p->weight)*pid[j];
    if(!ratio31(out[j])){finish31(p,INVALID31);return false;}
  }
  return true;
}
static inline bool trim31(Route31 *p,const Sample31 *s){
  for(int j=0;j<4;j++){
    if(s->age[j]>3000 || !(s->rpm[j]>.1f && s->rpm[j]<1.2f) ||
       !(s->prev[j]>.1f && s->prev[j]<.95f))return false;
  }
  for(int j=0;j<4;j++){
    p->rpmSum[j]+=s->rpm[j];p->cmdSum[j]+=s->prev[j];
  }
  if(++p->count==TRIM_COUNT){
    for(int j=0;j<4;j++){
      p->speed[j]=p->rpmSum[j]/TRIM_COUNT;
      p->gain[j]=p->rpmSum[j]/p->cmdSum[j];
      if(!(p->gain[j]>=.65f && p->gain[j]<=1.4f))return false;
    }
    p->state=RUN31;
  }
  return true;
}
// Once MPC relinquishes, move the last physically applied output toward
// the CURRENT PID mix. No solver state is carried into the recovery.
static inline bool towardPid31(const float prev[4],const float target[4],float next[4]){
  float worst=0;
  for(int j=0;j<4;j++){
    if(!ratio31(prev[j]) || !ratio31(target[j]))return false;
    worst=fmaxf(worst,fabsf(prev[j]-target[j]));
  }
  if(worst<=.015f)return false;
  float fraction=.015f/worst;
  for(int j=0;j<4;j++)next[j]=prev[j]+fraction*(target[j]-prev[j]);
  return true;
}

// Motor-inhibited STM32 bench and desktop replay. No actuator API.
#include "guard.h"
#include "direct.c"

static struct {
  uint32_t stamp;
  unsigned fault, gaps, refresh, valid;
  int previousGap;
} gate;

void init30(int mode,float center,const float gain[4],const float speeds[4]){
  memset(&gate,0,sizeof gate);
  init29(mode,center,gain,speeds,1);
  memcpy(d.gain,d.gain0,sizeof d.gain);
}
static int relinquish(enum R30Reason why){
  if(!gate.fault)gate.fault=why;
  return BACKUP30;
}
static bool normalized(float x){return x>=0 && x<=1;}
static bool validSpeed(float x){return x>.025f && x<1.55f;}
unsigned diagnostics30(int index){
  switch(index){
    case 0:return gate.fault;
    case 1:return gate.gaps;
    case 2:return gate.refresh;
    case 3:return d.id.motorN;
    case 4:return d.trust.windows;
    case 5:return gate.valid;
    default:return 0;
  }
}
int tick30(int k,uint32_t us,const uint16_t age[4],const float prev[4],
           const float queued[4],const float rpm[4],const float gyro[3],
           const float velocity[2],const float error[12],const float path[][10],
           const float backup[4],float out[49]){
  // Provider must have a valid independent command ready before attempting MPC.
  // Any failure leaves that source selected until an explicit reinitialization.
  for(int j=0;j<4;j++)if(!normalized(backup[j])){
    gate.fault=INPUT30;
    return BAD_BACKUP30; // caller must reject the entire sample
  }
  memcpy(out,backup,4*sizeof(float));
  memset(out+4,0,45*sizeof(float));
  if(gate.fault)return BACKUP30;
  uint32_t dt=us-gate.stamp;
  if(k<0 || k>=799 || k!=d.step || (k && (dt<7000 || dt>13000)))
    return relinquish(CLOCK30);
  gate.stamp=us;
  for(int j=0;j<12;j++)if(!isfinite(error[j]))return relinquish(STATE30);
  for(int j=0;j<3;j++)if(!isfinite(gyro[j])||fabsf(gyro[j])>40)return relinquish(STATE30);
  if(!isfinite(velocity[0])||!isfinite(velocity[1]))return relinquish(STATE30);
  int lost=-1;
  float r[4];
  for(int j=0;j<4;j++){
    if(!normalized(queued[j])||!normalized(prev[j]))return relinquish(INPUT30);
    if(age[j]>3000){
      if(lost>=0||gate.previousGap||!d.id.n||!k)return relinquish(GAP30);
      lost=j;
      float lag=(d.mode&MOTOR)?clamp26(d.id.motor[j].lag,.035f,.065f):.05f;
      float a=expf(-(float)dt*1.e-6f/lag);
      r[j]=a*d.id.speed[j]+(1-a)*d.gain[j]*prev[j];
    }else r[j]=rpm[j];
    if(!validSpeed(r[j]))return relinquish(ROTOR30);
  }
  if(lost>=0){
    // Invalidate any identification and scoring windows spanning the gap.
    // The next complete frame seeds both windows from sensor data again.
    d.id.n=0;d.id.len=0;d.trust.len=0;
    gate.gaps++;
  }else{
    if(!step26(&d.id,us,prev,r,gyro,velocity,k<400))return relinquish(STATE30);
    gate.valid++;
    if(k<400){
      score27(&d.trust,&d.id,us,prev,r,gyro,velocity);
      if(!gate.previousGap && (k+1)%25==0){
        if(d.mode&FEEDBACK)update28(&d.id,d.trust.alpha,r,2);
        configure();
        // The motor model is centered on this vehicle's measured trim.
        if(d.mode&MOTOR)for(int j=0;j<4;j++)
          d.gain[j]=clamp26(d.id.motor[j].gain,.95f*d.gain0[j],1.05f*d.gain0[j]);
        if(d.mode)gate.refresh++;
      }
    }
  }
  gate.previousGap=lost>=0;
  float candidate[49];
  if(track29(k,queued,r,error,path,candidate))return relinquish(MODEL30);
  for(int j=0;j<4;j++)if(!normalized(candidate[j]))return relinquish(MODEL30);
  memcpy(out,candidate,sizeof candidate);
  return lost>=0?ESTIMATED30:DIRECT30;
}

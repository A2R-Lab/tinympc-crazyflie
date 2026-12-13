#pragma once
#include "plant.h"
// Runs on the *actual* 1 kHz stabilizer path, with synthetic physical inputs.
// Only this profile includes the plant. All physical outputs remain zero.
static state_t stateSim;
static sensorData_t sensorsSim;
static setpoint_t spSim;
static uint32_t ticks,retTicks;
static uint8_t shouldFail;
static float maxAfterXY,maxAfter,minAfterZ,maxAfterZ;
static void initBench31(uint8_t test){
  memset(&t,0,sizeof t);
  memset(&sim,0,sizeof sim);
  memset(&stateSim,0,sizeof stateSim);
  memset(&sensorsSim,0,sizeof sensorsSim);
  memset(&spSim,0,sizeof spSim);
  memset(&pid,0,sizeof pid);
  finish31(&route,0);route.state=IDLE31;
  ticks=retTicks=0;maxAfterXY=0;maxAfter=0;minAfterZ=maxAfterZ=.35f;
  sim.q[3]=1;
  const float speeds[4]={.54754934f,.5340596f,.54980028f,.52272992f};
  for(int j=0;j<4;j++){
    sim.s[j]=speeds[j];sim.command[j]=speeds[j]/bodyCoeffs[0][6+j];
  }
  spSim.position.z=.35f;
  spSim.mode.x=spSim.mode.y=spSim.mode.z=spSim.mode.yaw=modeAbs;
  shouldFail=test==1?0:test==2?ROTOR31_FAULT:test==3?LATE31:
    test==4?LEASE31:test==5?STOP31:test==6?ROTOR31_FAULT:test==7?SETPOINT31:test==10?DISARM31:STOP31;
  t.test=test;t.status=1;
}
static void simulate31(uint32_t now,stabilizerStep_t tick){
  static control_t virtualControl;
  Motors31 m={0};
  if(ticks<30){
    setpoint_t off={0};
    controllerPid(&pid,&off,&sensorsSim,&stateSim,tick);
    ticks++;return;
  }
  float rot[3][3];matrix(sim.q,rot);
  state_t *x=&stateSim;
  x->attitude.roll=atan2f(rot[2][1],rot[2][2])/RAD31;
  x->attitude.pitch=asinf(rot[2][0])/RAD31;
  x->attitude.yaw=atan2f(rot[1][0],rot[0][0])/RAD31;
  x->attitudeQuaternion.x=sim.q[0];x->attitudeQuaternion.y=sim.q[1];
  x->attitudeQuaternion.z=sim.q[2];x->attitudeQuaternion.w=sim.q[3];
  x->position.x=sim.p[0];x->position.y=sim.p[1];x->position.z=.35f+sim.p[2];
  x->velocity.x=sim.v[0];x->velocity.y=sim.v[1];x->velocity.z=sim.v[2];
  if(ticks==3030)start31(now,0);
  int k=route.k;
  bool run=route.state==RUN31;
  const float *noise=run && k<799?noiseRef[k]:NULL;
  sensorsSim.gyro.x=(sim.w[0]+(noise?noise[0]:0))/RAD31;
  sensorsSim.gyro.y=(sim.w[1]+(noise?noise[1]:0))/RAD31;
  sensorsSim.gyro.z=(sim.w[2]+(noise?noise[2]:0))/RAD31;
  for(int j=0;j<4;j++){
    m.applied[j]=sim.command[j];
    m.rpm[j]=roundf((sim.s[j]+(noise?noise[j+3]:0))/RPM31)*RPM31;
    m.age[j]=1200;
  }
  if(run && (k==14||k==199||k==585||k==732)){
    int j=k==732?2:0;m.age[j]=65535;m.rpm[j]=0;
  }
  if(run && t.test==2 && (k==52||k==53)){m.age[1]=65535;m.rpm[1]=0;}
  if(run && t.test==6 && k==130)m.rpm[2]=265.f*RPM31;
  if(run && t.test==7 && k==50)spSim.mode.x=modeDisable;
  unsigned lease=(t.test==4 && run && k>=20)?route.lastBeat:ticks/50;
  cycle31(&virtualControl,&spSim,&sensorsSim,x,tick,&m,!(run && t.test==10 && k==60),now,lease,
          run && ((t.test==5 && k==130) || (t.test==8 && k==158) || (t.test==9 && k==112)));
  spSim.mode.x=modeAbs;
  mix31(&virtualControl,sim.command);
  if(ticks%2==1)plantStep();
  ticks++;
  t.restZ=x->position.z;
  t.restTilt=fmaxf(fabsf(x->attitude.roll),fabsf(x->attitude.pitch));
  t.restXY=hypotf(sim.p[0],sim.p[1]);
  if(!(t.restTilt<75 && t.restZ>0 && t.restZ<1 && t.restXY<1)){
    t.status=3;return;
  }
  if(route.state==FAULT31 || route.state==HOME31){
    maxAfterXY=fmaxf(maxAfterXY,t.restXY);
    maxAfter=fmaxf(maxAfter,t.restTilt);
    minAfterZ=fminf(minAfterZ,t.restZ);
    maxAfterZ=fmaxf(maxAfterZ,t.restZ);
    if(virtualControl.controlMode==controlModePWM){
      if(!returning || route.weight!=0 || t.test==7 || t.test==10)t.misroute++;
    }else if(memcmp(&virtualControl,&pid,sizeof pid))t.misroute++;
    if(++retTicks>=2000){
      t.ok=route.reason==shouldFail && !t.misroute && t.full &&
         t.restTilt<5 && fabsf(t.restZ-.35f)<.06f && t.restXY<.10f &&
         maxAfterXY<=BOWL_RADIUS_M && maxAfter<BOWL_TILT_DEG && t.maxReturn<1.51f && minAfterZ>.19f && maxAfterZ<.54f &&
         (t.test!=1 || (t.n==799 && t.proxy==4 && t.updates==15 && !t.late));
      t.status=t.ok?2:3;
    }
  }
}

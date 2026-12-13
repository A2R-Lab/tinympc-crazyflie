// R31: supervisor -> stock PID or TV-MPC -> stock power distribution.
// No motor writes, arming requests, override or supervisor changes here.
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "app.h"
#include "autoconf.h"
#include "config.h"
#include "controller.h"
#include "controller_pid.h"
#include "stabilizer_types.h"
#include "supervisor.h"
#include "motors.h"
#include "power_distribution.h"
#include "usec_time.h"
#include "log.h"
#include "param.h"
#include "scenario.h"
#include "route.h"
#if !defined(CONFIG_PLATFORM_CF21BL) || !defined(CONFIG_MOTORS_REQUIRE_ARMING)
#error "R31 requires the brushless platform and arming supervisor"
#endif
#if FLIP_REPLAY_ONLY && !defined(CACHE_BENCH_MOTOR_INHIBIT)
#error "Replay requires a motor-inhibited driver"
#endif
#define RAD31 .01745329251994329577f
#define RPM31 (.10471975512f/2900.f)
#define NOW31() ((uint32_t)usecTimestamp())
static QueueHandle_t samples,results;
static uint8_t revision=31,benchOnly=FLIP_REPLAY_ONLY;
static volatile uint8_t ready,command,beat;
static Route31 route;
static uint8_t returning;
static bool benchActive;
static uint8_t patch=2;
static control_t pid; // independent persistent legacy union at every tick
bool tiltPidShadow=false;
static struct {
  uint8_t status,test,reason,ok;
  uint16_t n,full,blended,proxy,updates,misroute,late;
  uint32_t peak,stack,callback;
  uint16_t ramp;
  float maxReturn;
  float peakTilt,radius,peakErr,step,entry,exit,restZ,restTilt,restXY;
} t;
static inline void mix31(const control_t *c,float out[4]){
  // Brushless voltage compensation is the identity in this build.
  motors_thrust_uncapped_t raw;
  motors_thrust_pwm_t capped;
  powerDistribution(c,&raw);
  powerDistributionCap(&raw,&capped);
  for(int i=0;i<4;i++)out[i]=capped.list[i]/65535.f;
}
static void worker(void *unused){
  Sample31 s;
  float out[49];
  for(;;){
    if(xQueueReceive(samples,&s,portMAX_DELAY)!=pdTRUE)continue;
    if(!s.k){
      float h=0;
      for(int j=0;j<4;j++)h+=s.trim[j]*s.trim[j];
      init30(7,sqrtf(h*.25f),s.gain,s.trim);
    }
    Result31 r={.epoch=s.epoch,.k=s.k,.us=s.us};
    r.status=tick30(s.k,s.us,s.age,s.prev,s.queued,s.rpm,s.w,s.v,s.e,
                    planRef+s.k,s.backup,out);
    if(r.status==DIRECT30 || r.status==ESTIMATED30)memcpy(r.cmd,out,sizeof r.cmd);
    r.elapsed=NOW31()-s.us;
    // Only the callback owns transitions. An earlier epoch cannot regain control.
    if(s.epoch==route.epoch && route.state==RUN31){
      t.updates=diagnostics30(2);
      xQueueOverwrite(results,&r);
    }
    if(s.k==0 || s.k==LAST_DECISION)t.stack=uxTaskGetStackHighWaterMark(NULL);
  }
}
void appMain(void){
  samples=xQueueCreate(1,sizeof(Sample31));results=xQueueCreate(1,sizeof(Result31));
  if(samples && results && xTaskCreate(worker,"MPC31",1152,NULL,1,NULL)==pdPASS)ready=1;
  for(;;)vTaskDelay(M2T(500));
}
static void start31(uint32_t now,unsigned heartbeat){
  returning=0;
  xQueueReset(samples);xQueueReset(results);
  begin31(&route,now,heartbeat);
}
typedef struct {float applied[4],rpm[4];uint16_t age[4];} Motors31;
static void measure31(Sample31 *b,const state_t *x,const sensorData_t *s,
                      const Motors31 *m,const float *ref){
  const float vx=x->velocity.x,vy=x->velocity.y,vz=x->velocity.z;
  float a=x->attitudeQuaternion.x,y=x->attitudeQuaternion.y,
        d=x->attitudeQuaternion.z,e=x->attitudeQuaternion.w;
  b->v[0]=(1-2*(y*y+d*d))*vx+2*(a*y+d*e)*vy+2*(a*d-y*e)*vz;
  b->v[1]=2*(a*y-d*e)*vx+(1-2*(a*a+d*d))*vy+2*(y*d+a*e)*vz;
  const float c=cosf(ref[8]),sn=sinf(ref[8]);
  float dx=x->position.x-ref[0],dy=x->position.y-ref[1];
  b->e[0]=c*dx+sn*dy;b->e[1]=-sn*dx+c*dy;b->e[2]=x->position.z-.35f-ref[2];
  b->e[3]=c*(vx-ref[3])+sn*(vy-ref[4]);
  b->e[4]=-sn*(vx-ref[3])+c*(vy-ref[4]);b->e[5]=vz-ref[5];
  b->e[6]=RAD31*x->attitude.roll-ref[6];b->e[7]=-RAD31*x->attitude.pitch-ref[7];
  b->e[8]=RAD31*x->attitude.yaw-ref[8];
  b->w[0]=RAD31*s->gyro.x;b->w[1]=RAD31*s->gyro.y;b->w[2]=RAD31*s->gyro.z;
  for(int j=0;j<3;j++)b->e[9+j]=b->w[j]-ref[9+j];
  for(int j=0;j<4;j++){
    b->prev[j]=.1f*route.sum[j];route.sum[j]=0;
    b->age[j]=m->age[j];b->rpm[j]=m->rpm[j];
  }
}
static unsigned check31(const setpoint_t *sp,const state_t *x,bool airborne,
                        uint32_t now,unsigned heartbeat){
  if(!airborne)return DISARM31;
  if(heartbeat!=route.lastBeat){route.lastBeat=heartbeat;route.lease=now;}
  if(now-route.lease>250000u)return LEASE31;
  if(sp->mode.x!=modeAbs || sp->mode.y!=modeAbs || sp->mode.z!=modeAbs ||
     sp->mode.yaw!=modeAbs || !(fabsf(sp->position.z-.35f)<.02f &&
     fabsf(sp->position.x)<.02f && fabsf(sp->position.y)<.02f &&
     fabsf(sp->attitude.yaw)<5.f))return SETPOINT31;
  const float *ref=qRef[route.k];
  float px=x->position.x,py=x->position.y,z=x->position.z;
  float distance=sqrtf(px*px+py*py),dx=px-ref[0],dy=py-ref[1];
  float err=sqrtf(dx*dx+dy*dy);
  float roll=fabsf(x->attitude.roll),pitch=fabsf(x->attitude.pitch);
  t.peakTilt=fmaxf(t.peakTilt,fmaxf(roll,pitch));t.radius=fmaxf(t.radius,distance);
  t.peakErr=fmaxf(t.peakErr,err);
  if(!(distance<=BOWL_RADIUS_M && err<.16f && z>.19f && z<.54f &&
       roll<BOWL_TILT_DEG && pitch<BOWL_TILT_DEG && fabsf(x->attitude.yaw)<37.f))
    return ENVELOPE31;
  if(route.state==TRIM31 && !(roll<5.f && pitch<5.f && fabsf(z-.35f)<.06f &&
       fabsf(x->velocity.x)<.10f && fabsf(x->velocity.y)<.10f &&
       fabsf(x->velocity.z)<.10f && fabsf(x->attitude.yaw)<5.f))return CAL31;
  return CLEAR31;
}
// The normal stabilizer invokes this at 1 kHz. The solver task never blocks it.
static void cycle31(control_t *out,const setpoint_t *sp,const sensorData_t *s,
                    const state_t *x,stabilizerStep_t tick,const Motors31 *m,
                    bool airborne,uint32_t now,unsigned heartbeat,bool cancel){
  uint8_t before=route.state;
  bool hadControl=route.weight>0;
  bool boundary=false;
  if(engaged31(&route)){
    const unsigned why=cancel?STOP31:check31(sp,x,airborne,now,heartbeat);
    if(why)finish31(&route,why);
    else{
      for(int j=0;j<4;j++)route.sum[j]+=m->applied[j];
      if(++route.sub==10){
        route.sub=0;boundary=true;
        if(route.pending){
          Result31 r;
          bool found=xQueueReceive(results,&r,0)==pdTRUE;
          if(found){
            if(r.elapsed>t.peak)t.peak=r.elapsed;
            t.proxy+=r.status==ESTIMATED30;
          }
          if(benchActive && t.test==3 && route.k==52)found=false;
          accept31(&route,found?&r:NULL,now,powerDistributionGetIdleThrust()/65535.f);
          if(route.reason==LATE31)t.late++;
        }
      }
    }
  }
  tiltPidShadow=route.state==RUN31 && route.weight>0.f;
  controllerPid(&pid,sp,s,x,tick);
  tiltPidShadow=false;
  *out=pid;
  if(engaged31(&route) && !(pid.thrust>0.f && pid.thrust<=65535.f))finish31(&route,BADPID31);
  if(engaged31(&route)){
    float backup[4],cmd[4];
    mix31(&pid,backup);
    if(output31(&route,backup,cmd)){
      out->controlMode=controlModePWM;
      memcpy(out->normalizedForces,cmd,sizeof cmd);
    }
    if(boundary && engaged31(&route)){
      Sample31 b={.epoch=route.epoch,.us=now,.k=route.k};
      measure31(&b,x,s,m,qRef[route.k]);
      if(route.state==TRIM31){
        if(!trim31(&route,&b))finish31(&route,CAL31);
      }else{
        memcpy(b.backup,backup,sizeof backup);
        mix31(out,b.queued);
        if(!b.k){
          memcpy(b.trim,route.speed,sizeof b.trim);
          memcpy(b.gain,route.gain,sizeof b.gain);
        }
        if(xQueueSend(samples,&b,0)!=pdTRUE)finish31(&route,QUEUE31);
        else{route.pending=1;route.submitted=now;route.k++;t.n=route.k;}
      }
    }
  }
  if(!engaged31(&route))*out=pid;
  if(before==RUN31 && hadControl && route.state==FAULT31 &&
     (route.reason==LATE31 || route.reason==LEASE31 || route.reason==ROTOR31_FAULT ||
      route.reason==STOP31 || route.reason==QUEUE31 || route.reason==ORDER31 ||
      route.reason==INVALID31))returning=32;
  if(returning){
    float target[4],u[4];
    // Never delay an operator setpoint override, landing, shutdown or disarm.
    if(!airborne || sp->mode.x!=modeAbs || sp->mode.y!=modeAbs ||
       sp->mode.z!=modeAbs || sp->mode.yaw!=modeAbs ||
       !(fabsf(sp->position.z-.35f)<.02f && fabsf(sp->position.x)<.02f &&
         fabsf(sp->position.y)<.02f && fabsf(sp->attitude.yaw)<5.f &&
         pid.thrust>0.f && pid.thrust<=65535.f))returning=0;
    else{
      mix31(&pid,target);
      if(towardPid31(m->applied,target,u)){
        out->controlMode=controlModePWM;
        memcpy(out->normalizedForces,u,sizeof u);
        t.ramp++;returning--;
      }else returning=0;
      mix31(out,u);
      for(int j=0;j<4;j++)t.maxReturn=fmaxf(t.maxReturn,100.f*fabsf(u[j]-m->applied[j]));
    }
  }
  if(before==RUN31 || before==TRIM31){
    if(route.weight>=1.f)t.full++;
    else if(route.weight>0.f)t.blended++;
    if(out->controlMode==controlModePWM){
      float actual[4];mix31(out,actual);
      for(int j=0;j<4;j++){
        float change=100.f*fabsf(actual[j]-m->applied[j]);
        t.step=fmaxf(t.step,change);
        if(route.k==2 && boundary)t.entry=fmaxf(t.entry,change);
        if(route.weight>=1.f && fabsf(actual[j]-route.hold[j])>1.1f/65535.f)t.misroute++;
      }
    }else if(out->controlMode!=controlModeLegacy || memcmp(out,&pid,sizeof pid))t.misroute++;
    if(!engaged31(&route)){
      float u[4];mix31(out,u);
      for(int j=0;j<4;j++)t.exit=fmaxf(t.exit,100.f*fabsf(u[j]-m->applied[j]));
      t.reason=route.reason;
    }
  }
}
#include "plant_tests.h"
void controllerOutOfTreeInit(void){
  controllerPidInit();
  tiltPidShadow=false;
  memset(&pid,0,sizeof pid);
  finish31(&route,DISARM31);route.state=IDLE31;
  command=0;t.status=0;benchActive=false;returning=0;
}
bool controllerOutOfTreeTest(void){return controllerPidTest();}
void controllerOutOfTree(control_t *c,const setpoint_t *sp,const sensorData_t *s,
                         const state_t *x,const uint32_t tick){
  const uint32_t now=NOW31();
  const uint8_t req=command;
  if(req)command=0;
  if(ready && !benchActive && !engaged31(&route) && !returning &&
     req>=1 && req<=10 && !supervisorIsArmed() && !supervisorAreMotorsAllowedToRun()){
    benchActive=true;
    initBench31(req);
  }
  if(benchActive){
    // Only a virtual output object receives the simulated command. Always
    // return a zero control to the real stabilizer during this disarmed test.
    memset(c,0,sizeof *c);c->controlMode=controlModeLegacy;
    if(supervisorIsArmed() || supervisorAreMotorsAllowedToRun() || req==255){
      finish31(&route,STOP31);t.status=3;
    }else if(t.status==1)simulate31(now,tick);
    if(t.status!=1 && !supervisorIsArmed() && !supervisorAreMotorsAllowedToRun()){
      benchActive=false;returning=0;
      finish31(&route,0);route.state=IDLE31;
      memset(&pid,0,sizeof pid);
      controllerPidInit();
    }
  }else{
#if FLIP_REPLAY_ONLY
  memset(c,0,sizeof *c);c->controlMode=controlModeLegacy;
#else
  // An explicit request can only start from a stable airborne position hold.
  // No arming, takeoff, landing or parameter changes occur in this callback.
  bool flying=supervisorIsArmed() && supervisorAreMotorsAllowedToRun() && supervisorIsFlying();
  if(!supervisorIsArmed() && !engaged31(&route))route.state=IDLE31;
  if(ready && req==31 && route.state==IDLE31 && flying){
    memset(&t,0,sizeof t);t.status=1;start31(now,beat);
  }
  Motors31 m={0};
  if(engaged31(&route) || returning){
    for(int j=0;j<4;j++){
      m.applied[j]=motorsGetRatio(j)/65535.f;
      if(route.sub!=9)continue;
      uint32_t stamp;uint16_t rpm;
      if(motorsGetFreshRpm(j,&rpm,&stamp)){
        uint32_t age=NOW31()-stamp;
        m.age[j]=age>3000u?65535u:(uint16_t)age;
        m.rpm[j]=rpm*RPM31;
      }else m.age[j]=65535;
    }
  }
  cycle31(c,sp,s,x,tick,&m,flying,now,beat,req==255);
  if(t.status==1 && !engaged31(&route))t.status=route.reason?3:2;
#endif
  }
  uint32_t elapsed=NOW31()-now;
  if(elapsed>t.callback)t.callback=elapsed;
}
PARAM_GROUP_START(tv31)
PARAM_ADD(PARAM_UINT8|PARAM_RONLY,patch,&patch)
PARAM_ADD(PARAM_UINT8|PARAM_RONLY,rev,&revision)
PARAM_ADD(PARAM_UINT8|PARAM_RONLY,bench,&benchOnly)
PARAM_ADD(PARAM_UINT8,cmd,&command)
PARAM_ADD(PARAM_UINT8,beat,&beat)
PARAM_GROUP_STOP(tv31)
LOG_GROUP_START(tv31)
LOG_ADD(LOG_UINT8,ready,&ready)
LOG_ADD(LOG_UINT8,status,&t.status)
LOG_ADD(LOG_UINT8,test,&t.test)
LOG_ADD(LOG_UINT8,state,&route.state)
LOG_ADD(LOG_UINT8,reason,&t.reason)
LOG_ADD(LOG_UINT8,ok,&t.ok)
LOG_ADD(LOG_UINT16,n,&t.n)
LOG_ADD(LOG_UINT16,full,&t.full)
LOG_ADD(LOG_UINT16,blended,&t.blended)
LOG_ADD(LOG_UINT16,proxy,&t.proxy)
LOG_ADD(LOG_UINT16,updates,&t.updates)
LOG_ADD(LOG_UINT16,wrong,&t.misroute)
LOG_ADD(LOG_UINT16,late,&t.late)
LOG_ADD(LOG_UINT32,peak,&t.peak)
LOG_ADD(LOG_UINT32,stack,&t.stack)
LOG_ADD(LOG_UINT32,callback,&t.callback)
LOG_ADD(LOG_FLOAT,tilt,&t.peakTilt)
LOG_ADD(LOG_FLOAT,radius,&t.radius)
LOG_ADD(LOG_FLOAT,err,&t.peakErr)
LOG_ADD(LOG_FLOAT,step,&t.step)
LOG_ADD(LOG_FLOAT,entry,&t.entry)
LOG_ADD(LOG_FLOAT,exit,&t.exit)
LOG_ADD(LOG_FLOAT,z,&t.restZ)
LOG_ADD(LOG_FLOAT,xy,&t.restXY)
LOG_ADD(LOG_FLOAT,att,&t.restTilt)
LOG_ADD(LOG_UINT16,ramp,&t.ramp)
LOG_ADD(LOG_FLOAT,retStep,&t.maxReturn)
LOG_ADD(LOG_FLOAT,postXY,&maxAfterXY)
LOG_ADD(LOG_FLOAT,after,&maxAfter)
LOG_ADD(LOG_FLOAT,minZ,&minAfterZ)
LOG_ADD(LOG_FLOAT,maxZ,&maxAfterZ)
LOG_GROUP_STOP(tv31)

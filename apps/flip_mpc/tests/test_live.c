// Desktop wiring check. The full R31 callback, worker and solver are linked.
// Fake devices deliver timestamped mechanical RPM and never access hardware.
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include <route.h>
#define CONFIG_MOTORS_REQUIRE_ARMING 1
#define CONFIG_PLATFORM_CF21BL 1
#define FLIP_REPLAY_ONLY 0
#define pdPASS 1
#define pdTRUE 1
#define M2T(x) (x)
#define portMAX_DELAY 100
#define modeDisable 0
#define modeAbs 1
#define controlModeLegacy 0
#define controlModePWM 4
typedef struct {float x,y,z,w;} V;
typedef struct {float roll,pitch,yaw;} Ang;
typedef struct {int x,y,z,yaw;} Mode;
typedef struct {V position,velocity,attitudeQuaternion;Ang attitude;} state_t;
typedef struct {V gyro;} sensorData_t;
typedef struct {V position;Ang attitude;Mode mode;} setpoint_t;
typedef struct {union {struct{int16_t roll,pitch,yaw;float thrust;};float normalizedForces[4];};int controlMode;} control_t;
typedef struct {int32_t list[4];} motors_thrust_uncapped_t;
typedef struct {uint16_t list[4];} motors_thrust_pwm_t;
typedef int QueueHandle_t;
typedef uint32_t stabilizerStep_t;
static bool armed,air,allow,request,reply;
static uint32_t now,elapsed;
static int drop=-1,slow=-1;
static int nr;
static uint16_t applied[4]={35500,35500,35500,35500};
static Sample31 in;
static Result31 response;
static jmp_buf done;
static int xQueueCreate(int n,int size){return ++nr;}
static bool xQueueReset(int q){if(q==1)request=false;else reply=false;return true;}
static void xQueueOverwrite(int q,const void *p){assert(q==2);memcpy(&response,p,sizeof response);reply=true;}
static int xQueueReceive(int q,void *p,int n){
  if(q==1){
    if(!request)longjmp(done,1);
    memcpy(p,&in,sizeof in);request=false;return 1;
  }
  if(!reply)return 0;
  memcpy(p,&response,sizeof response);reply=false;return 1;
}
static int xQueueSend(int q,const void *p,int n){
  assert(q==1 && !request);memcpy(&in,p,sizeof in);request=true;return 1;
}
static int xTaskCreate(void (*entry)(void*),const char *name,int n,void*a,int i,void*b){return 1;}
static void vTaskDelay(int n){longjmp(done,1);}
static int uxTaskGetStackHighWaterMark(void *p){return 999;}
static uint32_t usecTimestamp(void){return now+elapsed;}
static bool supervisorIsArmed(void){return armed;}
static bool supervisorAreMotorsAllowedToRun(void){return allow;}
static bool supervisorIsFlying(void){return air;}
static uint16_t motorsGetRatio(int i){return applied[i];}
static bool motorsGetFreshRpm(int i,uint16_t *rpm,uint32_t *stamp){
  if(i==drop)return false;
  *rpm=i==slow?265:(15000+100*i);*stamp=now-1600;return true;
}
static int powerDistributionGetIdleThrust(void){return 7000;}
static void powerDistribution(const control_t*c,motors_thrust_uncapped_t *v){
  for(int i=0;i<4;i++)v->list[i]=c->controlMode==4?65535.f*c->normalizedForces[i]:c->thrust;
}
static void powerDistributionCap(motors_thrust_uncapped_t *v,motors_thrust_pwm_t *w){
  for(int i=0;i<4;i++)w->list[i]=v->list[i]<7000?7000:v->list[i];
}
static void controllerPidInit(void){}
static bool controllerPidTest(void){return true;}
static void controllerPid(control_t *p,const setpoint_t*a,const sensorData_t*b,const state_t*x,uint32_t k){
  p->controlMode=0;p->thrust=35500;
  if(k%2==0)p->roll=123;
}
#include "controller_under_test.c"
static int run(int test){
  state_t x={.position={.z=.35f},.attitudeQuaternion={.w=1}};
  setpoint_t sp={.position={.z=.35f},.mode={1,1,1,1}};
  sensorData_t s={0};control_t c={0};
  armed=air=allow=false;drop=slow=-1;elapsed=0;
  controllerOutOfTreeInit();now=0xffff0000u;
  command=31;
  controllerOutOfTree(&c,&sp,&s,&x,0);
  assert(!engaged31(&route) && c.controlMode==0);
  armed=allow=true;
  command=31;
  controllerOutOfTree(&c,&sp,&s,&x,1);
  assert(!engaged31(&route));
  air=true;
  for(int k=1;k<=550;k++){
    now+=1000;
    if(k==2)command=31;
    if(k%25==0)beat++;
    if(k==500){
      if(test==1)armed=air=allow=false;
      if(test==2)sp.mode.x=0;
      if(test==3)command=255;
      if(test==4)slow=2;
      if(test==5)x.attitude.roll=36;
      if(test==6)drop=2;
    }
    controllerOutOfTree(&c,&sp,&s,&x,k);
    if(k==490)assert(c.controlMode==4 && route.weight==1 && pid.roll==123);
    if(k==500 && (test==1||test==2||test==5))assert(c.controlMode==0 && c.roll==123);
    if(request){
      if(in.k==0){
        assert(in.age[2]==1600 && fabsf(in.rpm[2]-15200*RPM31)<1e-6f);
        assert(fabsf(in.prev[0]-35500/65535.f)<1e-5f);
      }
      elapsed=(test==7&&k>=500)?10100u:6000u;
      if(setjmp(done)==0)worker(NULL);
      elapsed=0;
    }
  }
  if(test==0)assert(route.state==RUN31 && t.full>0 && !t.misroute);
  else if(test==1)assert(route.state==IDLE31 && c.controlMode==0 && c.roll==123);
  else assert(route.state==FAULT31 && c.controlMode==0 && c.roll==123);
  return route.reason;
}
int main(void){
  if(setjmp(done)==0)appMain();
  const int expected[]={0,DISARM31,SETPOINT31,STOP31,ROTOR31_FAULT,ENVELOPE31,ROTOR31_FAULT,LATE31};
  for(int i=0;i<8;i++){
    int reason=run(i);
    printf("case %d reason %d expected %d\n",i,reason,expected[i]);
    assert(reason==expected[i]);
  }
  puts("All eight flight callback cases passed");
}

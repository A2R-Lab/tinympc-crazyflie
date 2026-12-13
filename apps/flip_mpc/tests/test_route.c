#include <assert.h>
#include <stdio.h>
#include "route.h"
static Route31 armed(void){
  Route31 p={0};
  begin31(&p,123,0);
  Sample31 s={0};
  for(int j=0;j<4;j++){s.prev[j]=.55f;s.rpm[j]=.54f;}
  for(int i=0;i<TRIM_COUNT;i++)assert(trim31(&p,&s));
  assert(p.state==RUN31);
  p.k=21;p.submitted=0xfffff000;p.pending=1;
  return p;
}
static Result31 good(Route31 p){
  Result31 r={.epoch=p.epoch,.us=p.submitted,.k=p.k-1,.elapsed=5512,.status=DIRECT30,
              .cmd={.42f,.5f,.68f,.52f}};
  return r;
}
int main(void){
  const float pid[4]={.57f,.51f,.49f,.44f};
  float u[4];
  for(int k=0;k<=LAST_DECISION;k++){
    Route31 p=armed();
    p.k=k+1;
    Result31 r=good(p);
    accept31(&p,&r,r.us+10000u,.10f);
    bool use=output31(&p,pid,u);
    assert(use==(k>0 && k<LAST_DECISION));
    if(k>=10 && k<=788)assert(memcmp(u,r.cmd,16)==0);
    if(k==798)assert(p.state==HOME31);
  }
  for(int i=0;i<12;i++){
    Route31 p=armed();
    Result31 r=good(p);
    uint32_t now=r.us+10000u;
    switch(i){
      case 0:r.epoch--;break;
      case 1:r.us--;break;
      case 2:r.k++;break;
      case 3:r.status=BACKUP30;break;
      case 4:r.status=BAD_BACKUP30;break;
      case 5:r.cmd[1]=NAN;break;
      case 6:r.cmd[0]=-.1f;break;
      case 7:r.cmd[3]=1.1f;break;
      case 8:r.elapsed=10000u;break;
      case 9:now+=4500u;break;
      case 10:r.cmd[0]=.01f;break;
    }
    accept31(&p,i==11?NULL:&r,now,.10f);
    assert(p.state==FAULT31 && !output31(&p,pid,u));
    r=good(p);
    accept31(&p,&r,r.us+10000u,.10f);
    assert(p.state==FAULT31);
  }
  for(int i=0;i<10000;i++){
    float target[4],prev[4],next[4];
    for(int j=0;j<4;j++){
      prev[j]=.15f+.70f*((i+13*j)%100)/100.f;
      target[j]=.15f+.70f*((6*i+7*j)%100)/100.f;
    }
    int n=0;
    while(towardPid31(prev,target,next)){
      for(int j=0;j<4;j++){
        assert(fabsf(next[j]-prev[j])<.01501f);
        assert(fabsf(next[j]-target[j])<=fabsf(prev[j]-target[j])+.00001f);
      }
      memcpy(prev,next,sizeof prev);assert(++n<50);
    }
    for(int j=0;j<4;j++)assert(fabsf(prev[j]-target[j])<=.01501f);
  }
  puts("10000 recovery interpolation cases passed");
  puts("799 transition samples, including timer wrap, and 12 rejection paths passed");
}

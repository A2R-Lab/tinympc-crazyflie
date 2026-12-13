#include "replay_core.hpp"
#include <cstdio>
#include <cmath>
#include <cstring>
int main(){if(mr_init())return 1;std::puts("repeat,scenario,frame,policy,riccati_iters,u0,u1,u2,u3");for(unsigned r=0;r<3;r++)for(unsigned f=0;f<mr_frame_count();f++){
 if(mr_prepare_frame(f,f==0||mr_scenario(f)!=mr_scenario(f-1)))return 2;
 uint32_t hash=0;
 for(unsigned order=0;order<3;order++){unsigned policy=(order+r+f)%3;mr_restore();if(order==0)hash=mr_snapshot_hash();if(mr_snapshot_hash()!=hash)return 3;if(mr_refresh(policy))return 4;if(mr_solve()!=10)return 5;float u[4];mr_input(u);for(float v:u)if(!std::isfinite(v))return 6;std::printf("%u,%d,%u,%u,%u,%.9g,%.9g,%.9g,%.9g\n",r,mr_scenario(f),f,policy,mr_riccati_iterations(),u[0],u[1],u[2],u[3]);}
 }return 0;}

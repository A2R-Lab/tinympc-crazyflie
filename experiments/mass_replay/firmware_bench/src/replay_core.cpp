#include "replay_core.hpp"
#include "mass_model_data.hpp"
#include "mass_grid_bank.hpp"
#include "mass_trace.hpp"
#include "mass_warm_trace.hpp"
#include <cstring>
#include <cmath>
using namespace mass_replay_data;
extern "C" {void replay_set_seed(const tinytype*,const tinytype*);extern unsigned replay_riccati_iterations,replay_riccati_converged;}
static TinySolver* solver=nullptr;
static unsigned currentFrame=0;
static void setB(float mass){for(int i=0;i<nx;i++)for(int j=0;j<nu;j++)solver->work->Bdyn(i,j)=B_fixed[i*nu+j]+B_scale[i*nu+j]/mass;}
static int exact(bool warm){auto*w=solver->work;replay_set_seed(warm?solver->cache->Pinf.data():nullptr,warm?solver->cache->Kinf.data():nullptr);int rc=tiny_precompute_and_set_cache(solver->cache,w->Adyn,w->Bdyn,w->fdyn,w->Q.asDiagonal(),w->R.asDiagonal(),nx,nu,rho,0);replay_set_seed(nullptr,nullptr);return rc?rc:(replay_riccati_converged?0:9);}
int mr_init(){
 tinyMatrix a(nx,nx),b(nx,nu);tinyVector q(nx),r(nu),ff(nx);
 for(int i=0;i<nx;i++){q(i)=Q[i];ff(i)=f[i];for(int j=0;j<nx;j++)a(i,j)=A[i*nx+j];for(int j=0;j<nu;j++)b(i,j)=B_fixed[i*nu+j]+B_scale[i*nu+j];}
 for(int i=0;i<nu;i++)r(i)=R[i];
 int rc=tiny_setup(&solver,a,b,ff,q.asDiagonal(),r.asDiagonal(),rho,nx,nu,N,0);if(rc)return rc;
 auto*st=solver->settings;st->adaptive_rho=0;st->max_iter=10;st->check_termination=1;st->abs_pri_tol=0;st->abs_dua_tol=0;
 st->en_state_bound=st->en_input_bound=1;st->en_state_soc=st->en_input_soc=st->en_state_linear=st->en_input_linear=st->en_tv_state_linear=st->en_tv_input_linear=0;
 tinyMatrix xl(nx,N),xu(nx,N),ul(nu,N-1),uu(nu,N-1);
 for(int i=0;i<nx;i++){xl.row(i).setConstant(x_min[i]);xu.row(i).setConstant(x_max[i]);}
 ul.setConstant(-1);uu.setConstant(1);
 return tiny_set_bound_constraints(solver,xl,xu,ul,uu);
}
int mr_prepare_frame(unsigned index,bool first){(void)first;currentFrame=index;return 0;}
void mr_restore(){auto*w=solver->work;auto*c=solver->cache;const auto&t=trace_frames[currentFrame];const auto&warm=warm_frames[currentFrame];
 // Full-trajectory incoming snapshots were exported AFTER their actual shift
 // and BEFORE current-frame cache update. All ROM arrays use row-major order.
 for(int i=0;i<nx;i++)for(int k=0;k<N;k++){int j=i*N+k;w->x(i,k)=warm.x[j];w->vnew(i,k)=warm.vnew[j];w->g(i,k)=warm.g[j];w->Xref(i,k)=t.Xref[j];}
 for(int i=0;i<nu;i++)for(int k=0;k<N-1;k++){int j=i*(N-1)+k;w->u(i,k)=warm.u[j];w->znew(i,k)=warm.znew[j];w->y(i,k)=warm.y[j];w->Uref(i,k)=t.Uref[j];}
 w->v=w->vnew;w->z=w->znew;w->q.setZero();w->r.setZero();w->p.setZero();w->d.setZero();
 w->u_min.row(0).setConstant(.05f-t.mass);w->u_max.row(0).setConstant(2.5f-t.mass);
 setB(warm.previousMass);
 for(int i=0;i<nx;i++)for(int j=0;j<nx;j++)c->Pinf(i,j)=warm.previousP[i*nx+j];
 for(int i=0;i<nu;i++){for(int j=0;j<nx;j++)c->Kinf(i,j)=warm.previousK[i*nx+j];for(int j=0;j<nu;j++)c->Quu_inv(i,j)=warm.previousV[i*nu+j];}
 c->AmBKt=(w->Adyn-w->Bdyn*c->Kinf).transpose();c->C1=c->Quu_inv;c->C2=c->AmBKt;c->APf.setZero();c->BPf.setZero();c->rho=rho;
}
int mr_refresh(unsigned policy){const float m=trace_frames[currentFrame].mass;if(policy==2){replay_riccati_iterations=0;return tiny_model_cache_grid_apply(solver,&bank,m,nullptr,0);}setB(m);return exact(policy==1);}
int mr_solve(){tiny_solve(solver);return solver->solution->iter;}
void mr_input(float out[4]){for(int i=0;i<4;i++)out[i]=solver->solution->u(i,0);}
unsigned mr_frame_count(){return trace_count;}
int mr_scenario(unsigned index){return trace_frames[index].scenario;}
unsigned mr_riccati_iterations(){return replay_riccati_iterations;}
uint32_t mr_snapshot_hash(){uint32_t h=2166136261u;auto*w=solver->work;auto*c=solver->cache;const tinyMatrix*arrays[]={&w->x,&w->u,&w->vnew,&w->znew,&w->g,&w->y,&c->Pinf,&c->Kinf,&c->Quu_inv};for(const tinyMatrix*m:arrays){const unsigned char*p=(const unsigned char*)m->data();for(unsigned i=0;i<unsigned(m->size())*sizeof(float);i++)h=(h^p[i])*16777619u;}return h;}

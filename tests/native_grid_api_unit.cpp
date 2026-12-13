#include "tinympc/model_cache_grid.hpp"
#include <cassert>
#include <cmath>
#include <limits>
int main(){
 TinyWorkspace w{};TinyCache c{};TinySettings settings{};TinySolver s{nullptr,&settings,&c,&w};
 w.nx=1;w.nu=1;w.Adyn=tinyMatrix::Ones(1,1);w.Bdyn=tinyMatrix::Ones(1,1);w.Q=tinyVector::Ones(1);w.R=tinyVector::Ones(1);w.fdyn=tinyVector::Constant(1,2);
 c.rho=5;c.Kinf=c.Pinf=c.Quu_inv=c.AmBKt=c.C1=c.C2=tinyMatrix::Ones(1,1);c.APf=c.BPf=tinyVector::Zero(1);
 const tinytype a[]={1},bf[]={0},bs[]={1},q[]={1},r[]={1},f[]={2},v[]={2,3,4,2,3,4},d[]={.1,.2,.3,.1,.2,.3};
 TinyModelCacheGrid g{1,1,2,1,.02,5,a,bf,bs,q,r,f,v,d,6};tinytype scratch[1];
 Eigen::internal::set_is_malloc_allowed(false);
 assert(tiny_model_cache_grid_apply(&s,&g,1.005,scratch,1)==TINY_MODEL_GRID_OK);
 assert(std::abs(c.Kinf(0)-tinytype(2.0005))<1e-6);
 assert(std::abs(c.AmBKt(0)-(1-w.Bdyn(0)*c.Kinf(0)))<1e-6);
 assert(std::abs(c.APf(0)-c.AmBKt(0)*c.Pinf(0)*2)<1e-6);
 assert(std::abs(c.BPf(0)-w.Bdyn(0)*c.Pinf(0)*2)<1e-6);
 auto old=c.Kinf(0);
 assert(tiny_model_cache_grid_apply(&s,&g,1.03,scratch,1)==TINY_MODEL_GRID_OUT_OF_RANGE);
 assert(tiny_model_cache_grid_apply(&s,&g,std::numeric_limits<tinytype>::quiet_NaN(),scratch,1)==TINY_MODEL_GRID_NONFINITE);
 settings.adaptive_rho=1;assert(tiny_model_cache_grid_apply(&s,&g,1,scratch,1)==TINY_MODEL_GRID_ADAPTIVE_RHO);settings.adaptive_rho=0;
 w.Q(0)=2;assert(tiny_model_cache_grid_apply(&s,&g,1,scratch,1)==TINY_MODEL_GRID_MODEL_MISMATCH);
 assert(c.Kinf(0)==old);
 Eigen::internal::set_is_malloc_allowed(true);
}

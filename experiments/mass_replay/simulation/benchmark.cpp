#include "plant.hpp"
#include "tinympc/tiny_api.hpp"
#include "tinympc/model_cache_grid.hpp"
#include <Eigen/Eigenvalues>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <vector>
#include <array>
#include <filesystem>
#include <random>
#include <iostream>
namespace mr {
using Vec=Eigen::VectorXd;using Mat=Eigen::MatrixXd;
constexpr int nx=12,nu=4,N=21,nf=208,anchors=16,budget=10;
constexpr float rho=.5f,dt=.02f;
constexpr double step_dt=.02,gravity=9.81,mass0=.032;
using Clock=std::chrono::steady_clock;
double micros(Clock::time_point a,Clock::time_point b){return std::chrono::duration<double,std::micro>(b-a).count();}
Vec q(){Vec v(12);v<<40,40,80,4,4,6,5,5,3,.15,.15,.1;return v;}
Vec r(){Vec v(4);v<<.1,.05,.05,.05;return v;}
Vec scaling(){Vec v(4);v<<gravity,100,100,30;return v;}
std::vector<float> rowmajor(const Mat&m){std::vector<float>a;for(int i=0;i<m.rows();i++)for(int j=0;j<m.cols();j++)a.push_back(float(m(i,j)));return a;}
struct Data{
 Mat A,Bfixed,Bscale;Vec Q,R,Qwork,Rwork,zero,xmin,xmax;
 std::vector<float>a,bf,bs,qv,rv,qw,rw,f,xl,xu,values,derivatives;TinyModelCacheGrid grid{};
 Data(){
  Vec x=Vec::Zero(12),u=Vec::Zero(4);u(0)=gravity;auto hover=maneuver::linearize(x,u,step_dt);
  A=hover.A.cast<float>().cast<double>();Mat b=(hover.B*scaling().asDiagonal()).cast<float>().cast<double>();Bfixed=b;Bfixed.col(0).setZero();Bscale=Mat::Zero(12,4);Bscale.col(0)=b.col(0);
  Q=q().cast<float>().cast<double>();R=r().cast<float>().cast<double>();Qwork=(Q.array()+double(rho)).matrix().cast<float>().cast<double>();Rwork=(R.array()+double(rho)).matrix().cast<float>().cast<double>();zero=Vec::Zero(12);
  xmin.resize(12);xmax.resize(12);xmin<<-2,-2,.2,-3,-3,-3,-.35,-.35,-.5,-4,-4,-4;xmax<<2,2,2,3,3,3,.35,.35,.5,4,4,4;
  a=rowmajor(A);bf=rowmajor(Bfixed);bs=rowmajor(Bscale);qv=rowmajor(Q);rv=rowmajor(R);qw=rowmajor(Qwork);rw=rowmajor(Rwork);f=rowmajor(zero);xl=rowmajor(xmin);xu=rowmajor(xmax);
 }
 Mat B(double mass)const{return Bfixed+Bscale/mass;}
 struct Factor{Mat K,P,V;};
 Factor exact(double mass)const{
  Mat b=B(mass),qa=(Qwork.array()+rho).matrix().asDiagonal(),ra=(Rwork.array()+rho).matrix().asDiagonal();Mat p=Mat::Identity(nx,nx)*rho,k,v;
  for(int i=0;i<5000;i++){v=(ra+b.transpose()*p*b).inverse();k=v*b.transpose()*p*A;Mat next=qa+A.transpose()*p*(A-b*k);next=(.5*(next+next.transpose())).eval();double err=(next-p).cwiseAbs().maxCoeff();p=next;if(err<1e-10)break;if(i==4999)throw std::runtime_error("DARE failed");}
  v=(ra+b.transpose()*p*b).inverse();k=v*b.transpose()*p*A;return{k,p,v};
 }
 static std::vector<float> pack(const Factor&f){auto v=rowmajor(f.K),p=rowmajor(f.P),q=rowmajor(f.V);v.insert(v.end(),p.begin(),p.end());v.insert(v.end(),q.begin(),q.end());return v;}
 void build(){for(int i=0;i<anchors;i++){double mass=1+.02*i,h=1e-4;auto v=pack(exact(mass));values.insert(values.end(),v.begin(),v.end());auto a=exact(mass+h),b=exact(mass-h);auto d=pack({(a.K-b.K)/(2*h),(a.P-b.P)/(2*h),(a.V-b.V)/(2*h)});derivatives.insert(derivatives.end(),d.begin(),d.end());}
  grid={nx,nu,anchors,1,.02f,rho,a.data(),bf.data(),bs.data(),qw.data(),rw.data(),f.data(),values.data(),derivatives.data(),values.size()};
 }
};
void input_bounds(TinySolver*s,float mass){s->work->u_min.row(0).setConstant(.05f-mass);s->work->u_max.row(0).setConstant(2.5f-mass);}
TinySolver* setup(const Data&d){TinySolver*s=nullptr;Vec zz=Vec::Zero(nx);if(tiny_setup(&s,d.A.cast<tinytype>(),d.B(1).cast<tinytype>(),zz.cast<tinytype>(),d.Q.cast<tinytype>().asDiagonal(),d.R.cast<tinytype>().asDiagonal(),rho,nx,nu,N,0))throw std::runtime_error("setup");
 auto*t=s->settings;t->adaptive_rho=0;t->max_iter=budget;t->check_termination=1;t->abs_pri_tol=t->abs_dua_tol=0;t->en_state_bound=t->en_input_bound=1;t->en_state_soc=t->en_input_soc=t->en_state_linear=t->en_input_linear=t->en_tv_state_linear=t->en_tv_input_linear=0;
 tinyMatrix ul=tinyMatrix::Constant(nu,N-1,-1),uu=tinyMatrix::Constant(nu,N-1,1);if(tiny_set_bound_constraints(s,d.xmin.cast<tinytype>().replicate(1,N),d.xmax.cast<tinytype>().replicate(1,N),ul,uu))throw std::runtime_error("bounds");input_bounds(s,1);return s;
}
void destroy(TinySolver*s){delete s->work;delete s->cache;delete s->settings;delete s->solution;delete s;}
void mass_model(TinySolver*s,const Data&d,float mass){const float inv=1/mass;for(int i=0;i<nx;i++)for(int j=0;j<nu;j++)s->work->Bdyn(i,j)=d.bf[i*nu+j]+d.bs[i*nu+j]*inv;}
double warm_tolerance=1e-6;int last_refresh_iterations=0;bool last_refresh_capped=false;
void refresh(TinySolver*s,const Data&d,float mass,int policy){
 last_refresh_iterations=0;last_refresh_capped=false;
 if(policy==2){int rc=tiny_model_cache_grid_apply(s,&d.grid,mass,nullptr,0);if(rc)throw std::runtime_error("grid apply "+std::to_string(rc));return;}
 mass_model(s,d,mass);auto*w=s->work;auto*c=s->cache;
 if(policy==0){tiny_precompute_and_set_cache(c,w->Adyn,w->Bdyn,w->fdyn,w->Q.asDiagonal(),w->R.asDiagonal(),nx,nu,rho,0);return;}
 tinyMatrix qa=(w->Q.array()+rho).matrix().asDiagonal(),ra=(w->R.array()+rho).matrix().asDiagonal(),p=c->Pinf,kprev=c->Kinf,k;
 for(int i=0;i<1000;i++){k=(ra+w->Bdyn.transpose()*p*w->Bdyn).inverse()*w->Bdyn.transpose()*p*w->Adyn;tinyMatrix next=qa+w->Adyn.transpose()*p*(w->Adyn-w->Bdyn*k);double err=(k-kprev).cwiseAbs().maxCoeff();p=next;last_refresh_iterations=i+1;if(err<warm_tolerance)break;kprev=k;if(i==999)last_refresh_capped=true;}
 c->Pinf=p;c->Kinf=k;c->Quu_inv=(ra+w->Bdyn.transpose()*p*w->Bdyn).inverse();c->AmBKt=(w->Adyn-w->Bdyn*k).transpose();c->C1=c->Quu_inv;c->C2=c->AmBKt;c->APf.setZero();c->BPf.setZero();
}
struct Translation{Eigen::Vector3d p,v,a;};
// Smooth vertical excursion, plus modest horizontal sinusoidal tracking.
// Peak horizontal acceleration <0.27 m/s^2, keeping tilt close to hover.
void smooth_step(double t,double start,double duration,double amplitude,double& p,double&v,double&a){double s=(t-start)/duration;if(s<=0)return;if(s>=1){p+=amplitude;return;}double s2=s*s,s3=s2*s,s4=s3*s,s5=s4*s;p+=amplitude*(10*s3-15*s4+6*s5);v+=amplitude/duration*(30*s2-60*s3+30*s4);a+=amplitude/(duration*duration)*(60*s-180*s2+120*s3);}
Translation translation(double t){Translation z;z.p={.25*std::sin(t),.15*std::sin(.7*t),1};z.v={.25*std::cos(t),.105*std::cos(.7*t),0};z.a={-.25*std::sin(t),-.0735*std::sin(.7*t),0};smooth_step(t,3,1,.35,z.p.z(),z.v.z(),z.a.z());smooth_step(t,7,1,-.35,z.p.z(),z.v.z(),z.a.z());return z;}
Eigen::Vector3d angles(double t){auto a=translation(t).a;a.z()+=gravity;auto n=a.normalized();return{-std::asin(n.y()),std::atan2(n.x(),n.z()),0};}
Eigen::Vector3d rates(double t){constexpr double h=1e-4;auto e=angles(t);Eigen::Vector3d ed=(angles(t+h)-angles(t-h))/(2*h);return{ed.x(),std::cos(e.x())*ed.y(),-std::sin(e.x())*ed.y()};}
struct Ref{Vec x,u;};
Ref reference(double t,double mass){auto tr=translation(t);auto ang=angles(t),w=rates(t);constexpr double h=1e-4;Eigen::Vector3d wd=(rates(t+h)-rates(t-h))/(2*h);Ref r;r.x=Vec::Zero(12);r.u=Vec::Zero(4);r.x.segment<3>(0)=tr.p;r.x.segment<3>(3)=tr.v;r.x.segment<3>(6)=ang;r.x.segment<3>(9)=w;r.u(0)=mass*((tr.a+Eigen::Vector3d(0,0,gravity)).norm()/gravity-1);r.u.tail<3>()=(wd-maneuver::gyro(w)).array()/scaling().tail<3>().array();return r;}
float mass_at(int scenario,double t){return float(scenario==0?1+.3*std::clamp((t-1)/9,0.,1.):(t<3.4?1:1.25));}
struct Warm{std::vector<float>x,u,vnew,znew,g,y,previousP,previousK,previousV;float previousMass;};
struct Frame{float t,mass;int scenario;Vec x0;tinyMatrix xr,ur;Warm warm;};
bool selected(int scenario,int tick){for(int k=0;k<32;k++){int chosen=int(std::lround(k*599./31));if(scenario==1&&k>=8&&k<=10)chosen=169+k-8;if(tick==chosen)return true;}return false;}
void capture(Frame&f,TinySolver*s,float previous_mass){auto*w=s->work;f.warm={rowmajor(w->x.cast<double>()),rowmajor(w->u.cast<double>()),rowmajor(w->vnew.cast<double>()),rowmajor(w->znew.cast<double>()),rowmajor(w->g.cast<double>()),rowmajor(w->y.cast<double>()),rowmajor(s->cache->Pinf.cast<double>()),rowmajor(s->cache->Kinf.cast<double>()),rowmajor(s->cache->Quu_inv.cast<double>()),previous_mass};}
void load_matrix(tinyMatrix&m,const std::vector<float>&v){int k=0;for(int i=0;i<m.rows();i++)for(int j=0;j<m.cols();j++)m(i,j)=v[k++];}
void load_frame(TinySolver*s,const Data&d,const Frame&f){auto*w=s->work;auto*c=s->cache;auto&a=f.warm;load_matrix(w->x,a.x);load_matrix(w->u,a.u);load_matrix(w->vnew,a.vnew);load_matrix(w->znew,a.znew);load_matrix(w->g,a.g);load_matrix(w->y,a.y);w->v=w->vnew;w->z=w->znew;w->Xref=f.xr;w->Uref=f.ur;input_bounds(s,f.mass);load_matrix(c->Pinf,a.previousP);load_matrix(c->Kinf,a.previousK);load_matrix(c->Quu_inv,a.previousV);mass_model(s,d,a.previousMass);c->AmBKt=(w->Adyn-w->Bdyn*c->Kinf).transpose();c->C1=c->Quu_inv;c->C2=c->AmBKt;c->APf.setZero();c->BPf.setZero();}
Frame make_frame(int scenario,double t,float mass,const Vec&x){Frame f;f.t=float(t);f.mass=mass;f.scenario=scenario;f.x0=x;f.xr.resize(nx,N);f.ur.resize(nu,N-1);for(int k=0;k<N;k++){auto rr=reference(t+k*step_dt,mass);f.xr.col(k)=rr.x.cast<tinytype>();if(k<N-1)f.ur.col(k)=rr.u.cast<tinytype>();}return f;}
void shift(tinyMatrix&m){for(int k=0;k<m.cols()-1;k++)m.col(k)=m.col(k+1);}
void prepare(TinySolver*s,const Frame&f,bool first){auto*w=s->work;if(first){w->x=w->v=w->vnew=f.xr;w->u=w->z=w->znew=f.ur;w->g.setZero();w->y.setZero();}else{for(auto*m:{&w->x,&w->u,&w->vnew,&w->znew,&w->g,&w->y})shift(*m);w->v=w->vnew;w->z=w->znew;}w->x.col(0)=f.x0.cast<tinytype>();w->v.col(0)=w->vnew.col(0)=f.x0.cast<tinytype>();w->g.col(0).setZero();w->Xref=f.xr;w->Uref=f.ur;input_bounds(s,f.mass);}
Vec plant_step(const Vec&x,const Vec&un,double mass){Vec physical=un.array()*scaling().array();physical(0)=gravity*(mass+un(0))/mass;return maneuver::step(x,physical,step_dt,5);}
double radius(TinySolver*s){Mat a=(s->work->Adyn-s->work->Bdyn*s->cache->Kinf).cast<double>();Eigen::EigenSolver<Mat>e(a,false);return e.eigenvalues().cwiseAbs().maxCoeff();}
double mineig(const tinyMatrix&m){Mat a=(.5f*(m+m.transpose())).cast<double>();Eigen::SelfAdjointEigenSolver<Mat>e(a);return e.eigenvalues().minCoeff();}
double dare_residual(TinySolver*s){Mat a=s->work->Adyn.cast<double>(),b=s->work->Bdyn.cast<double>(),p=s->cache->Pinf.cast<double>();Mat qa=(s->work->Q.cast<double>().array()+rho).matrix().asDiagonal(),ra=(s->work->R.cast<double>().array()+rho).matrix().asDiagonal();Mat v=(ra+b.transpose()*p*b).inverse();return (qa+a.transpose()*p*(a-b*v*b.transpose()*p*a)-p).norm()/p.norm();}
// Keep the same initial perturbations on libc++ and libstdc++.
// The latter returned the second normal variate first on the original host.
static void perturb_start(Vec& x, unsigned seed) {
  std::mt19937 rng(seed);
  auto draw = [&]() {
    const double lo = rng();
    const double hi = rng();
    return std::ldexp(lo + std::ldexp(hi, 32), -63) - 1.;
  };
  const int components[] = {0, 1, 2, 9, 10, 11};
  for (int i = 0; i < 6; i += 2) {
    double u, v, s;
    do {
      u = draw();
      v = draw();
      s = u*u + v*v;
    } while (s >= 1. || s == 0.);
    const double factor = std::sqrt(-2.*std::log(s)/s);
    x(components[i]) += .005*(v*factor);
    x(components[i+1]) += .005*(u*factor);
  }
}

std::vector<Frame> closed_loop(const Data&d,const std::string&dir){
 std::ofstream out(dir+"/closed_loop.csv");out<<std::setprecision(10)<<"scenario,policy,seed,t,mass,px,py,pz,rx,ry,rz,vx,vy,vz,roll,pitch,yaw,p,q,r,du0,du1,du2,du3,position_error,stage_cost,state_violation,input_violation,primal_state,primal_input,prepare_us,refresh_us,solve_us,total_us,refreshed\n";
 std::vector<Frame> exported;const char*names[]={"fixed","exact","grid"};
 for(int scenario=0;scenario<2;scenario++)for(int seed=0;seed<5;seed++)for(int ip=0;ip<3;ip++){int policy=(ip+seed)%3;TinySolver*s=setup(d);Vec x=reference(0,1).x;if(seed){perturb_start(x, 817+seed);}float previous_mass=1;
  for(int tick=0;tick<600;tick++){double t=tick*step_dt;float mass=mass_at(scenario,t);Frame f=make_frame(scenario,t,mass,x);
   auto t0=Clock::now();prepare(s,f,tick==0);auto t1=Clock::now();bool chosen=seed==0&&policy==1&&selected(scenario,tick);if(chosen)capture(f,s,previous_mass);auto tr=Clock::now();bool changed=mass!=previous_mass;if(policy&&changed)refresh(s,d,mass,policy==1?0:2);auto t2=Clock::now();tiny_solve(s);auto t3=Clock::now();Vec cmd=s->solution->u.col(0).cast<double>();if(!cmd.allFinite()||!x.allFinite())throw std::runtime_error("nonfinite closed loop");if(s->solution->iter!=budget)throw std::runtime_error("iteration mismatch");
   auto ref=reference(t,mass);Vec ex=x-ref.x,eu=cmd-ref.u;double stage=((d.Qwork.array()*ex.array().square()).sum()+(d.Rwork.array()*eu.array().square()).sum()),sv=0,iv=0;for(int i=0;i<nx;i++)sv=std::max({sv,d.xmin(i)-x(i),x(i)-d.xmax(i)});for(int i=0;i<nu;i++)iv=std::max({iv,double(s->work->u_min(i,0))-cmd(i),cmd(i)-double(s->work->u_max(i,0))});
   out<<(scenario==0?"drift":"jump")<<","<<names[policy]<<","<<seed<<","<<t<<","<<mass;for(int i=0;i<3;i++)out<<","<<x(i);for(int i=0;i<3;i++)out<<","<<ref.x(i);for(int i=3;i<12;i++)out<<","<<x(i);for(int i=0;i<4;i++)out<<","<<cmd(i);out<<","<<ex.head(3).norm()<<","<<stage<<","<<sv<<","<<iv<<","<<s->work->primal_residual_state<<","<<s->work->primal_residual_input<<","<<micros(t0,t1)<<","<<micros(tr,t2)<<","<<micros(t2,t3)<<","<<(micros(t0,t1)+micros(tr,t3))<<","<<(policy&&changed)<<"\n";
   if(chosen)exported.push_back(f);
   x=plant_step(x,cmd,mass);previous_mass=mass;
  }std::cerr<<"completed "<<scenario<<" "<<names[policy]<<" seed"<<seed<<"\n";destroy(s);
 }return exported;
}
void array(std::ofstream&o,const char*name,const std::vector<float>&v){o<<"inline const tinytype "<<name<<"["<<v.size()<<"]={";for(size_t i=0;i<v.size();i++){if(i)o<<",";o<<std::scientific<<std::setprecision(9)<<v[i]<<"f";}o<<"};\n";}
void export_headers(const Data&d,const std::vector<Frame>&frames,const std::string&dir){
 std::ofstream m(dir+"/mass_model_data.hpp");m<<"#pragma once\n#include \"tinympc/types.hpp\"\nnamespace mass_replay_data {\nconstexpr int nx=12,nu=4,N=21;constexpr tinytype dt=.02f,rho=.5f;\n";array(m,"A",d.a);array(m,"B_fixed",d.bf);array(m,"B_scale",d.bs);array(m,"Q",d.qv);array(m,"R",d.rv);array(m,"Q_work",d.qw);array(m,"R_work",d.rw);array(m,"f",d.f);array(m,"x_min",d.xl);array(m,"x_max",d.xu);m<<"}\n";
 std::ofstream b(dir+"/mass_grid_bank.hpp");b<<"#pragma once\n#include \"mass_model_data.hpp\"\n#include \"tinympc/model_cache_grid.hpp\"\nnamespace mass_replay_data {\n";array(b,"values",d.values);array(b,"derivatives",d.derivatives);b<<"inline const TinyModelCacheGrid bank={nx,nu,16,1.f,.02f,rho,A,B_fixed,B_scale,Q_work,R_work,f,values,derivatives,3328};\n}\n";
 std::ofstream t(dir+"/mass_trace.hpp");t<<"#pragma once\n#include \"mass_model_data.hpp\"\nnamespace mass_replay_data {\nstruct TraceFrame {float t,mass;int scenario;float x0[12],Xref[252],Uref[80];};\nconstexpr int trace_count="<<frames.size()<<";\ninline const TraceFrame trace_frames[trace_count]={\n";
 auto vec=[&](const std::vector<float>&v){t<<"{";for(size_t i=0;i<v.size();i++){if(i)t<<",";t<<std::scientific<<std::setprecision(9)<<v[i]<<"f";}t<<"}";};
 for(size_t i=0;i<frames.size();i++){auto&f=frames[i];t<<"{"<<std::scientific<<std::setprecision(9)<<f.t<<"f,"<<f.mass<<"f,"<<f.scenario<<",";vec(rowmajor(f.x0));t<<",";vec(rowmajor(f.xr.cast<double>()));t<<",";vec(rowmajor(f.ur.cast<double>()));t<<"}"<<(i+1==frames.size()?"\n":",\n");}t<<"};\n}\n";
 std::ofstream w(dir+"/mass_warm_trace.hpp");w<<"#pragma once\n#include \"mass_trace.hpp\"\nnamespace mass_replay_data {\nstruct WarmFrame {float x[252],u[80],vnew[252],znew[80],g[252],y[80],previousP[144],previousK[48],previousV[16],previousMass;};\ninline const WarmFrame warm_frames[trace_count]={\n";
 auto wvec=[&](const std::vector<float>&v){w<<"{";for(size_t i=0;i<v.size();i++){if(i)w<<",";w<<std::scientific<<std::setprecision(9)<<v[i]<<"f";}w<<"}";};
 for(size_t i=0;i<frames.size();i++){const auto&a=frames[i].warm;w<<"{";int count=0;for(const auto*v:{&a.x,&a.u,&a.vnew,&a.znew,&a.g,&a.y,&a.previousP,&a.previousK,&a.previousV}){if(count++)w<<",";wvec(*v);}w<<","<<std::scientific<<std::setprecision(9)<<a.previousMass<<"f}"<<(i+1==frames.size()?"\n":",\n");}w<<"};\n}\n";
}
void install_double(TinySolver*s,const Data&d,float mass){mass_model(s,d,mass);auto e=d.exact(mass);auto*c=s->cache;auto*w=s->work;c->Pinf=e.P.cast<float>();c->Kinf=e.K.cast<float>();c->Quu_inv=e.V.cast<float>();c->AmBKt=(w->Adyn-w->Bdyn*c->Kinf).transpose();c->C1=c->Quu_inv;c->C2=c->AmBKt;c->APf.setZero();c->BPf.setZero();}
void replay(const Data&d,const std::vector<Frame>&frames,const std::string&dir){
 std::ofstream o(dir+"/desktop_replay.csv");o<<std::setprecision(10)<<"repeat,frame,scenario,t,mass,policy,refresh_us,solve_us,total_us,first_input_l2,force_error_N,angular_accel_error,primal_state,primal_input,dare_relative,spectral_radius,min_P,min_V\n";
 std::ofstream sweep(dir+"/warm_accuracy_sweep.csv");sweep<<std::setprecision(12)<<"frame,scenario,t,mass,previous_mass,policy,tolerance,iterations,capped,input_l2_vs_cold,input_l2_vs_tight_oracle,force_error_vs_cold_N,refresh_us,solve_us,dare_relative\n";
 const char*names[]={"cold","warm","grid"};TinySolver*canonical=setup(d),*trial=setup(d),*oracle=setup(d);
 for(int rep=0;rep<10;rep++)for(int j=0;j<int(frames.size());j++){auto&f=frames[j];load_frame(canonical,d,f);refresh(canonical,d,f.mass,0);tiny_solve(canonical);Vec uref=canonical->solution->u.col(0).cast<double>();
   for(int order=0;order<3;order++){int policy=(order+rep+j)%3;load_frame(trial,d,f);auto t0=Clock::now();refresh(trial,d,f.mass,policy);auto t1=Clock::now();tiny_solve(trial);auto t2=Clock::now();Vec delta=trial->solution->u.col(0).cast<double>()-uref;
    o<<rep<<","<<j<<","<<f.scenario<<","<<f.t<<","<<f.mass<<","<<names[policy]<<","<<micros(t0,t1)<<","<<micros(t1,t2)<<","<<micros(t0,t2)<<","<<delta.norm()<<","<<std::abs(delta(0))*gravity*mass0<<","<<(delta.tail(3).array()*scaling().tail(3).array()).matrix().norm()<<","<<trial->work->primal_residual_state<<","<<trial->work->primal_residual_input<<","<<dare_residual(trial)<<","<<radius(trial)<<","<<mineig(trial->cache->Pinf)<<","<<mineig(trial->cache->Quu_inv)<<"\n";
   }
   if(rep==0){load_frame(oracle,d,f);install_double(oracle,d,f.mass);tiny_solve(oracle);Vec tight=oracle->solution->u.col(0).cast<double>();
    for(int mode=0;mode<6;mode++){double tol=mode<2?1e-5:std::array<double,4>{1e-5,1e-6,3e-7,1e-7}[mode-2];int policy=mode==0?0:mode==1?2:1;warm_tolerance=tol;load_frame(trial,d,f);auto t0=Clock::now();refresh(trial,d,f.mass,policy);auto t1=Clock::now();tiny_solve(trial);auto t2=Clock::now();Vec cmd=trial->solution->u.col(0).cast<double>();sweep<<j<<","<<f.scenario<<","<<f.t<<","<<f.mass<<","<<f.warm.previousMass<<","<<names[policy]<<","<<tol<<","<<last_refresh_iterations<<","<<last_refresh_capped<<","<<(cmd-uref).norm()<<","<<(cmd-tight).norm()<<","<<std::abs(cmd(0)-uref(0))*gravity*mass0<<","<<micros(t0,t1)<<","<<micros(t1,t2)<<","<<dare_residual(trial)<<"\n";}warm_tolerance=1e-6;
   }
 }destroy(canonical);destroy(trial);destroy(oracle);
}
void validate(const Data&d,const std::string&dir){TinySolver*s=setup(d);double maxP=0,maxK=0,maxV=0,minP=1e99,minV=1e99,maxR=0,maxDARE=0;for(int i=0;i<=300;i++){float mass=float(1+.001*i);refresh(s,d,mass,2);auto e=d.exact(double(mass));maxP=std::max(maxP,(s->cache->Pinf.cast<double>()-e.P).norm()/e.P.norm());maxK=std::max(maxK,(s->cache->Kinf.cast<double>()-e.K).norm()/e.K.norm());maxV=std::max(maxV,(s->cache->Quu_inv.cast<double>()-e.V).norm()/e.V.norm());minP=std::min(minP,mineig(s->cache->Pinf));minV=std::min(minV,mineig(s->cache->Quu_inv));maxR=std::max(maxR,radius(s));maxDARE=std::max(maxDARE,dare_residual(s));}
 std::ofstream o(dir+"/validation.json");o<<std::setprecision(12)<<"{\"mass_samples\":301,\"max_P_relative_error\":"<<maxP<<",\"max_K_relative_error\":"<<maxK<<",\"max_V_relative_error\":"<<maxV<<",\"min_P_eigenvalue\":"<<minP<<",\"min_V_eigenvalue\":"<<minV<<",\"max_closed_loop_radius\":"<<maxR<<",\"max_relative_DARE_residual\":"<<maxDARE<<",\"bank_factor_bytes\":"<<(d.values.size()+d.derivatives.size())*4<<"}\n";
 if(minP<=0||minV<=0||maxR>=1||maxP>1e-3||maxK>1e-3||maxV>1e-3)throw std::runtime_error("mass grid validation failed");destroy(s);
}
} // namespace mr
int main(int argc,char**argv){try{static_assert(sizeof(tinytype)==4,"compile with TINY_USE_FLOAT");std::string dir=argc>1?argv[1]:".";std::filesystem::create_directories(dir);mr::Data data;data.build();mr::validate(data,dir);auto frames=mr::closed_loop(data,dir);mr::export_headers(data,frames,dir);mr::replay(data,frames,dir);return 0;}catch(const std::exception&e){std::cerr<<"ERROR "<<e.what()<<"\n";return 1;}}

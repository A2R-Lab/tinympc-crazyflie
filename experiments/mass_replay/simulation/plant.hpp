#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace maneuver {
constexpr int NX=12, NU=4;
constexpr double DT=.02, GRAVITY=9.81, MASS=.032;
constexpr double JX=1.4e-5, JY=1.4e-5, JZ=2.17e-5;
using Vec=Eigen::VectorXd;
using Mat=Eigen::MatrixXd;
// State: world position, world velocity, ZYX Euler angles, body rates.
// Input: total thrust / mass and three body torques / respective inertias.
// World z is up; body +z is the thrust axis. No drag, motor lag, or sensor noise.
inline Eigen::Vector3d thrust_axis(double ph,double th,double ps) {
  const double sp=std::sin(ph),cp=std::cos(ph),st=std::sin(th),ct=std::cos(th),sy=std::sin(ps),cy=std::cos(ps);
  return {cy*st*cp+sy*sp, sy*st*cp-cy*sp, ct*cp};
}
inline Eigen::Vector3d gyro(const Eigen::Vector3d &w) {
  return {(JY-JZ)/JX*w.y()*w.z(),(JZ-JX)/JY*w.x()*w.z(),(JX-JY)/JZ*w.x()*w.y()};
}
inline Vec dynamics(const Vec& x,const Vec& u) {
  Vec d=Vec::Zero(NX);
  const double ph=x(6),th=x(7),ps=x(8),sp=std::sin(ph),cp=std::cos(ph),ct=std::cos(th),tt=std::tan(th);
  if(std::abs(ct)<1e-5) throw std::runtime_error("Euler pitch singularity");
  const double p=x(9),q=x(10),r=x(11);
  d.segment<3>(0)=x.segment<3>(3);
  d.segment<3>(3)=u(0)*thrust_axis(ph,th,ps); d(5)-=GRAVITY;
  d(6)=p+sp*tt*q+cp*tt*r; d(7)=cp*q-sp*r; d(8)=(sp*q+cp*r)/ct;
  d.segment<3>(9)=u.segment<3>(1)+gyro(x.segment<3>(9));
  return d;
}
inline void jacobians(const Vec& x,const Vec& u,Mat& A,Mat& B) {
  A=Mat::Zero(NX,NX); B=Mat::Zero(NX,NU);
  const double ph=x(6),th=x(7),ps=x(8),sp=std::sin(ph),cp=std::cos(ph),st=std::sin(th),ct=std::cos(th),sy=std::sin(ps),cy=std::cos(ps),tt=std::tan(th);
  if(std::abs(ct)<1e-5) throw std::runtime_error("Euler pitch singularity");
  const double p=x(9),q=x(10),r=x(11);
  A.block<3,3>(0,3).setIdentity();
  A.block<3,1>(3,6)=u(0)*Eigen::Vector3d(-cy*st*sp+sy*cp,-sy*st*sp-cy*cp,-ct*sp);
  A.block<3,1>(3,7)=u(0)*Eigen::Vector3d(cy*ct*cp,sy*ct*cp,-st*cp);
  A.block<3,1>(3,8)=u(0)*Eigen::Vector3d(-sy*st*cp+cy*sp,cy*st*cp+sy*sp,0);
  A(6,6)=tt*(cp*q-sp*r); A(6,7)=(sp*q+cp*r)/(ct*ct);
  A(7,6)=-sp*q-cp*r;
  A(8,6)=(cp*q-sp*r)/ct; A(8,7)=tt*(sp*q+cp*r)/ct;
  A.block<3,3>(6,9)<<1,sp*tt,cp*tt,0,cp,-sp,0,sp/ct,cp/ct;
  A(9,10)=(JY-JZ)/JX*r; A(9,11)=(JY-JZ)/JX*q;
  A(10,9)=(JZ-JX)/JY*r; A(10,11)=(JZ-JX)/JY*p;
  A(11,9)=(JX-JY)/JZ*q; A(11,10)=(JX-JY)/JZ*p;
  B.block<3,1>(3,0)=thrust_axis(ph,th,ps); B.block<3,3>(9,1).setIdentity();
}
struct Model {Mat A,B; Vec f;};
// Freeze the continuous Jacobian at (x,u), retain its affine offset, and
// discretize its augmented system using the degree-four exponential series.
// This is a local LTI prediction over the MPC horizon, with ZOH inputs.
inline Model linearize(const Vec& x,const Vec& u,double dt=DT) {
  Mat Ac,Bc; jacobians(x,u,Ac,Bc);
  Vec c=dynamics(x,u)-Ac*x-Bc*u;
  // E's bottom NU+1 rows are identically zero: use top-block recurrences.
  Mat H(NX,NX+NU+1); H<<Ac,Bc,c;
  Mat power=dt*H, accum=power;
  for(int k=2;k<=4;k++) {power=(dt/double(k))*Ac*power; accum+=power;}
  Model m; m.A=Mat::Identity(NX,NX)+accum.leftCols(NX);
  m.B=accum.middleCols(NX,NU); m.f=accum.col(NX+NU); return m;
}
inline Vec step(const Vec& initial,const Vec& u,double dt=DT,int substeps=5) {
  Vec x=initial; const double h=dt/substeps;
  for(int i=0;i<substeps;i++) {
    Vec k1=dynamics(x,u),k2=dynamics(x+.5*h*k1,u),k3=dynamics(x+.5*h*k2,u),k4=dynamics(x+h*k3,u);
    x+=h/6*(k1+2*k2+2*k3+k4);
  } return x;
}
struct Translation {Eigen::Vector3d p,v,a;};
// Scenario 0: established level circle, radius 1 m, speed 2.5 m/s, yaw 0.
// Scenario 1: initial 3 m/s, braking begins at t=1 s and lasts 0.6 s.
// Negative times extend the initial velocity; altitude is 1 m in both cases.
inline Translation translation(int scenario,double t) {
  Translation z; z.p=Eigen::Vector3d(0,0,1);z.v.setZero();z.a.setZero();
  if(scenario==0) {
    const double w=2.5,c=std::cos(w*t),s=std::sin(w*t);
    z.p=Eigen::Vector3d(c,s,1);z.v=Eigen::Vector3d(-w*s,w*c,0);z.a=Eigen::Vector3d(-w*w*c,-w*w*s,0);
  } else if(scenario==1) {
    constexpr double v0=3,T=.6;
    t-=1; z.p.x()=3;
    if(t<=0) {z.p.x()+=v0*t;z.v.x()=v0;}
    else if(t>=T) z.p.x()+=.5*v0*T;
    else {
      const double s=t/T,s2=s*s,s3=s2*s,s4=s3*s,s5=s4*s,s6=s5*s;
      z.p.x()+=v0*T*(s-2.5*s4+3*s5-s6);
      z.v.x()=v0*(1-10*s3+15*s4-6*s5);
      z.a.x()=v0/T*(-30*s2+60*s3-30*s4);
    }
  } else throw std::invalid_argument("scenario must be 0 or 1");
  return z;
}
inline Eigen::Vector3d desired_angles(int scenario,double t) {
  Eigen::Vector3d a=translation(scenario,t).a;a.z()+=GRAVITY;
  const auto n=a.normalized();
  return {-std::asin(n.y()),std::atan2(n.x(),n.z()),0};
}
inline Eigen::Vector3d desired_rates(int scenario,double t) {
  constexpr double h=1e-4;
  const Eigen::Vector3d e=desired_angles(scenario,t),ed=(desired_angles(scenario,t+h)-desired_angles(scenario,t-h))/(2*h);
  // Inverse ZYX Euler-rate map; desired yaw is constant.
  return {ed.x()-std::sin(e.y())*ed.z(),std::cos(e.x())*ed.y()+std::sin(e.x())*std::cos(e.y())*ed.z(),-std::sin(e.x())*ed.y()+std::cos(e.x())*std::cos(e.y())*ed.z()};
}
struct Reference {Vec x,u; Eigen::Vector3d acc;};
inline Reference reference(int scenario,double t) {
  constexpr double h=1e-4;
  const auto tr=translation(scenario,t);const auto ang=desired_angles(scenario,t),w=desired_rates(scenario,t);
  const Eigen::Vector3d wd=(desired_rates(scenario,t+h)-desired_rates(scenario,t-h))/(2*h);
  Reference r;r.x=Vec::Zero(NX);r.u=Vec::Zero(NU);r.acc=tr.a;
  r.x.segment<3>(0)=tr.p;r.x.segment<3>(3)=tr.v;r.x.segment<3>(6)=ang;r.x.segment<3>(9)=w;
  r.u(0)=(tr.a+Eigen::Vector3d(0,0,GRAVITY)).norm();r.u.segment<3>(1)=wd-gyro(w);
  return r;
}
} // namespace maneuver

"""Create matched MPC replay problems and independent high-accuracy OSQP answers."""
from pathlib import Path
import json
import re
import numpy as np
import scipy.linalg as la
import scipy.sparse as sp
import osqp

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'build/convergence/results'
OUT.mkdir(parents=True, exist_ok=True)
source = (ROOT / 'TinyMPC/examples/problem_data/quadrotor_20hz_params.hpp').read_text()
def array(name):
    return np.fromstring(re.search(r'\b'+name+r'\[[^]]+\]\s*=\s*\{([^}]+)', source).group(1), sep=',')
nx, nu, N = 12, 4, 10
A, B = array('Adyn_data').reshape(nx,nx), array('Bdyn_data').reshape(nx,nu)
Q, R = np.diag(array('Q_data')), np.diag(array('R_data'))
P = la.solve_discrete_are(A,B,Q,R)
xb = np.array([5,5,5,.6,.6,.8,3,3,3,8,8,5])
ub = np.full(nu,.3)
with (OUT/'model.txt').open('w') as f:
    f.write(f'{nx} {nu} {N}\n')
    for v in [A,B,Q,R,P,xb,ub]: np.savetxt(f,np.atleast_2d(v),fmt='%.17g')
H = sp.block_diag([Q]*(N-1)+[P]+[R]*(N-1),format='csc')
nv = H.shape[0]
E = sp.lil_matrix((nx*N,nv)); E[:nx,:nx]=np.eye(nx)
for k in range(N-1):
    row=slice(nx*(k+1),nx*(k+2))
    E[row,nx*k:nx*(k+1)]=-A
    E[row,nx*(k+1):nx*(k+2)]=np.eye(nx)
    E[row,nx*N+nu*k:nx*N+nu*(k+1)]=-B
C=sp.vstack([E,sp.eye(nv)],format='csc')
bounds=np.r_[np.tile(xb,N),np.tile(ub,N-1)]
l=np.r_[np.zeros(nx*N),-bounds]; upper=np.r_[np.zeros(nx*N),bounds]
qp=osqp.OSQP()
qp.setup(P=sp.triu(H,format='csc'),q=np.zeros(nv),A=C,l=l,u=upper,verbose=False,
         eps_abs=1e-9,eps_rel=1e-9,max_iter=100000,polishing=True)
def reference(x0,ref):
    q=np.r_[np.concatenate([-Q@ref[:,k] if k<N-1 else -P@ref[:,k] for k in range(N)]),np.zeros(nu*(N-1))]
    l[:nx]=x0;upper[:nx]=x0
    qp.update(q=q,l=l,u=upper)
    sol=qp.solve()
    if sol.info.status!='solved': raise RuntimeError(sol.info.status)
    trajectory=sol.x[:nx*N].reshape(N,nx).T
    inputs=sol.x[nx*N:].reshape(N-1,nu).T
    e=trajectory-ref
    obj=.5*sum(e[:,k]@(P if k==N-1 else Q)@e[:,k] for k in range(N))+.5*np.sum(inputs*(R@inputs))
    return obj,inputs[:,0]
problems=[]
for split,seed in enumerate([327,912]):
    rng=np.random.default_rng(seed)
    for scenario in range(4):
        x0=np.zeros(nx);x0[:3]=rng.uniform(-.8,.8,3);x0[3:5]=rng.uniform(-.08,.08,2)
        for step in range(30 if scenario==3 else 40):
            if scenario==3:
                x0=np.zeros(nx);x0[:3]=rng.uniform(-1.5,1.5,3);x0[3:6]=rng.uniform(-.12,.12,3);x0[6:9]=rng.uniform(-.4,.4,3)
            ref=np.zeros((nx,N))
            if scenario in [1,2]:
                ts=(step+np.arange(N))*.05+split*.4
                ref[0]=.7*np.sin(ts);ref[1]=.4*np.sin(2*ts);ref[2]=.4
                ref[6]=.7*np.cos(ts);ref[7]=.8*np.cos(2*ts)
            elif scenario==3: ref[:3]=rng.uniform(-1,1,(3,1))
            obj,u0=reference(x0,ref)
            problems.append((len(problems),split,scenario,0 if scenario==3 else step,obj,x0.copy(),ref.copy()))
            x0=A@x0+B@u0
            if scenario==2 and step in [6,18,28]: x0[6:9]+=rng.uniform(-.35,.35,3)
with (OUT/'problems.txt').open('w') as f:
    f.write(f'{len(problems)}\n')
    for i,split,scenario,step,obj,x0,ref in problems:
        f.write(f'{i} {split} {scenario} {step} {obj:.17g}\n')
        np.savetxt(f,x0[None,:],fmt='%.17g');np.savetxt(f,ref,fmt='%.17g')
metadata={'model_source':'examples/problem_data/quadrotor_20hz_params.hpp','N':N,'nx':nx,'nu':nu,
          'seeds':[327,912],'scenarios':['hover','tracking','disturbance','cold_random'],
          'problems':len(problems),'terminal_cost':'unpenalized DARE; fixed for every variant',
          'precision':'double','primal_tolerance':1e-4,'reduced_stationarity_tolerance':1e-3,
          'max_iterations':5000,'reference':'OSQP '+osqp.__version__,'reference_tolerance':1e-9,
          'dataset':'shared replay of OSQP-controlled trajectories; each variant sees identical QPs'}
(OUT/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
with (OUT/'sweep.txt').open('w') as f:
    for rho in [.1,1,5,10,20,40,60,85,300]:
        f.write(f'fixed_rho{rho:g} fixed reuse {rho} 1 1 1 0 0 0\n')
print(f'Prepared {len(problems)} reference-verified problems in {OUT}')

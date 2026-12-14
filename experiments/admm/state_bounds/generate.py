import numpy as np, scipy.sparse as sp, osqp
from pathlib import Path
def tokens(name):
    return iter(Path(name+'.txt').read_text().split())
def get(t,*dims):
    return np.array([float(next(t)) for _ in range(np.prod(dims))]).reshape(dims)
t=tokens('model')
nx,nu,N=map(int,[next(t) for _ in range(3)])
A,B,Q,R,P,xb,ub=[get(t,*s) for s in [(12,12),(12,4),(12,12),(4,4),(12,12),(12,),(4,)]]
out=open('apps/flip_mpc/src/data.h','w')
def save(name,a):
    a=np.asarray(a)
    print('static const float',name+''.join('[%s]'%s for s in a.shape)+'='+fmt(a)+';',file=out)
def fmt(a):
    if a.ndim==0:return '%.9ef'%a
    return '{'+(',\n' if a.ndim>1 else ',').join(fmt(x) for x in a)+'}'
for name in ['A','B','Q','R','P','xb','ub']:save(name,globals()[name])
save('Kt',np.linalg.solve(R+B.T@P@B,B.T@P@A))
dx=np.array([np.ones(nx)*40,10*Q.diagonal()])
du=np.array([np.ones(nu)*40,10*R.diagonal()])
save('dx',dx);save('du',du)
caches=[]
for x,u in zip(dx,du):
    S=P+np.diag(x)
    cache=[]
    for _ in range(N-1):
        H=np.linalg.inv(R+np.diag(u)+B.T@S@B)
        K=H@B.T@S@A
        F=(A-B@K).T
        cache.insert(0,(H,K,F))
        S=Q+np.diag(x)+A.T@S@F.T
        S=(S+S.T)/2
    caches.append(cache)
for i,name in enumerate(['Hinv','K','F']): save(name,[[row[i] for row in c] for c in caches])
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
t=tokens('problems')
data=[]
for _ in range(int(next(t))):
    idx,split,scenario,step=[int(next(t)) for j in range(4)]
    oracle=float(next(t)); x=get(t,12); ref=get(t,12,10)
    if split!=1:continue
    obj,u=reference(x,ref)
    assert abs(obj-oracle)<1e-5
    data.append((int(step==0),x,np.vstack([ref.T[:-1]@(-Q),-P@ref[:,-1]]),ref[:,-2],u))
assert len(data)==150 and data[0][0]
for name,col in zip(['resetCase','x0','qref','terminal','opt'],zip(*data)):save(name,col)

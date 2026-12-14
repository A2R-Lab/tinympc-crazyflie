import numpy as np,scipy.sparse as sp,osqp
Q=np.diag([400,400,600,2,2,3,6,6,24,.1,.1,.15,1,1,1,1])
R=150*np.eye(4)
def problem(src,i):
 obs=src['snap'][i].astype(float)
 end=src['terminal'][i]
 x=obs[:16];ff=obs[16:64].reshape(12,4);warm=obs[64:160]
 path=obs[160:].reshape(12,400)
 a=path[:,:256].reshape(12,16,16);b=path[:,256:320].reshape(12,16,4)
 M=np.zeros((16,48));c=x.copy();H=np.kron(np.eye(12),R);f=np.zeros(48)
 for k in range(12):
  M=a[k]@M;M[:,4*k:4*k+4]+=b[k];c=a[k]@c
  W=end if k==11 else Q
  H+=M.T@W@M;f+=M.T@W@c
 lo=-ff.ravel();hi=1+lo
 qp=osqp.OSQP()
 qp.setup(P=sp.csc_matrix(np.triu(H)),q=f,A=sp.eye(48,format='csc'),l=lo,u=hi,eps_abs=1e-10,eps_rel=1e-10,max_iter=50000,verbose=False)
 sol=qp.solve()
 assert sol.info.status=='solved'
 opt=sol.x-lo
 assert np.max(abs(opt-np.clip(opt-(H@sol.x+f)/150,0,1)))<1e-7
 # Original experiment's diagonal scaling, restricted to absolute motor bounds
 weight=1/np.sqrt(np.diag(np.linalg.inv(H)))
 weight*=2/weight.mean()
 def cache(rho):
  P=end.copy();table=[]
  for k in reversed(range(12)):
   V=np.linalg.inv(R+np.diag(rho[4*k:4*k+4])+b[k].T@P@b[k]); K=V@b[k].T@P@a[k]
   table.insert(0,np.r_[K.ravel(),V.ravel()])
   P=Q+a[k].T@P@(a[k]-b[k]@K);P=(P+P.T)/2
  return table
 return x,ff,warm,path,opt,weight,np.array([cache(np.full(48,2)),cache(weight)])
def active(u):return ''.join('L' if x<=1e-6 else 'H' if x>=1-1e-6 else '-' for x in u)
if __name__=='__main__':
 for i in range(8):
  t=dict(np.load(f'traces/{i}.npz'));print(i)
  for j,k in enumerate(t['tick']):
   _,_,_,_,opt,_,_=problem(t,j)
   f=active(opt[:4]);g=active(t['ref'][j])
   if f+g!='--------':print(k,f,g)

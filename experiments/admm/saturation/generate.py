from qp import *
import json,csv
# tick is the actuator application time, one tick after solve
windows=[(0,129,131),(1,129,131),(2,472,476),(3,464,471),(4,67,73),(4,464,475),(5,65,74),(5,532,540),(6,260,262),(7,259,264),(7,288,294)]
rows=[];start=[];seeds=[];payload=[]
for n,(src,first,last) in enumerate(windows):
 t=dict(np.load(f'traces/{src}.npz'))
 previous='----'
 for j,k in enumerate(t['tick']):
  if not first<=k<=last:continue
  x,ff,warm,path,opt,weight,cache=problem(t,j)
  face=active(opt[:4]);before=previous
  entry=any(c!='-' and c!=b for b,c in zip(before,face))
  exit=any(b!='-' and c!=b for b,c in zip(before,face))
  assert not (entry and exit)
  phase='entry' if entry else 'exit' if exit else 'held' if face!='----' else 'free'
  if k==first:
   assert face=='----';seeds.append(warm)
  start.append(n+1 if k==first else 0)
  rows.append(dict(index=len(rows),window=n,src=src,tick=k,phase=phase,active=face,flight=active(t['ref'][j]),preview=active(opt).count('H')+active(opt).count('L')))
  payload.append((x,ff,path,opt,weight,cache,t['ref'][j]))
  previous=face
 assert previous=='----'
x,ff,path,opt,weight,cache,flight=map(np.array,zip(*payload))
ab,index=np.unique(path[:,:,:320].reshape(-1,320),axis=0,return_inverse=True)
kg,ki=np.unique(path[:,:,320:].reshape(-1,80),axis=0,return_inverse=True)
assert max(len(ab),len(kg))<256
with open('cases.csv','w') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
np.savez_compressed('qp.npz',x=x,ff=ff,path=path,opt=opt,weight=weight,cache=cache,flight=flight,seeds=seeds,start=start)
out=open('apps/flip_mpc/src/data.h','w')
def fmt(a):
 if a.ndim==0:return '%.9ef'%a if a.dtype.kind=='f' else str(int(a))
 return '{'+(',\n' if a.ndim>1 else ',').join(fmt(x) for x in a)+'}'
def save(name,a):
 a=np.asarray(a)
 print('static const',('float' if a.dtype.kind=='f' else 'uint8_t'),name+''.join('[%s]'%s for s in a.shape)+'='+fmt(a)+';',file=out)
print('#define NCASE',len(rows),file=out)
for name,a in [('ab',ab),('ix',index.reshape(-1,12)),('kg',kg),('ki',ki.reshape(-1,12)),('starts',start),('seed',seeds),('init',x),('ff',ff),('opt',opt),('wt',weight),('kv',cache)]:save(name,a)
print('cases',len(rows),'ab',len(ab),'kg',len(kg),'diagonal range',weight.min(),weight.max())

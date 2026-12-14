import csv,json,numpy as np
from pathlib import Path
from collections import defaultdict
cases=list(csv.DictReader(open('cases.csv')))
ref=np.load('qp.npz')['opt'][:,:4]
masks={k:np.array([r['phase']==k for r in cases]) for k in ('entry','exit','held','free')}
masks['trans']=masks['entry']|masks['exit']
masks['all']=np.ones(len(ref),bool)
def name(c):
 if c==24:return 'Cold'
 if c>=16:return 'R31 '+name((c&3)|((c&4)<<1))
 return '+'.join(n for n,f in zip(('S','R','D','A'),(1,2,4,8)) if c&f) or 'Reuse'
def write(path,rows):
 with open(path,'w') as f:
  w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def process():
 raw=[json.loads(l) for l in Path('raw.jsonl').read_text().splitlines()]
 assert all(r['motorMax']==0 for r in raw)
 data=defaultdict(list)
 for r in raw:data[r['cfg'],r['budget']].append(r)
 bytick=[];stats=[];maxdev=0
 host=np.loadtxt('host.csv',delimiter=',').reshape(18,25,len(ref),-1)
 for (c,it),groups in sorted(data.items()):
  a=np.array([g['data'] for g in groups])
  assert np.all(a[0,:,:]==a[0,:,:]) and np.array_equal(a[:,:,2:],np.broadcast_to(a[0,:,2:],a[:,:,2:].shape))
  assert len({g['rep'] for g in groups})==len(groups)
  t=a[:,:,1]*(85/84)/1000
  u=a[0,:,2:6]
  maxdev=max(maxdev,abs(host[it-1,c,:,3:7]-u).max())
  err=np.linalg.norm(u-ref,axis=1)
  sat=np.all((u<=1e-6)==(ref<=1e-6),axis=1)&np.all((u>=1-1e-6)==(ref>=1-1e-6),axis=1)
  for p,case in enumerate(cases):
   bytick.append(dict(cfg=c,method=name(c),it=it,**case,mean_ms=t[:,p].mean(),max_ms=t[:,p].max(),error=err[p],matches=int(sat[p]),plan_error=a[0,p,6],accepts=a[0,p,0]))
  d=dict(cfg=c,method=name(c),iterations=it,reps=len(groups),mean_ms=t.mean(),p99_ms=np.quantile(t,.99,method='higher'),max_ms=t.max(),late=int((t>=10).sum()))
  for k,m in masks.items():
   d.update({k+'_mae':err[m].mean(),k+'_max':err[m].max(),k+'_pass':int((err[m]<=.001).sum()),k+'_faces':int(sat[m].sum()),k+'_peak_ms':t[:,m].max(),k+'_plan':a[0,m,6].mean()})
  stats.append(d)
 write('summary.csv',stats);write('ticks.csv',bytick)
 print('batches',len(raw),'configs',len(stats),'ticks',len(raw)*len(ref),'max |u-host|',maxdev,'minV',min(r['vmin'] for r in raw))
 return stats
def show(stats,n=10):
 print('method,it,reps,avg/peak ms,mean err (trans, entry, exit),max trans,faces,hits,overall mean')
 for d in sorted([d for d in stats if not d['late']],key=lambda x:x['trans_mae'])[:n]:
  print('%-12s %2d %d %4.2f %4.2f %.6f %.6f %.6f %.5f %2d %2d %.6f'%tuple(d[k] for k in 'method iterations reps mean_ms max_ms trans_mae entry_mae exit_mae trans_max trans_faces trans_pass all_mae'.split()))
if __name__=='__main__':show(process())

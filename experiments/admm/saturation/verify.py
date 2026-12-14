from pathlib import Path
import analyze as an
import numpy as np,json,hashlib
q=np.load('qp.npz')
raw=[json.loads(l) for l in open('raw.jsonl')]
host=np.loadtxt('host.csv',delimiter=',').reshape(18,25,len(an.ref),-1)
d=[]
for r in raw:
 c=r['cfg'];i=r['budget']
 g=np.array(r['data']);h=host[i-1,c]
 x=abs(g[:,2:6]-h[:,3:7]).max(axis=1)
 d.append((x.max(),c,i,int(x.argmax()),int((g[:,0]!=h[:,2]).sum())))
 if c==17 and i==5:print('flight',abs(g[:,2:6]-q['flight']).max())
print('largest host-vs-board discrepancy (err cfg it tick count of different Anderson acceptance counts)')
print(sorted(d,reverse=True)[:6])
print('non-AA peak',max(k[0] for k in d if k[1]<8 or k[1] in (16,17,18,19,24)))
print('retries',sum(r['retries'] for r in raw))
assert len(set(d['id'] for d in raw))==len(raw)
# The first image supported up to ten iterations, the second up to eighteen.
prefix = b''.join(Path('raw.jsonl').read_bytes().splitlines(keepends=True)[:226])
assert hashlib.sha256(prefix).hexdigest() == '1851746bc9310afb257c545e14e422e1415357616310f79260cdf1d28650517f'
assert len(raw)==510 and len(an.cases)==73
assert all(r['motorMax']==0 for r in raw)
for r in raw:
 if r['cfg']==17 and r['budget']==5:assert np.array_equal(np.array(r['data'])[:,2:6],q['flight'])
for key in ('entry','exit','free','held'):
 print(key,int(an.masks[key].sum()))
print('Onboard batches',len(raw),'solves',len(raw)*len(an.cases))

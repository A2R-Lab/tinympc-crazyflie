import json,csv,math
from pathlib import Path
names=['reuse','shift','relax','diagonal','Anderson','shift+relax','shift+relax+diagonal','all four','shift+diagonal']
budgets=['2','3','5','10','20','stop_0.1','stop_0.001']
rows={}
for line in Path('board.jsonl').read_text().splitlines():
 d=json.loads(line)
 i=d['done']-1
 assert not d['motorMax'] and all(map(math.isfinite,d.values()))
 rows[i]=dict(budget=budgets[i//9],method=names[i%9],**d)
assert set(rows) == set(range(63))
with open('results.csv','w') as f:
 writer=csv.DictWriter(f,fieldnames=rows[0])
 writer.writeheader()
 for i,d in sorted(rows.items()):
  writer.writerow(d)
  if i%9==0:print(d['budget'],'method, mean iterations, mean ms, median ms, p99 ms, mean error, p95 error, max error, passed')
  print('%21s %6.1f %7.2f %7.2f %7.2f %.3g %.3g %.3g %3d'%(d['method'],d['meanIt'],d['meanUs']/1000,d['medianUs']/1000,d['p99']/1000,d['meanErr'],d['p95'],d['maxErr'],d['passed']))

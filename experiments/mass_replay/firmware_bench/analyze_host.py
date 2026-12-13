#!/usr/bin/env python3
import csv,json,math,sys
from pathlib import Path
source=Path(sys.argv[1] if len(sys.argv)>1 else Path(__file__).with_name('host_replay_actual.csv'))
rows=list(csv.DictReader(source.open()))
indexed={(int(r['repeat']),int(r['frame']),int(r['policy'])):r for r in rows}
errors={1:[],2:[]};repeat_max=0.0
for (repeat,frame,policy),row in indexed.items():
    value=[float(row[f'u{i}']) for i in range(4)]
    baseline=[float(indexed[repeat,frame,0][f'u{i}']) for i in range(4)]
    if policy: errors[policy].append(math.dist(value,baseline))
    repeat_max=max(repeat_max,math.dist(value,[float(indexed[0,frame,policy][f'u{i}']) for i in range(4)]))
result={'records':len(rows),'records_per_policy':{str(k):sum(int(r['policy'])==k for r in rows) for k in range(3)},'max_normalized_input_l2_vs_cold':{str(k):max(v) for k,v in errors.items()},'max_repeat_difference':repeat_max}
for key,policy in [('warm',1),('cold',0)]:
    counts=[int(r['riccati_iters']) for r in rows if int(r['policy'])==policy]
    result[f'{key}_riccati_iterations_range']=[min(counts),max(counts)]
result['passed']=len(rows)==576 and len(indexed)==576 and repeat_max==0 and max(max(v) for v in errors.values())<=1e-4
print(json.dumps(result,indent=2))
sys.exit(0 if result['passed'] else 1)

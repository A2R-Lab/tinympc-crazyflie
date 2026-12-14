"""Validate reported solutions and summarize held-out results without retuning."""
import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE=Path(__file__).resolve().parent
OUT=HERE.parents[1]/'build/convergence/results'
def load(name):
    with (OUT/name).open() as f: return list(csv.DictReader(f))
selection=json.loads((OUT/'selection.json').read_text())
data=load('sweep.csv')+load('ablations.csv')+load('combinations.csv')
timings=sum([load(f'timing{i}.csv') for i in range(3)],[])
allrows=data+timings
assert len(load('sweep.csv'))==2700
assert len({r['id'] for r in data})==300
worst_gap=0;verified=0
for row in allrows:
    if row['solved']!='1': continue
    values=np.array([float(row[k]) for k in ['primal','stationarity','objective','oracle','violation']])
    assert np.isfinite(values).all(),row
    assert values[0]<=1.00001e-4 and values[1]<=1.00001e-3,row
    assert values[4]<=1.00001e-4,row
    gap=abs(values[2]-values[3])/(1+abs(values[3]));worst_gap=max(worst_gap,gap)
    assert gap<1e-3,row
    verified+=1
summary=[]
for name in dict.fromkeys(r['config'] for r in data):
    for split in ['0','1']:
        a=[r for r in data if r['config']==name and r['split']==split]
        iterations=np.array([float(r['iterations']) for r in a]);sw=np.array([float(r['sweeps']) for r in a])
        ts=[float(r['time_us']) for r in a]
        repetitions=[]
        for i in range(3):
            rr=[r for r in load(f'timing{i}.csv') if r['config']==name and r['split']==split]
            if rr: repetitions.append([float(r['time_us']) for r in rr])
        row=dict(config=name,split=int(split),count=len(a),solved=sum(r['solved']=='1' for r in a),
                 mean_iterations=float(iterations.mean()),p95_iterations=float(np.percentile(iterations,95)),
                 max_iterations=float(iterations.max()),mean_sweeps=float(sw.mean()),
                 mean_time_us=float(np.median([np.mean(t) for t in repetitions])) if repetitions else float(np.mean(ts)),
                 p95_time_us=float(np.median([np.percentile(t,95) for t in repetitions])) if repetitions else float(np.percentile(ts,95)),
                 timing_runs=len(repetitions) or 1,cache_bytes=int(a[0]['cache_bytes']),
                 mean_fallbacks=float(np.mean([float(r['fallbacks']) for r in a])))
        summary.append(row)
with (OUT/'summary.csv').open('w') as f:
    writer=csv.DictWriter(f,fieldnames=summary[0].keys());writer.writeheader();writer.writerows(summary)
(OUT/'validation.json').write_text(json.dumps(dict(verified_solve_rows=verified,max_relative_objective_gap=worst_gap,
            relative_gap_definition='abs(objective-reference)/(1+abs(reference))',
            primal_limit=1e-4,stationarity_limit=1e-3,objective_gap_limit=1e-3),indent=2)+'\n')
test={r['config']:r for r in summary if r['split']==1}
train={r['config']:r for r in summary if r['split']==0}
names=['baseline','shift',f"relax_{selection['alpha']}",f"metric_rho{selection['metric_rho']:g}",
       f"anderson{selection['anderson_memory']}",selection['best_combination_or_ablation'],'adaptive_exact','relax_anchors_safe']
labels=['Fixed penalty baseline','Shifted warm start',f"Over-relaxation ({selection['alpha']})",'Diagonal penalty',
        f"Anderson (history {selection['anderson_memory']})",'Combined + shifted warm start','Adaptive exact cache','Relaxation + safeguarded anchors']
fig,axes=plt.subplots(1,2,figsize=(12,5.4),layout='constrained')
colors=['#8a949e']+['#3676a8']*4+['#20856c','#b07c42','#b07c42']
for ax,key,title in zip(axes,['mean_iterations','mean_time_us'],['Mean ADMM outer iterations','Mean solve time on this host (microseconds)']):
    vals=[test[n][key] for n in names]
    ax.barh(np.arange(len(names)),vals,color=colors)
    ax.set_yticks(np.arange(len(names)),labels if ax==axes[0] else ['']*len(names));ax.invert_yaxis()
    ax.set_title(title,fontsize=11,pad=12);ax.set_xlim(0,max(vals)*1.2)
    ax.spines[['top','right']].set_visible(False)
    for j,(n,v) in enumerate(zip(names,vals)):
        failures=150-test[n]['solved'];suffix=f' ({failures} failed)' if failures else ''
        ax.text(v+max(vals)*.015,j,f'{v:.1f}'+suffix,va='center',fontsize=8)
fig.suptitle('TinyMPC convergence experiments: 150 held-out QPs\nMean values include capped solves',fontsize=13)
fig.savefig(OUT/'comparison.png',dpi=180);fig.savefig(OUT/'comparison.svg');plt.close(fig)
print(f"Validated {verified} converged solves. Largest relative objective gap {worst_gap:.3g}. Results in {OUT}")

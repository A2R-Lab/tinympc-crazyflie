"""Reproduce tuning, ablations, held-out evaluation, and timing repetitions."""
import argparse
import csv
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
BUILD=ROOT/'build/convergence'
OUT=BUILD/'results'
BIN=BUILD/'benchmark'

def rows(path):
    with open(path) as f: return list(csv.DictReader(f))

def score(data):
    # Rank by failures, then capped mean iteration count on training data only.
    return (sum(r['solved']!='1' for r in data),np.mean([float(r['iterations']) for r in data]))

def choose(data,names):
    return min(names,key=lambda n:score([r for r in data if r['config']==n and r['split']=='0']))

def execute(configs,output):
    with output.open('w') as f:
        subprocess.run([str(BIN),str(OUT/'model.txt'),str(OUT/'problems.txt'),str(configs)],stdout=f,check=True)

def ablations():
    sweep=rows(OUT/'sweep.csv')
    best=choose(sweep,list(dict.fromkeys(r['config'] for r in sweep)))
    rho=float(best.removeprefix('fixed_rho'))
    configs=[]
    def add(name,mode='fixed',warm='reuse',alpha=1,anchors=1,order=1,memory=0,metric=0,safe=0,r=None):
        configs.append(f'{name} {mode} {warm} {rho if r is None else r} {alpha} {anchors} {order} {memory} {metric} {safe}')
    add('baseline')
    add('cold',warm='cold')
    add('shift',warm='shift')
    for a in [1.2,1.4,1.6,1.8]: add(f'relax_{a}',alpha=a)
    add('adaptive_exact',mode='exact')
    add('taylor_single',mode='taylor')
    add('taylor_single_order2',mode='taylor',order=2)
    for anchors in [5,17]:
        add(f'anchors{anchors}',mode='taylor',anchors=anchors)
        add(f'anchors{anchors}_order2',mode='taylor',anchors=anchors,order=2)
    add('anchors5_safe',mode='taylor',anchors=5,safe=1)
    for r in [.1,1,5,10,20,40,60,85,300]: add(f'metric_rho{r:g}',metric=1,r=r)
    add('metric_adaptive',mode='exact',metric=1)
    for memory in [3,5]: add(f'anderson{memory}',memory=memory)
    (OUT/'ablations.txt').write_text('\n'.join(configs)+'\n')
    (OUT/'selection.json').write_text(json.dumps({'fixed_baseline':best,'rho':rho,'selection_rule':'training failures first, then mean iterations'},indent=2)+'\n')

def combinations():
    data=rows(OUT/'ablations.csv')
    best_relax=choose(data,['baseline']+[f'relax_{a}' for a in [1.2,1.4,1.6,1.8]])
    alpha=1 if best_relax=='baseline' else float(best_relax.split('_')[1])
    best_metric=choose(data,[f'metric_rho{r:g}' for r in [.1,1,5,10,20,40,60,85,300]])
    metric_rho=float(best_metric.removeprefix('metric_rho'))
    selection=json.loads((OUT/'selection.json').read_text());rho=selection['rho']
    best_aa=choose(data,['anderson3','anderson5']);memory=int(best_aa[-1])
    configs=[f'relax_shift fixed shift {rho} {alpha} 1 1 0 0 0',
             f'relax_anderson fixed reuse {rho} {alpha} 1 1 {memory} 0 0',
             f'relax_metric fixed reuse {metric_rho} {alpha} 1 1 0 1 0',
             f'relax_adaptive exact reuse {rho} {alpha} 1 1 0 0 0',
             f'relax_metric_anderson fixed reuse {metric_rho} {alpha} 1 1 {memory} 1 0',
             f'relax_anchors_safe taylor reuse {rho} {alpha} 5 1 0 0 1',
             f'relax_metric_anderson_shift fixed shift {metric_rho} {alpha} 1 1 {memory} 1 0',
             f'relax_adaptive_shift exact shift {rho} {alpha} 1 1 0 0 0']
    (OUT/'combinations.txt').write_text('\n'.join(configs)+'\n')
    selection.update(alpha=alpha,metric_rho=metric_rho,anderson_memory=memory)
    (OUT/'selection.json').write_text(json.dumps(selection,indent=2)+'\n')

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--stage',choices=['all','ablations','combinations','repeat'],default='all');args=parser.parse_args()
    if args.stage=='all':
        BUILD.mkdir(parents=True, exist_ok=True)
        command=[os.environ.get('CXX','clang++'),'-O3','-DNDEBUG','-std=c++17','-Wno-unnamed-type-template-args','-I'+str(ROOT/'TinyMPC/include/Eigen'),str(HERE/'benchmark.cpp'),'-o',str(BIN)]
        if platform.system()=='Darwin':
            sdk=Path('/Library/Developer/CommandLineTools/SDKs/MacOSX26.5.sdk')
            if sdk.exists(): command+=['-isysroot',str(sdk)]
        subprocess.run(command,check=True)
        subprocess.run([sys.executable,str(HERE/'prepare.py')],check=True)
        execute(OUT/'sweep.txt',OUT/'sweep.csv')
    if args.stage in ['all','ablations']:
        ablations();execute(OUT/'ablations.txt',OUT/'ablations.csv')
    if args.stage in ['all','combinations']:
        combinations();execute(OUT/'combinations.txt',OUT/'combinations.csv')
    if args.stage in ['all','repeat']:
        data=rows(OUT/'ablations.csv')+rows(OUT/'combinations.csv')
        names=list(dict.fromkeys(r['config'] for r in data))
        best=choose(data,names)
        selection=json.loads((OUT/'selection.json').read_text());selection['best_combination_or_ablation']=best
        (OUT/'selection.json').write_text(json.dumps(selection,indent=2)+'\n')
        candidates=['baseline',best,'adaptive_exact','relax_'+str(selection['alpha']),'shift','anderson'+str(selection['anderson_memory']),'metric_rho'+f"{selection['metric_rho']:g}"]
        lines=(OUT/'ablations.txt').read_text().splitlines()+(OUT/'combinations.txt').read_text().splitlines()
        selected=[line for line in lines if line.split()[0] in candidates]
        for rep in range(3):
            ordered=selected[rep:]+selected[:rep]
            (OUT/f'timing{rep}.txt').write_text('\n'.join(ordered)+'\n')
            execute(OUT/f'timing{rep}.txt',OUT/f'timing{rep}.csv')
        environment={'platform':platform.platform(),'python':sys.version,'compiler':subprocess.check_output([os.environ.get('CXX','clang++'),'--version'],text=True),'git_commit':subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD'],text=True).strip()}
        (OUT/'environment.json').write_text(json.dumps(environment,indent=2)+'\n')
        subprocess.run([sys.executable,str(HERE/'analyze.py')],check=True)
if __name__=='__main__': main()

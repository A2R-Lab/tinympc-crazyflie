#!/usr/bin/env python3
"""Summarize native closed-loop simulation and identical-input desktop replay."""
import csv,json,math,statistics,pathlib,collections
ROOT=pathlib.Path(__file__).resolve().parent
def rows(name):
    out=[]
    for raw in csv.DictReader(open(ROOT/name)):
        out.append({k:(v if k in ('scenario','policy') else float(v)) for k,v in raw.items()})
    return out
def pct(a,p):
    a=sorted(a);z=(len(a)-1)*p;i=int(z)
    return a[i]+(a[min(i+1,len(a)-1)]-a[i])*(z-i)
def stats(a):
    return dict(mean=statistics.fmean(a),median=statistics.median(a),p99=pct(a,.99),maximum=max(a))
def rms(a):return math.sqrt(statistics.fmean(x*x for x in a))
closed=rows('closed_loop.csv');replay=rows('desktop_replay.csv')
groups=collections.defaultdict(list)
for r in closed:groups[r['scenario'],r['policy']].append(r)
summary={'scope':'Ideal nonlinear 12-state rigid-body simulation with centered known mass; fixed inertia, no motor lag, sensor noise, aerodynamic drag, or mass-transfer impulse. Native float TinyMPC; normalized input increments around known mass-specific hover trim. Model/feedforward mass is supplied exactly to every policy.','settings':{'dt_s':.02,'horizon_states':21,'ADMM_iterations':10,'rho':.5,'mass0_kg':.032,'grid_spacing_mass_ratio':.02,'seeds':5,'duration_s':12,'exact_refresh':'native cold Riccati refresh only on changed mass; reuse otherwise','plant':'RK4, five substeps per control tick','warm_replay_gain_tolerance':1e-6,'replay_initialization':'Actual prepared ADMM snapshot and prior P/K/V from the full 600-tick exact trajectory; independent identical snapshot per policy; selected jump frames include 3.38/3.40/3.42 s','timing':'desktop wall time; excludes reference generation, plant, diagnostics, logging, offline bank generation and one-time setup'},'validation':json.load(open(ROOT/'validation.json')),'closed_loop':[],'desktop_replay':[]}
for (scenario,policy),a in sorted(groups.items()):
    exact={(r['seed'],r['t']):r for r in groups[scenario,'exact']}
    distances=[math.sqrt(sum((r[k]-exact[r['seed'],r['t']][k])**2 for k in ('px','py','pz'))) for r in a]
    entry=dict(scenario=scenario,policy=policy,ticks=len(a),position_rmse_m=rms([r['position_error'] for r in a]),max_position_error_m=max(r['position_error'] for r in a),altitude_rmse_m=rms([r['pz']-r['rz'] for r in a]),stage_cost_integral_mean=.02*sum(r['stage_cost'] for r in a)/5,max_state_violation=max(r['state_violation'] for r in a),max_input_violation=max(r['input_violation'] for r in a),max_roll_pitch_deg=180/math.pi*max(max(abs(r['roll']),abs(r['pitch'])) for r in a),max_state_primal_residual=max(r['primal_state'] for r in a),max_input_primal_residual=max(r['primal_input'] for r in a),refreshes=int(sum(r['refreshed'] for r in a)),position_difference_from_exact_max_m=max(distances),position_difference_from_exact_rms_m=rms(distances),seed_position_rmse_m=[rms([r['position_error'] for r in a if int(r['seed'])==s]) for s in range(5)])
    for key in ('prepare_us','refresh_us','solve_us','total_us'):entry[key]=stats([r[key] for r in a])
    active=[r['refresh_us'] for r in a if r['refreshed']]
    if active:entry['active_refresh_us']=stats(active)
    summary['closed_loop'].append(entry)
for policy in ('cold','warm','grid'):
    a=[r for r in replay if r['policy']==policy]
    e=dict(policy=policy,samples=len(a),first_input_l2=stats([r['first_input_l2'] for r in a]),force_error_mN=stats([1000*r['force_error_N'] for r in a]),angular_accel_error_rad_s2=stats([r['angular_accel_error'] for r in a]),max_relative_DARE_residual=max(r['dare_relative'] for r in a),max_spectral_radius=max(r['spectral_radius'] for r in a),min_P_eigenvalue=min(r['min_P'] for r in a),min_V_eigenvalue=min(r['min_V'] for r in a))
    for key in ('refresh_us','solve_us','total_us'):e[key]=stats([r[key] for r in a])
    summary['desktop_replay'].append(e)
sweep=rows('warm_accuracy_sweep.csv');sg=collections.defaultdict(list)
for z in sweep:sg[z['policy'],z['tolerance']].append(z)
summary['warm_accuracy_sweep']={'selection_rule':'Loosest tested warm gain tolerance with maximum first-input normalized L2 error <=1e-4 against native cold and zero capped iterations','selected_tolerance':1e-6,'cases':[]}
for (policy,tol),a in sg.items():
    summary['warm_accuracy_sweep']['cases'].append(dict(policy=policy,tolerance=tol,frames=len(a),max_input_l2_vs_cold=max(z['input_l2_vs_cold'] for z in a),max_input_l2_vs_tight_oracle=max(z['input_l2_vs_tight_oracle'] for z in a),capped_frames=int(sum(z['capped'] for z in a)),iterations=stats([z['iterations'] for z in a]),refresh_us=stats([z['refresh_us'] for z in a])))
(ROOT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
for r in summary['closed_loop']:print(r['scenario'],r['policy'],'RMSE(cm)',100*r['position_rmse_m'],'mean(us)',r['total_us']['mean'],'maxDeltaExact(mm)',1000*r['position_difference_from_exact_max_m'])
for r in summary['desktop_replay']:print('REPLAY',r['policy'],'refresh(us)',r['refresh_us']['mean'],'total(us)',r['total_us']['mean'],'maxForceError(mN)',r['force_error_mN']['maximum'])
try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
except ImportError:
    print('matplotlib unavailable; summary written, plot skipped')
else:
    colors={'fixed':'#777777','exact':'#2267ad','grid':'#cc4422'}
    fig,ax=plt.subplots(4,2,figsize=(11,9),sharex='col',constrained_layout=True)
    for col,scenario in enumerate(('drift','jump')):
        ex=[r for r in groups[scenario,'exact'] if r['seed']==0]
        ax[0,col].plot([r['t'] for r in ex],[r['mass'] for r in ex],color='black');ax[0,col].set_title('Gradual 30% mass increase' if scenario=='drift' else '25% mass jump at 3.4 s');ax[0,col].set_ylabel('Mass / nominal mass')
        ax[1,col].plot([r['t'] for r in ex],[r['rz'] for r in ex],color='black',ls='--',lw=1,label='Reference')
        for policy in ('fixed','exact','grid'):
            z=[r for r in groups[scenario,policy] if r['seed']==0]
            ax[1,col].plot([r['t'] for r in z],[r['pz'] for r in z],label=policy,color=colors[policy],lw=1.5,ls=':' if policy=='grid' else '-')
            ax[2,col].plot([r['t'] for r in z],[1000*r['position_error'] for r in z],label=policy,color=colors[policy],lw=1.4,ls=':' if policy=='grid' else '-')
        ax[1,col].set_ylabel('Altitude (m)');ax[2,col].set_ylabel('Position error (mm)');ax[3,col].set_xlabel('Time (s)')
        gg=[r for r in groups[scenario,'grid'] if r['seed']==0]
        distances=[1e6*math.sqrt(sum((a[k]-b[k])**2 for k in ('px','py','pz'))) for a,b in zip(gg,ex)]
        ax[3,col].plot([r['t'] for r in ex],distances,color=colors['grid'],lw=1.4)
        ax[3,col].set_ylabel('Grid − exact\nposition distance (µm)')
        for row in range(4):ax[row,col].grid(alpha=.2)
    ax[1,0].legend(ncol=4,fontsize=8);fig.suptitle('Known mass feedforward for all controllers; native TinyMPC, 10 ADMM iterations\nNonlinear desktop simulation, representative unperturbed run')
    fig.savefig(ROOT/'mass_closed_loop.png',dpi=180);fig.savefig(ROOT/'mass_closed_loop.pdf')

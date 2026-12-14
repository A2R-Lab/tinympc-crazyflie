"""Rebuild the paper figures locally from the included measurements."""
from pathlib import Path
import csv, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

root=Path(__file__).resolve().parent
data=root/"data"
out=root.parents[2]/"build/admm/figures"
out.mkdir(parents=True, exist_ok=True)
def load(name):
    return np.loadtxt(data/name,delimiter=",",skiprows=1).T
navy,slate,green,orange,blue="#172e47","#455668","#007662","#BB4B20","#356AA2"
plt.rcParams.update({"font.size":8.3,"axes.labelsize":8.5,"axes.titlesize":9.5,"axes.titleweight":"bold",
    "axes.titlelocation":"left","text.color":navy,"axes.labelcolor":navy,"axes.titlecolor":navy,
    "axes.spines.top":False,"axes.spines.right":False,"axes.spines.left":False,
    "axes.spines.bottom":False,"xtick.major.size":0,"ytick.major.size":0,
    "xtick.color":slate,"ytick.color":slate,"legend.frameon":False,"lines.linewidth":1.45,
    "pdf.fonttype":42, "grid.color":"#dce4e8","grid.linewidth":.55,"axes.axisbelow":True})
def save(fig,name):
    fig.savefig(out/(name+".pdf"),bbox_inches="tight",pad_inches=.025)
    plt.close(fig)
ref=load("30-reference.csv")
traces={k:load("30-"+k+".csv") for k in ("fixed","adaptive")}
meta=json.loads((data/"31-flight-summary.json").read_text())
colors={"fixed":orange,"adaptive":green}
fig,(a,b)=plt.subplots(1,2,figsize=(7.0,2.06),layout="constrained")
with (data/"29-mass-replay.csv").open() as fp:
    rows=list(csv.DictReader(fp))
for i,lab,col in [(2,"Grid",green),(1,"Warm",blue),(0,"Cold",orange)]:
    x=np.sort([float(r["total_calibrated_us"])/1000 for r in rows if int(r["policy"])==i])
    assert len(x)==192
    a.step(x,100*np.arange(1,len(x)+1)/len(x),color=col,where='post',lw=1.55)
    a.text(np.median(x)+7,47,lab,color=col,fontsize=8,weight="bold")
    print(lab, np.percentile(x,[50,99]))
a.set(xlabel="Update and solve time (ms)",ylabel="Cumulative share (%)", xlim=(0,380),ylim=(0,104),yticks=[0,25,50,75,100],xticks=[0,80,160,240,320])
a.set_title("A   STM32 replay")
t,drift,jump=load("32-separation.csv")
b.plot(t,drift,c=blue,label="Gradual increase",lw=1.1)
b.plot(t,jump,c=orange,label="Mass jump",ls=(0,(3,1.5)),lw=1.3)
b.set(xlabel="Time (s)",ylabel="Position difference (µm)",ylim=(-.12,4.75),xlim=(0,12),xticks=[0,3,6,9,12])
b.set_title("B   Simulated grid vs. recomputation")
b.legend(loc="upper right",fontsize=7.7,ncol=2,columnspacing=1.1,handlelength=1.6,borderpad=0.05)
for ax in (a,b):ax.grid(True)
save(fig,"mass_results")

fig,(a,b)=plt.subplots(2,1,sharex=True,figsize=(7.05,3.42),gridspec_kw={"height_ratios":[1.7,1]})
fig.subplots_adjust(left=.083,right=.987,top=.82,bottom=.119,hspace=.23)
time=ref[0]
mask=np.abs(ref[4])>=20
edges=np.flatnonzero(np.diff(np.r_[0,mask.astype(int),0]))
for ax in [a,b]:
    ax.grid(True,axis='y')
    ax.set_xlim(0,8)
    for i,j in edges.reshape(-1,2):
        ax.axvspan(time[i]-.005,time[j]-.005,color="#e0eaf2",lw=0,zorder=-5)
    ax.axvline(4,color=slate,ls=":",lw=1.0)
a.plot(time,ref[4],c=navy,ls=(0,(3,2)),lw=1.08,zorder=4)
for lab,tab in traces.items():
    t=tab[0]
    a.plot(t,tab[4],color=colors[lab],lw=1.35)
    xy=100*np.hypot(tab[1]-np.interp(t,time,ref[1]),tab[2]-np.interp(t,time,ref[2]))
    b.plot(t,xy,color=colors[lab],lw=1.28)
    m=meta['Fixed R32' if lab=='fixed' else 'Adaptive R31.2']
    assert np.isclose(np.sqrt(np.mean(xy**2)),m["total"]["xy_cm"])
    assert np.isclose(np.sqrt(np.mean((tab[4]-np.interp(t,time,ref[4]))**2)),m["total"]["roll_deg"])
a.set(ylabel="Roll (degrees)",ylim=(-39,32),yticks=[-30,-15,0,15,30])
a.text(.01,1.045,"Pass 1    Learning enabled on adaptive flight",fontsize=8.4,weight='bold',transform=a.transAxes)
a.text(.52,1.045,"Pass 2    Estimates held fixed",fontsize=8.4,weight='bold',transform=a.transAxes)
b.set(ylim=(-.05,5.65),yticks=[0,2,4],ylabel="Horizontal\nerror (cm)",xlabel="Time in maneuver (s)",xticks=range(9))
fig.legend(handles=[Line2D([],[],c=navy,ls="--",label="Reference"),Line2D([],[],c=orange,label="TV-MPC"),
                    Line2D([],[],c=green,label="Adaptive TV-MPC"),Patch(facecolor="#e0eaf2",label="Commanded roll magnitude ≥ 20°")],
           loc="upper center",bbox_to_anchor=(.53,1.015),ncol=4,columnspacing=1.25,fontsize=8.2)
save(fig,"flight_results")

# Score common times using identical command windows for both flights.
common=(time>=max(t[0,0] for t in traces.values())+.01)&(time<=min(t[0,-1] for t in traces.values())-.01)
u=time[common]
desired=ref[4,common]
assert len(u)==796
large=np.abs(desired)>=20
masks={"Below 20°":~large,"At least 20°":large,"At least 25°":np.abs(desired)>=25,
       "At least 20° on pass 1":large&(u<4),"At least 20° on pass 2":large&(u>=4)}
for lab,tab in traces.items():
    m=meta["Fixed R32" if lab=="fixed" else "Adaptive R31.2"]
    assert np.isclose(m["raw_timer_counts"]*85/84000,m["calibrated_ms"])
    for name,mask in masks.items():
        s=m["matched_roll"][name]
        assert s["ticks"]==int(mask.sum())
        for delay in (-10,0,10):
            roll=np.interp(u[mask]+delay*.001,tab[0],tab[4])
            score=np.sqrt(np.mean((roll-desired[mask])**2))
            assert np.isclose(score,s[f"rmse_{delay}_ms"])
            if delay==0:
                print(lab,name,int(mask.sum()),round(score,3))

# First roll only. Restrict all three traces to the common full-control window.
first = json.loads((data/"33-first-roll.json").read_text())
methods = [
    ("Original TinyMPC", load("33-original.csv"), blue, "-"),
    ("Fixed TV-MPC", traces["fixed"], orange, "-"),
    ("Adaptive TV-MPC", traces["adaptive"], green, (0, (3, 1.5))),
]
window = (time >= first["start"]) & (time <= first["stop"])
t = time[window]
peak = np.flatnonzero(t == 1.30).item()
assert len(t) == 137 and np.isclose(ref[4,window][peak], -30)
fig, (a, b) = plt.subplots(1, 2, figsize=(7.08, 2.36))
fig.subplots_adjust(left=.084, right=.987, bottom=.19, top=.78, wspace=.30)
for ax in (a, b):
    ax.set(xlim=(t[0], t[-1]), xticks=[.2, .5, .8, 1.1, 1.3], xlabel="Time from first solve (s)")
    ax.grid(True, axis="y")
    ax.axvline(1.30, color=slate, ls=":", lw=1)
a.set_title("A   Roll angle")
b.set_title("B   Horizontal tracking error")
a.set(ylabel="Roll (degrees)", ylim=(-34, 24), yticks=[-30,-15,0,15])
b.set(ylabel="Error (cm)", ylim=(-1.2, 31), yticks=[0,10,20,30])
a.plot(t, ref[4,window], color=navy, lw=1.2, ls=(0,(3,2)), label="Reference", zorder=4)
for name, tab, color, style in methods:
    info = first["runs"][name]
    assert tab[0,0] <= t[0] and t[-1] <= tab[0,-1]
    x, y, roll = (np.interp(t, tab[0], tab[k]) for k in (1, 2, 4))
    err = 100*np.hypot(x-ref[1,window], y-ref[2,window])
    re = np.sqrt(np.mean((roll-ref[4,window])**2))
    he = np.sqrt(np.mean(err**2))
    assert np.isclose(re, info["matched_roll_rmse_deg"], atol=2e-6)
    assert np.isclose(he, info["matched_xy_rmse_cm"])
    assert np.isclose(roll[peak], info["interpolated_roll_deg"])
    assert np.isclose(err[peak], info["interpolated_err_cm"])
    # R33.2 also recorded the exact peak-command sample in firmware.
    rp = info.get("roll_deg", roll[peak])
    ep = info.get("xy_cm", err[peak])
    a.plot(t, roll, color=color, ls=style, label="TV-MPC" if name=="Fixed TV-MPC" else name)
    b.plot(t, err, color=color, ls=style)
    for ax, val in ((a, rp), (b, ep)):
        ax.plot(1.30, val, "o", ms=4.2, mec="white", mew=.5, color=color, zorder=5)
    print(f"{name}: roll {rp:+.2f} deg, xy {ep:.2f} cm, RMSE {re:.2f} deg, {he:.2f} cm")
fig.legend(*a.get_legend_handles_labels(), loc="upper center", bbox_to_anchor=(.51,1.025),
           ncol=4, fontsize=8.2, columnspacing=1.65, handlelength=2.25, handletextpad=.46)
save(fig, "first_roll")

# Check the filmed repeat, with the same sampling window as Table 4.
film = json.loads((data/"34-video.json").read_text())
tab = load("34-adaptive-repeat.csv")
ts = ref[0,window]
assert len(ts)==137 and np.isclose(ts[peak],1.30) and len(tab[0])==400
xx,yy,rr = [np.interp(ts,tab[0],tab[k]) for k in (1,2,4)]
xy = 100*np.hypot(xx-ref[1,window],yy-ref[2,window])
rmse_roll = np.mean((rr-ref[4,window])**2)**0.5
rmse_xy = np.mean(xy**2)**0.5
scores = [rr[peak], xy[peak], rmse_roll, rmse_xy]
info = film["filmed_adaptive"]["window"]
assert np.allclose(scores,[info[k] for k in ("roll_deg","xy_cm","roll_rmse_deg","xy_rmse_cm")])
assert np.allclose(np.round(scores,2),[-25.12,3.90,2.88,2.16])
print("Filmed adaptive flight",np.round(scores,2))
# The original firmware sampled the exact command peak separately from the 50 Hz pose log.
tab=load("35-original-repeat.csv")
assert tab[0,0]<=ts[0] and tab[0,-1]>=ts[-1]
xx,yy,rr=[np.interp(ts,tab[0],tab[k]) for k in (1,2,4)]
xy=100*np.hypot(xx-ref[1,window],yy-ref[2,window])
meas=film["filmed_original"]["window"]
scores=[meas["roll_deg"],meas["xy_cm"],np.mean((rr-ref[4,window])**2)**.5,np.mean(xy**2)**.5]
assert np.allclose(np.round(scores,2),[2.89,32.03,15.39,21.36])
assert np.allclose(scores[2:],[meas["roll_rmse_deg"],meas["xy_rmse_cm"]])
assert film["filmed_original"]["used_in_first_roll_table"]
assert not film["excluded_low_voltage"]["used_in_first_roll_table"]
print("Filmed original flight",np.round(scores,2))

# Figure 1. Upper-limit release in a 50-degree bowl with reduced motor gain.
folder=root.parent/"policy"
points=list(csv.DictReader(open(folder/"reference.csv")))
policies=np.loadtxt(folder/"policy.csv",delimiter=",",skiprows=1).reshape(4,73,-1)
ref=np.array([[float(row[f"u{i}"]) for i in range(1,5)] for row in points])
events=np.array([row["phase"] in ("entry","exit") for row in points])
detected=policies[3,:,2]!=policies[3,:,3]
assert events.sum()==20 and (detected & events).sum()==18
assert (detected & ~events).sum()==1
assert np.array_equal(policies[:,:,4].sum(axis=1),[0,0,40,9])
errors=np.linalg.norm(policies[:,:,6:]-ref,axis=2)
assert np.allclose(errors[:,events].mean(axis=1),[.008122,.008961,.006936,.007389],atol=6e-7)
for mode,err in enumerate(errors):
    print("Desktop policy",mode,"transition mean",err[events].mean(),"sweeps",365+int(policies[mode,:,4].sum()))
view=np.array([row["window"]=="4" for row in points])
t=np.array([int(row["tick"]) for row in points])[view]*10
t=t-t[0]
fig,a=plt.subplots(figsize=(3.35,1.60))
a.grid(axis="y")
a.axvspan(40,50,color="#f7e4d8",zorder=-1)
a.plot(t,ref[view,1],color=navy,marker="o",ms=3.9,lw=1.3,label="QP optimum")
a.plot(t,policies[3,view,7],color=orange,ls=(0,(3,1.5)),marker="s",ms=3.7,
       mfc="white",mew=1.0,lw=1.35,label="Active-set policy")
a.set(xticks=t,yticks=[.92,.94,.96,.98,1],ylim=(.91,1.006),xlim=(-1,61),
      xlabel="Time in clip (ms)",ylabel="Motor 2 command")
a.annotate("10 ms",xy=(45,.947),xytext=(45,.934),ha="center",va="center",
           fontsize=8,color=orange,weight="bold")
a.annotate("",xy=(51,.946),xytext=(39,.946),
           arrowprops=dict(arrowstyle="<->",color=orange,shrinkA=0,shrinkB=0,lw=1))
a.legend(loc="lower left",bbox_to_anchor=(-.02,1),ncol=2,borderaxespad=0,
         handlelength=1.7,handletextpad=.45,columnspacing=1.1,fontsize=8)
save(fig,"saturation")

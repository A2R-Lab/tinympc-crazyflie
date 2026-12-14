# ADMM acceleration on the Crazyflie

These experiments evaluate shifting the warm start, over-relaxation, diagonal penalties and Anderson acceleration. All commands below run offline from the repository root. They use a C11 compiler, Python 3.11+ and the included snapshots.

    python3 -m venv build/venv
    source build/venv/bin/activate
    python3 -m pip install -r experiments/admm/requirements.txt
    bash experiments/admm/check.sh

The script generates headers, executables, reference solutions, score tables and plots under `build/admm/`. It reads archived measurements for hardware timing. The host timing of the replay itself has no role in those scores.

## What the report measures

| Question | Source and data |
| --- | --- |
| How fast does ADMM converge on the desktop? | [C++ convergence study](../convergence/) and its archived 150-problem test split (Table I) |
| How do the methods behave with both state and input constraints? | [State-constrained C replay](state_bounds/apps/flip_mpc/src/bench.c) and [STM32 aggregates](state_bounds/board.jsonl) for 9 methods and 7 stopping rules or budgets |
| Which combinations handle saturation within 10 ms? | [12-step solver](saturation/apps/flip_mpc/src/bench.c), [QP generator](saturation/qp.py), [scoring](saturation/analyze.py) and [recorded results](policy/stm32.csv) (Table II) |
| Can we use Anderson selectively? | [Desktop policy](policy/policy.c), [reference commands](policy/reference.csv) and [replay checks](policy/verify.py) (Figure 1) |
| How do the controllers track the bowl? | [Plotting and score checks](figures/make_figures.py) for the mass experiment and measured flights (Figures 2–4). The [controller](../adaptive_dynamics/) uses a shifted warm start and five iterations. |

The [saturation study](saturation/) draws 73 simulated decisions from 11 clips with one noise seed. Each method keeps its own iterate history inside a clip. The embedded replay measured 510 batches of 73 solves over 340 settings. Only the 52 settings with at least three complete passes and every solve below 10 ms enter the final ranking. This budget covers the solve. A complete flight tick also needs sensing, planning and cache preparation.

The input traces contain simulated states, commands, costs, dynamics and factors. The compressed measurement file stores the original batches. Each per-step record contains the accepted Anderson count, timer counts, four normalized commands and plan error. The first 226 batches used a ten-iteration cap. The second image raised that cap to eighteen. Each timer count represents 85/84 microseconds. The app sources reproduce the replay profile using the [platform patch](../../apps/flip_mpc/flight-platform.patch) for Bitcraze firmware commit `96a2bb02a4a95ed4476c99cd6193768eb9e7295a`. The two replay apps are independent builds and both inhibit motor output.

## Selective acceleration

The desktop policy compares the bound and side of each projected first command after one sweep with the final command on the preceding tick. When that set changes, it enables a guarded Anderson trial. At five outer iterations, the recorded replay used 374 sweeps with this policy and 405 with Anderson always enabled. Mean transition error increased from 0.00694 to 0.00739. These are sweep counts. Onboard timing of the selective policy remains open.

Run `python3 experiments/admm/policy/verify.py` to check the saved 340 configurations, the nine rows of Table II and the four desktop policies. The full script also compiles and scores a fresh policy replay. Floating-point contraction and the compiler can affect the fitted Anderson weights.

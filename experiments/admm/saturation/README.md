# ADMM at physical motor limits on the Crazyflie STM32F405

The board replayed identical optimization problems with motor output inhibited. The state estimates, plans and adaptive A/B corrections come from nonlinear simulations of the R31.2 controller with sensor noise, motor lag and a one-tick command delay. Only the solve and its clock measurements run live on the board. The results measure local decision accuracy. A different controller flying continuously would visit different states.

## Problem selection

The 73 problems span eleven short clips. Columns src and tick in cases.csv identify the trace and the time of command application in 10 ms units. The solve begins one tick earlier. The table gives roll targets, not measured angles. Braking starts at 2 m/s.

| src | Maneuver | Mass ratio | Motor gain ratio |
|---|---|---:|---:|
| 0 | 30° bowl | 1 | 1 |
| 1 | 45° bowl | 1 | 1 |
| 2 | 45° bowl | 1.15 | 0.90 |
| 3 | 50° bowl | 1 | 1 |
| 4 | 50° bowl | 1 | 0.90 |
| 5 | 50° bowl | 1.15 | 0.90 |
| 6 | Brake in 400 ms | 1 | 1 |
| 7 | Brake in 375 ms | 1 | 1 |

The 55° reference and shorter stops failed in the trajectory planner. They cannot supply complete sequences through saturation. The earlier sensor logs informed the plant calibration. Aggressive simulated responses remain extrapolations. Clip selection targets saturation events, so the sample frequency of saturation has no interpretation as flight prevalence.

## Scoring

Each QP has 12 steps, 16 states and 4 normalized commands bounded by [0,1]. The R31 matrices come from bank29.costs((50,150,12)). Q has diagonal (400,400,600,2,2,3,6,6,24,0.1,0.1,0.15,1,1,1,1). R = 150 I. The augmented input weight at scalar rho = 2 is 152 I. The terminal weight for solve k is the nominal flight schedule's P[k+13], common across all variants. The dynamics are the same learned A/B arrays used in that simulated solve. OSQP solves the condensed box QP in double precision, with absolute and relative tolerances of 1e-10 and a projected optimality cross-check. Only motor bounds enter the QP.

The first command of OSQP determines each motor's active side (within 1e-6). Entry means any motor newly reached a bound. Exit means any motor left a bound, including when another motor remains saturated. Each tick is counted once. The 20 transitions include 11 entries and 9 exits. Held means the same nonempty active set persisted. Free means no active first-command bound at either tick. Later predicted commands may still saturate. Each clip starts free.

We rank by mean first-command L2 error across the 20 transitions. The 0.001 hit count and exact active-side matches are secondary metrics. The count of hits measures one command. A feasible projected command or matching active set does not certify convergence of the entire QP. All times are milliseconds. The maximum cutoff is strictly below 10 ms across all 73 cases and all observed repeats. Repeats test timing variability and count the same numerical problems only once. These are observed peaks, with no WCET guarantee.

## Methods and cache

- Reuse carries command copies and scaled duals unshifted. S shifts both one tick and appends a clipped feedforward command with zero dual. Cold resets them on every solve. Each clip starts from a common saved R31 prior iterate. Each method then carries its own iterates within that clip.
- R uses over-relaxation 1.8. D uses inverse square roots of the diagonal of the condensed inverse Hessian normalized to mean 2, the same metric construction as the earlier motor-only benchmark. Observed diagonal range 1.963 to 2.109. Scaled duals are transformed when weights change. A uses Anderson depth three, considers an extra sweep every third iteration, rejects coefficient norms of 20 or higher and requires a 10% residual norm reduction. Two iterations cannot activate A.
- Config IDs 0–15 are the four-bit factorial S=1, R=2, D=4, A=8. These use matched, exactly refreshed finite-horizon Riccati factors precomputed offline for each metric. Configs 16–23 use the actual R31 Taylor factors and options S=1, R=2, A=4 added to 16. The deployed numerical baseline is 17 at 5 iterations. The current flight cache is scalar. The diagonal versions need their own factors. Config 24 is Cold with matched scalar factors.
- Elapsed time includes warm-start work, ADMM sweeps, acceleration, trial sweeps, and preemption at FreeRTOS priority 1, the flight worker priority. It excludes loading benchmark data into RAM, generating factors, sensing, learning, scheduling a plan, and scoring or radio transfer. Earlier background replays used a different priority, memory path and cost model. The two images differ only in the accepted iteration budget cap and host test bounds. The driver inhibits motor output. All commands are returned to the host for scoring. The onboard TIM7 count interval is 85/84 microseconds.

See [the replay instructions](../README.md) for the inputs, code and verification steps.

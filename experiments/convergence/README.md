# Convergence on state- and input-constrained MPC problems

This is the controlled desktop comparison used for Table I. The C++ solver uses the TinyMPC quadrotor model with exact finite-horizon factors. The historical reference is a tuned fixed penalty of 40. The adaptive penalty candidate here is a research implementation. The reported speedup is relative to that fixed reference.

From the repository root, use a C++17 compiler and the [Python environment](../admm/README.md).

    git submodule update --init TinyMPC
    python3 experiments/convergence/run.py

The script builds the solver, generates independent OSQP answers, tunes on the training split and evaluates the held-out split. Set `CXX` to choose the compiler. Outputs go to `build/convergence/results/`. The comparison uses mean iterations and the median of three timing-run means. The [recorded results](recorded/summary.csv) use split 0 for training and split 1 for the 150 test problems. Timing varies by host.

To run the seven archived configurations directly with the same model and problems, use the executable built above.

    p=experiments/convergence/recorded
    build/convergence/benchmark "$p/model.txt" "$p/problems.txt" "$p/timing0.txt" > build/convergence/replay.csv

The solver checks maximum consensus and reduced stationarity residuals against 1e-4 and 1e-3. The sweep count includes Anderson trials. [The single-precision board tests](../admm/) measure the first projected command and solve time on the device.

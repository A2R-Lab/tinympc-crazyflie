# TinyMPC on Crazyflie — A²R Lab Research Sandbox

A²R Lab uses this repository to develop and test experimental TinyMPC controllers on Crazyflie hardware. Individual branches contain work in progress.

For the official Crazyflie integration, see [TinyMPC/tinympc-crazyflie](https://github.com/TinyMPC/tinympc-crazyflie).

## Adaptive dynamics and ADMM benchmarks

Start with the [project code map](ADAPTIVE_DYNAMICS.md) for the online estimator, TV-MPC and mass-dependent cache. The [convergence study](experiments/convergence/) and [STM32 replay and figure scripts](experiments/admm/) include the data and offline checks used in the report.

## Research branches

- [Adaptive dynamics](ADAPTIVE_DYNAMICS.md) adds online system identification, time-varying MPC, fast Riccati cache updates and offline tests.
- `main` contains the [TinyMPC Eigen controller](apps/controller_tinympc_eigen/) used as the research baseline.
- [`research/eigen-task-psd`](https://github.com/A2R-Lab/tinympc-crazyflie/tree/research/eigen-task-psd) contains the task-based controller and PSD obstacle-avoidance experiments.

## Build the research baseline

1. Clone the repository with submodules.

```bash
git clone --recursive git@github.com:A2R-Lab/tinympc-crazyflie.git
cd tinympc-crazyflie
```

2. Build from the controller app directory.

```bash
cd apps/controller_tinympc_eigen
make clean
make
```

3. Flash from the same directory.

```bash
CLOAD_CMDS="-w radio://0/80/2M/E7E7E7E7E7" make cload
```

## Notes

- The controller build wraps the Crazyflie firmware build system automatically.
- On macOS, the app `Makefile` auto-detects GNU `coreutils` and `gnu-sed` shims when Homebrew provides them.
- On `main`, selecting TinyMPC starts the stored figure eight by default. See [controller behavior](apps/controller_tinympc_eigen/README.md#controller-behavior) to use commander setpoints.

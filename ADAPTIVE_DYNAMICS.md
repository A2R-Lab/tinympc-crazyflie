# Adaptive dynamics for TinyMPC

This branch contains two related implementations. The native C++ library has an optional mass-dependent Riccati cache. The experimental Crazyflie controller uses a separate C solver for time-varying dynamics and direct motor commands. Existing callers retain the default double precision API.

## Code map

| Component | Start here |
| --- | --- |
| ADMM convergence | [Desktop tuning, solver and measurements](experiments/convergence/) |
| Embedded acceleration | [STM32 replays and active-set policy](experiments/admm/) |
| Report figures | [Flight traces, mass replay and plotting code](experiments/admm/figures/) |
| Mass grid | [Native API and implementation patch](patches/tinympc-cache.patch) |
| Closed-loop simulation and matched replay | [Mass experiments](experiments/mass_replay). The replay uses an instrumented copy of the setup API to count warm and cold iterations. |
| Time-varying model and offline Riccati recursion | [Linearization](experiments/adaptive_dynamics/bank28.py) and [factor generation](experiments/adaptive_dynamics/bank29.py) |
| Online identification | [Motor and body fits](experiments/adaptive_dynamics/src/rotor26.h) and [prediction confidence](experiments/adaptive_dynamics/src/policy28.h) |
| Adaptive controller | [Rolling cache](experiments/adaptive_dynamics/src/cache28.h) and [motor-level ADMM](experiments/adaptive_dynamics/src/direct.c) |
| Embedded implementation | [Crazyflie application](apps/flip_mpc), including the generated tables and host tests |

## Offline checks

Run from the repository root with Bash, Python 3.11+, a C11/C++17 toolchain and address and undefined behavior sanitizers. On macOS select a compatible SDK if necessary. These commands use local data and require no aircraft.

    git submodule update --init TinyMPC
    python3 -m venv build/venv
    source build/venv/bin/activate
    python3 -m pip install -r experiments/adaptive_dynamics/requirements.txt
    bash experiments/mass_replay/check.sh
    (cd experiments/adaptive_dynamics && python3 check.py)
    bash apps/flip_mpc/check.sh

The mass benchmark stages the pinned TinyMPC source and applies the native patch under build/. Both upstream submodule pins stay unchanged. The first test exercises the cache API and compares 576 replay results at ten ADMM iterations. The second compares the C implementation against five iterations of a dense formulation on 44 problems and checks gain approximation on four simulated plants. The last tests the embedded control callback on the host. Host checks do not measure airborne latency.

## Experimental design

The mass grid assumes a known centered payload. It uses the nearest of 16 anchors covering mass ratios 1.00 through 1.30 in increments of 0.02. Apply the first-order correction once before ADMM. The native grid checks the model and cost conventions before accepting a table.

The 16-state flight model includes four rotor speeds. TV-MPC follows a precomputed sequence of dynamics and gains. Adaptive TV-MPC also fits actuator lag and body response from RPM and gyroscope data. It updates the nominal motor plan and feedback cache every 250 ms during the first four seconds of the bowl, then holds the estimates for the second pass. The shared hover sensitivities approximate changes to the path-dependent factors. Accuracy can vary with tilt.

The packaged calibration contains fitted parameters and a mass estimate. The original training benchmark is linked in [the download script](experiments/adaptive_dynamics/download.py). The numeric suffixes on files indicate development revisions. The app directory retains the historical firmware build name. Its trajectory is an upright bowl.

## Firmware scope

The adaptive application requires a separate firmware checkout from the baseline. Its build was tested with the external Bitcraze crazyflie-firmware repository at 96a2bb02a4a95ed4476c99cd6193768eb9e7295a with the included flight-platform.patch. The platform license accompanies that patch. Embedded builds require the separate platform checkout, submodules and ARM toolchain. The default profile is replay. The host tests exercise the source without deploying firmware.

# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

`safe-rl-qp-mc-rtc-superbuild` is the install path for **Acc-CBF-QP** (Muraccioli, Cariou et al., *Safe Execution of RL Policies via Acceleration-based CBF-QP Constraint Enforcement for Real-World Robotic Deployments*, IROS 2026). It is a fork of [mc-rtc-superbuild](https://github.com/mc-rtc/mc-rtc-superbuild): a collection of CMake files that clone, build and install mc_rtc and everything around it. The repository itself contains no C++ of the method; the method lives in projects the superbuild clones:

- `bastien-muraccioli/mc_rtc` (fork; acceleration-level CBF constraints in `DynamicsConstraint`, `TorqueJointTask`)
- `bastien-muraccioli/rl_controller` — `RLController`, an mc_rtc FSM controller that runs an ONNX policy (bundled `policy/walking_better_h1.onnx`, `standing_h1.onnx`) at 40 Hz and passes its PD torque through the QP (TorqueTask) at 400 Hz, or bypasses the QP when `use_QP: false`
- `bastien-muraccioli/mc_mujoco` + `h1_mj_description` (MuJoCo 3.5.0 simulation), `mc_h1`, `h1_description`, `mc_unitree2` (real-robot driver), `mc_state_observation`, `mc_external_forces_observer`, `mc_joystick_plugin`

All clones track `origin/main`/`origin/master` (unpinned). The experiment logs of the paper and the original (FDTask-capable) sources are in a separate repository, [safe-rl-qp/mc-safe-rl-qp](https://github.com/safe-rl-qp/mc-safe-rl-qp).

## Build (README flow)

```bash
utils/bootstrap-linux.sh                 # apt toolchain, Kitware CMake, ~/.mc-rtc-venv
source ~/.mc-rtc-venv/bin/activate
cmake --preset release-notests           # or relwithdebinfo; WITH_H1=ON by default
cmake --build --preset release-notests   # clones into ../workspace/devel, installs into ../workspace/install
source ../workspace/install/setup_mc_rtc.sh
```

The superbuild runs `sudo apt-get install` during configure. Per-project parallelism: `-DBUILD_PARALLEL_JOBS=N` (default 0 = make on one core); projects are built one after another. Presets: see `CMakePresets.json` (`-noros`, `-nopython`, `-notests` variants).

## Run

`~/.config/mc_rtc/mc_rtc.yaml`:

```yaml
MainRobot: H1
Enabled: RLController
Timestep: 0.0025
LogPolicy: threaded
```

then `cd ../workspace/devel/rl_controller/policy && mc_mujoco --sync` (must be started from the policy folder). `--without-visualization` runs headless. mc_rtc writes binary logs (`mc-control-RLController-*.bin`) to `LogDirectory` (default `/tmp`); `mc_bin_to_log` converts them to CSV. Logs are about 0.8 GB per minute as CSV.

## Architecture

- `CMakeLists.txt` → `cmake/*.cmake` (AddProject/AddCatkinProject/AptInstall machinery, ROS detection), `mc_rtc.cmake` (core libraries: SpaceVecAlg, RBDyn, Tasks, tvm, mc_rtc, state observation), `robots/*.cmake` (`WITH_<robot>` options; `H1.cmake` is ON), `extensions/*.cmake` (mc_mujoco + MuJoCo download, rl_controller, joystick plugin, external-forces observer).
- `.devcontainer/`, `.github/workflows/devcontainer-ci.yaml`: devcontainer images (pushed to ghcr.io, not publicly pullable at the time of replication). `.github/workflows/install-test.yml`: CI that builds in `ubuntu:22.04/24.04` and runs `mc_mujoco --sync` for 5 s under Xvfb.

## Docker (replication)

- `Dockerfile` (root): `ubuntu:24.04`, runs `utils/bootstrap-linux.sh` and the `release-notests` preset as user `mcrtc` (temporary passwordless sudo, removed at the end), Python bindings off, `BUILD_JOBS` (default 3) parallel jobs per project.
- `docker/run_demo.sh` (default `CMD`): runs the bundled walking policy with a null velocity command in MuJoCo headless twice — QP bypassed (`RL`) and through the Acc-CBF-QP (`QP`, TorqueTask) — for `DEMO_SECONDS` (60) simulated seconds each, converts the mc_rtc logs to CSV and counts violations with `docker/evaluate_violations.py`; prints `[demo] RESULT: PASS|FAIL`.
- `docker/evaluate_violations.py`: numpy reimplementation of the violation counting in `ExperimentLogs/H1/plot_simu.ipynb` (mc-safe-rl-qp); validated on the authors' bundled CSVs (reproduces Table II simulation column exactly).

```bash
docker build --progress=plain -t osrr/safe-rl-qp__safe-rl-qp-mc-rtc-superbuild:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/safe-rl-qp__safe-rl-qp-mc-rtc-superbuild:demo
```

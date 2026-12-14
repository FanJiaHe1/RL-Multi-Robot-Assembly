# Running the archive

[Home](../README.md) · [Local model restoration](../simulation/README.md)

## Python setup

Use a short checkout path on Windows x64. The recorded environment was CPython 3.10.10, CPU PyTorch 2.5.1, Gymnasium 1.0.0, Stable-Baselines3 and sb3-contrib 2.4.0, RoboDK Python API 5.6.8 and desktop 6.2.0.27007. The Python API alone suffices for event evaluation.

```bat
setup.cmd
run.cmd check
run.cmd evaluate
run.cmd buffer-test
```

The setup script uses `py -3.10` or the interpreter in `IAR_PYTHON`. It creates a local virtual environment and installs [the pinned packages](../requirements.txt). For offline installation, set `IAR_WHEELS` to the authorised release's `Environment\wheels` directory before setup. This is the tested installation source. Availability on public package indexes may vary.

The equivalent Python entry point is `python -B portfolio.py evaluate`. It verifies the frozen inputs before loading the trusted group checkpoint. Never load a replacement checkpoint from an untrusted source. Expect 44 actions for each evaluation seed and about 1180.339 **model seconds**. This is an offline regression check.

## Tests

The buffer command uses the actual inventory and the full-buffer branch of the tray controller with a mock API link. To test the other logic on a bare clone, run these commands from the repository root in Command Prompt.

```bat
call .venv\Scripts\activate.bat
pushd 02_RoboDK_Workstation\Original_Runtime\RL
python -B -m pytest -q tests/test_core.py tests/test_assembly_demo.py tests/test_demo_v2.py -k "not playback_speed_acceleration_and_continuity and not continuous_profile_bounds_and_real_endpoints"
popd
```

After [restoring the local models](../simulation/README.md), remove the `-k` filter for both trajectory tests. The historical test collection also contains training and desktop integration cases. The commands here select the offline subset.

## Optional research runs

These commands deliberately start new training. Skip them to inspect or reproduce the released evaluation.

```bat
run.cmd train --algorithm ppo --minutes 20 --seed 7
run.cmd train --algorithm dqn --minutes 20 --seed 7
run.cmd resume --run-id YOUR_LOCAL_RUN_ID --minutes 15
```

Only resume a locally generated run with its own metadata and checkpoints under `RL/runs/assembly`. The selected portable checkpoint is for evaluation. The source implements continuation of local runs. No training or continuation was run during packaging.

## Playback

Use an authorised release and a valid desktop licence. See [the restoration commands](../simulation/README.md). `run.cmd preflight` prepares and verifies an isolated station copy without making a connection. `demo.cmd` starts the full offline replay. `run.cmd capacity` runs a separate 36-place test with prepared objects. Keep the simulator in offline mode. Never connect these research scripts to physical hardware.


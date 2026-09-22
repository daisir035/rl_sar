# RL SAR: V2 Basic Walk and DreamWaQ

This checkout supports the remote V2 wheeled quadruped profiles
`0315/basic_walk` and `0315/dreamwaq`. The local robot retains its intentional 16-DoF wheel
conversion. Other robot policies and obsolete binaries were retired outside
this checkout; historical training artifacts were not deleted.

## Build and Run

```bash
cd /home/dell/Github/rl_sar
bash build.sh
./cmake_build/bin/rl_sim_mujoco 0315 scene
./cmake_build/bin/rl_sim_mujoco 0315 scene dreamwaq
./yolo progui
```

The standalone build uses the existing local ONNX Runtime and MuJoCo libraries.
It does not build ROS or hardware executables. In Sim2Sim Pro, select robot
`0315` and policy `basic_walk` (remote onnx_1) or `dreamwaq` (remote onnx_2).
Stop the current simulation before starting a different policy.
The initial basic_walk policy preserves the remote graph and weights of
`policy_20260602_basic_move.onnx` with local ONNX metadata added; provenance is in
`policy/0315/basic_walk/source.json`.

## Train and Import

Train `0315 / v2_basic_walk` on flat ground in `/home/dell/Github/doglab_mjlab`,
then optionally finetune its actor with `v2_basic_walk_rough` for mixed terrain.
Both use this same deployment interface; no per-terrain model switching is required.
Run `doglab export --run RUN_ID` for the chosen final run.
Import the resulting ONNX together with its sibling `deployment.json` and
`validation.json` using `scripts/import_basic_walk.py` or the GUI.

For basic_walk, float32 `input [1,10,55]` to `output [1,16]` with
`deployment_profile=remote_v2_basic_walk_v1` is required.
Checkpoint `.pt`, the old 57-input policy, TITA, and phase-free policies are
not interchangeable and are rejected. Retrain old checkpoints; do not relabel
their profile metadata.

DreamWaQ uses the unchanged remote `policy_0913-dwq-795.onnx` and
`remote_robot_cfg.yaml` snapshot in `policy/0315/dreamwaq/`. Both are checksum
validated. This profile currently accepts that reference model only; it does
not accept basic_walk checkpoints or newly trained DreamWaQ weights.
Use `scripts/import_basic_walk.py --policy dreamwaq MODEL.onnx` to import
another copy of the same verified model.

Its inputs are float32 `obs [batch,73]` and `obs_history [batch,365]`;
output is `actions [batch,16]`. Five history frames are oldest-first,
initialized to zero, include the current frame, and have commands zeroed;
the separate current observation retains commands scaled by [2,2,0.25].
Wheel positions are zero in both relative and absolute position observations.
Joint tensors use each leg's hip/thigh/calf/wheel order; the adapter converts
to and from the simulator's grouped joints. Leg PD is 40/1, wheel PD is 0/0.5,
action scales are 0.25 and 10, and this policy has no phase or forward-command
wheel gate. Observation/raw-action limits are 100; wheel targets clip at 100.
Both profiles share the V2 pose states and nominal 50 Hz policy schedule.

## Basic Walk Behavior

- Policy period: 20 ms; observation history is oldest-first with zero startup.
- Observations: gyro x0.25, projected gravity, physical velocity commands,
  phase sin/cos, 12 relative leg positions, 16 velocities x0.05, 16 previous actions.
- Commands slew by at most [0.06,0.06,0.08] per tick.
- Phase uses the remote half-cycle stopping state machine and a 0.55 s period.
- Wheel outputs are gated at |vx| < 0.02 before raw previous-action feedback.
- Raw action clip is 100, leg scale 0.25, wheel scale 5 and wheel target clip 100.
- Leg PD is 30/2.5; wheel velocity gain is 0.6.
- Stand/lie-down use a 2 s cubic position/velocity trajectory from the measured
  entry state, with leg PD 100/1.5 and wheel PD 0/0.5, then hold the target.
  Lie-down targets [0,1.55,-2.65] on each front leg and [0,-1.55,2.65]
  on each rear leg; it does not automatically switch to damping.
- Passive damping is Kp=0, Kd=2 on all joints. Once a pose transition finishes,
  wheels follow 18*vx when |vx|>0.1, matching the remote pose states.
  These pose gains are separate from the ONNX policy gains. The current remote
  stand configuration disables force feedforward and enables position PD.

Remote steady-clock jitter is represented by nominal simulation ticks.
The deployed host discards some q/dq clamp return values; its declared
limits must not be confused with effective target transformation or firmware
limits. Physical torque caps, collision approximation and wheel conversion
provenance are recorded in the canonical assets' `v2_asset_provenance.json`.
Interface parity and simulation tests do not certify real-robot performance.

## Checks

```bash
ctest --test-dir cmake_build --output-on-failure
/home/dell/Github/doglab_mjlab/.venv/bin/python /home/dell/Github/doglab_mjlab/scripts/verify_v2_control.py
```

No remote files, configuration, packages or controller processes are changed by
these local build, train, export or import commands.

# RL SAR: V2 Basic Walk and DreamWaQ

This checkout supports the remote V2 wheeled quadruped profiles
`0315/basic_walk` and `0315/dreamwaq`. The local robot retains its intentional 16-DoF wheel
conversion. Code for other robots, ROS, Gazebo and hardware SDKs was removed
(tag `archive/upstream-multirobot-20261129`); the models kept here, and why, are
set out in `AGENTS.md`.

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
Stop the current simulation before starting a different policy or scene.
Restart an already-open GUI after updating the launcher.
The initial basic_walk policy preserves the remote graph and weights of
`policy_20260602_basic_move.onnx` with local ONNX metadata added; provenance is in
`policy/0315/basic_walk/policy_20260602_basic_move.onnx.source.json`.

## Xbox Controls

Connect the controller before starting MuJoCo. The simulator starts in the
standing pose with stand control active; pressing A first is no longer required.
X requests RL locomotion after the initial pose settles (an early press is
remembered). A returns to standing after lying down or entering passive mode.
B lies down; Y returns to passive damping. The existing RB + D-pad Up
(RL) and LB + X (passive) shortcuts also work for the local controller.
Standard browser mappings and Qt's raw Bluetooth Xbox `045e:0b13` layout
are supported; the remote page displays which mapping is active. Unknown raw
browser layouts are disabled instead of guessing mode-switch buttons.
Web commands use a 20 Hz heartbeat. Missing UDP traffic for 500 ms clears
the remote velocity; malformed or nonfinite packets are rejected. The page
shows Connected only after an actual UDP acknowledgement.
The left stick controls forward/backward and lateral velocity; only the right
stick's horizontal axis controls yaw. The camera starts behind the robot and
follows its heading. Reload the remote-control page after restarting its bridge
when updating the web controls.

## Web Remote Control

`rl_sim_mujoco` listens for UDP commands on `0.0.0.0:9876`
(`x=0.50&y=0.00&yaw=0.20&state=locomotion`; velocities in [-1, 1], `state` one of
`getup`, `locomotion`, `getdown`, `passive`). `scripts/udp_remote_bridge.py [SIM_HOST]`
serves a phone page on port 5000 and forwards it to the simulator (default
`127.0.0.1`). The left pad sets forward/lateral velocity, the right pad yaw; the
buttons switch the same states as the controller.

## Scenes

The launcher checks scene compatibility with the built MuJoCo binary. Invalid
XML and non-0315 robot models are excluded with a reason in the simulation log.
The eight bundled usable scenes are:

| Scene | Use |
|---|---|
| `unitree_terrain/scene` | Flat ground; start here for model/controller checks |
| `scene` | Default obstacle and stair course |
| `scene_mixed_s42` | Mixed terrain with a clear spawn area |
| `scene_stairs_up_flat_down` | Ascending stairs, platform and descending stairs |
| `scene_steps_20_to_60cm` | High-step stress test; not a walking acceptance test |
| `scene_terrain` | Mixed terrain course |
| `scene_terrain_large` | Larger terrain course |
| `arenax_playground/terrain` | ArenaX terrain using the canonical 0315 robot |

`external_scenes/compound.xml`, `slope.xml` and `trick.xml` contain saved HTTP
404 responses, and `humanoid.xml` contains a different robot. These files are
retained for inspection but are not offered as 0315 scenes. Stop the simulator,
select a scene in the launcher, then start it again. Native viewer Reload or
drag-and-drop safely exits with a restart message because the controller needs
fresh model bindings and state.

Generated heightfield paths resolve relative to the robot compiler's mesh
folder. Install `requirements-gui.txt` into `.venv` for the GUI, bridge and all
ten terrain presets. Generation errors are reported instead of silently
omitting the requested heightfield.

## Policy Folders and Models

Each Slot has one Policy folder, `policy/0315/basic_walk/` (0x51) and
`policy/0315/dreamwaq/` (0x52). Every model in it is tracked by git with a
Source record `<model>.source.json` naming its Run or vendor copy and its hash;
`test_policy_records.py` checks this. Train and export in
`/home/dell/Github/doglab_mjlab`, then copy a model in with its record:

```bash
# in doglab_mjlab
python scripts/import_rlsar.py logs/artifacts/0315/<task>/<run>/<model>.onnx --select
```

To run another model already in a folder, select it in the GUI or with
`.venv/bin/python scripts/select_model.py basic_walk <model>.onnx`. Selection
validates the policy interface and finite inference, then changes only
`model_name`; it is a local change, and the committed `config.yaml` keeps the
Reference model selected.

For basic_walk, float32 `input [1,10,55]` to `output [1,16]` with
`deployment_profile=remote_v2_basic_walk_v1` is required when profile metadata
is present. Interface checks also apply to older models without that metadata.
Checkpoint `.pt`, the old 57-input policy, TITA, and phase-free policies are
not interchangeable and are rejected. Retrain old checkpoints; do not relabel
their profile metadata.

DreamWaQ defaults to `policy_0913-dwq-795.onnx` and uses the pinned
`remote_robot_cfg.yaml` snapshot in `policy/0315/dreamwaq/`. The configuration
snapshot is checksum validated. Compatible newly trained models are accepted
in `dreamwaq`; basic_walk models are rejected
from these slots. Shape and finite-output checks do not prove that a model
was trained with matching observation semantics or that it walks well.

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
# Explicit integration check: requires an unused UDP port 9876 and Xvfb.
xvfb-run -a .venv/bin/python src/rl_sar/test/test_v2_runtime.py
/home/dell/Github/doglab_mjlab/.venv/bin/python /home/dell/Github/doglab_mjlab/scripts/basic_walk_verify_control.py
```

No remote files, configuration, packages or controller processes are changed by
these local build, train, export or import commands.

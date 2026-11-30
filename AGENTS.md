# RL SAR: working rules

Read `GLOSSARY.md` before naming anything: Slot, Policy folder, Source record, Reference model and Scene have one
meaning each. A new concept gets a glossary entry before it gets a name in code, commits or docs.

## Scope

This repository runs 0315 policies in MuJoCo against the robot host's Slots: `basic_walk` (0x51) and `dreamwaq`
(0x52). It is the sim2sim check between training in `~/Github/doglab_mjlab` and the robot; the robot itself runs
the vendor's host, not this code. It is a fork of `fan-ziqi/rl_sar` that no longer merges upstream: code for other
robots, ROS, Gazebo and hardware SDKs was removed (tag `archive/upstream-multirobot-20261129`). Code that no build
target or test reaches is deleted, not kept for later.

## Common operations

```bash
bash build.sh                                                  # build + every CTest check
./cmake_build/bin/rl_sim_mujoco 0315 <scene> [basic_walk|dreamwaq]
./yolo progui                                                  # GUI
.venv/bin/python scripts/select_model.py <slot> <model>.onnx   # switch the selected model
./cmake_build/bin/rl_sim_mujoco --validate-model <model>.onnx <slot>
xvfb-run -a .venv/bin/python src/rl_sar/test/test_v2_runtime.py
# a new model: in ~/Github/doglab_mjlab, uv run python scripts/import_rlsar.py RUN/<model>.onnx
```

Scenes are `src/rl_sar_zoo/0315_description/mjcf/<scene>.xml`; start with `unitree_terrain/scene` (flat).

## Host contract

The policy adapters (`ForwardBasicWalk`, `ForwardDreamWaQ`) and the pose states in `fsm_robot/fsm_0315.hpp`
reproduce what the host does to each Slot's inputs and outputs, as recorded in doglab's `docs/host_contract.md`.
A change to them cites that document or a robot recording; matching tensor shapes alone prove nothing about
observation semantics.

## Policy folders

- One Policy folder per Slot, `policy/0315/basic_walk/` and `policy/0315/dreamwaq/`; `test_policy_records.py`
  fails on any other folder.
- A model that is kept is committed with its Source record `<model>.source.json`; `test_policy_records.py`
  checks committed models only, so a freshly imported model never breaks the build.
- A folder keeps its Reference model, the deployed model, the model of its Task's Baseline and the candidates of
  doglab's Open experiments. A model that stops being one of these is deleted (`git rm`); its Source record names
  the Run, which doglab keeps or summarises in `evaluations/`.
- Models arrive through doglab's `scripts/import_rlsar.py`, which copies any ONNX, writes the Source record and
  selects it. The committed `config.yaml` selects the Reference model; selecting another model (import, GUI,
  `scripts/select_model.py`) is a local change that is not committed.

## Checks

`bash build.sh` builds and runs every CTest check; it passes before each commit. A change to the simulator,
control loop or input handling also passes `xvfb-run -a .venv/bin/python src/rl_sar/test/test_v2_runtime.py`.

## Comments

Comments carry what the code cannot: where a number was measured or copied from (host config, recording,
reference repository), the external limit behind a choice (host contract, MuJoCo, hardware), and why a non-obvious
option won. Code that reads clearly stands without a comment, and sections are separated by blank lines.

## Commits and history

- One topic per commit, with a scope: `fix(sim)`, `feat(policy)`, `refactor(core)`, `fix(gui)`, `fix(assets)`,
  `docs`, `chore`. Moves and renames go in their own commit, so `git log --follow` keeps working.
- Commit messages are in Chinese; code, comments and documents are in English.
- `main` is the only branch; work that leaves `main` is kept as an annotated `archive/*` tag stating why.

## Issue tracker and agent docs

GitHub Issues on `daisir035/rl_sar`. This is a fork, so every `gh` command passes `--repo daisir035/rl_sar`;
nothing is ever filed on `fan-ziqi/rl_sar`. Commands: `docs/agents/issue-tracker.md`; labels:
`docs/agents/triage-labels.md`; glossary and ADR layout: `docs/agents/domain.md`.

## Where things are recorded

- `docs/reviews/`: dated usage reviews, each with its findings and what was verified.
- `git tag -l -n1 'archive/*'`: every line of work that left `main`.

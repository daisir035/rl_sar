# RL SAR

MuJoCo sim2sim runs of 0315 wheel-legged quadruped policies, checked against the model slots of the dog-v2
robot host. Slot, Host contract and Reference model mean the same as in `doglab_mjlab/GLOSSARY.md`.

## Deployment

**Slot**:
A model interface on the robot host (basic_move 0x51, DreamWaQ 0x52) that fixes a policy's inputs, outputs and the
host's gates around them.
_Avoid_: mode, ABI, profile (a profile is the slot's description file)

**Host contract**:
What the robot host does to a slot's model inputs and outputs (dead zones, command ramps, clips, gates).
_Avoid_: firmware behavior, FSM rules

**Reference model**:
The vendor's own model for a slot, used as the yardstick for evaluation.
_Avoid_: official policy, vendor baseline

## Simulation

**Policy folder**:
The directory holding every model this repository runs for one Slot, with the selection of which one runs.
_Avoid_: policy, slot directory, dwq folder

**Source record**:
The file beside a model that says where it came from (Run or vendor copy) and fixes its hash.
_Avoid_: manifest, provenance file, metadata

**Scene**:
A MuJoCo world containing the 0315 robot and a terrain, chosen at launch.
_Avoid_: map, world, terrain (a terrain is part of a scene)

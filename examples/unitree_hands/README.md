# Unitree Hand Workflows

This directory provides an end-to-end example for Unitree-mounted hands, covering source acquisition, URDF preparation, profile export, native grasp planning, dataset serialization, and offline viewer generation.

## Pinned Upstream Sources

Acquire upstream models from the pinned repositories and retain their license notices (`BSD-3-Clause` for `unitree_ros`; `Apache-2.0` for `xr_teleoperate`):

```bash
git clone https://github.com/unitreerobotics/unitree_ros.git upstream/unitree_ros
git -C upstream/unitree_ros checkout de7f712acbe0b9dde77ca4e1c35183396c2a9b82

git clone https://github.com/unitreerobotics/xr_teleoperate.git upstream/xr_teleoperate
git -C upstream/xr_teleoperate checkout 7e5026e4732cf166bcd1210d7958a75575d5fc95
```

## Run the Complete Workflow

Run from the repository root with native GraspIt!, MuJoCo, and `xvfb-run`. The command prepares the URDF, exports the GraspIt! hand model using its profile, runs `ContactPlanner` on a standard object (`cube50`, `cylinder50x100`, or `sphere60`), writes a schema 1.0 NPZ/JSON archive, and generates a self-contained HTML viewer.

```bash
PYTHONPATH=$PWD xvfb-run -a python3 examples/unitree_hands/run_workflow.py \
  --hand unitree_dex3_1_left \
  --urdf upstream/unitree_ros/robots/dexterous_hand_description/dex3_1/dex3_1_l.urdf \
  --object cube50 \
  --out output/unitree_dex3_1_left_cube50
```

Available `--hand` profiles match the files in `examples/hand_profiles/`:

- `unitree_dex3_1_left`, `unitree_dex3_1_right` (`dex3_1_{l,r}.urdf`)
- `unitree_dex5_1_left`, `unitree_dex5_1_right` (`Dex5-URDF-{L,R}.urdf`)
- `unitree_dex2_5_left`, `unitree_dex2_5_right` (`{Left,Right}_Hand.urdf`)
- `unitree_inspire_dfx_left`, `unitree_inspire_dfx_right` (`inspire_hand_{left,right}.urdf`)
- `unitree_brainco_v2_left`, `unitree_brainco_v2_right` (`brainco_{left,right}.urdf`)

## Outputs and Coordinate Conventions

Each output directory contains `prep/scene.xml`, `export/hand/<hand>.xml`, `export/hand/<hand>.json`, `export/profile-report.json`, `candidates.json`, `<hand>_<object>.npz` with its `<hand>_<object>.json` sidecar, and `viewer.html`. Planner JSON records translations in millimeters, joint angles in radians, and quaternions in `(w, x, y, z)` order; schema 1.0 NPZ archives store translations and contact positions in meters. Native GraspIt! scores (`native_epsilon`) remain separate from recomputed wrench metrics (`nominal_epsilon`, `expected_epsilon`, `epsilon_cvar`).

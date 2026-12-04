"""Prepare, export, plan, archive, and visualize grasps for Unitree-oriented hands."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import mujoco
import numpy as np

from graspit_py.convert.mjcf_hand import export_body
from graspit_py.core import bindings as gp
from graspit_py.dataset import export_dataset
from graspit_py.planning import ContactPlanner, HandFrame, PlannerConfig
from graspit_py import viewer


REPO_ROOT = Path(__file__).resolve().parents[2]
PROFILES_DIR = REPO_ROOT / "examples" / "hand_profiles"

HAND_SPECS = {
    "unitree_dex3_1_left": {
        "urdf_rel": "robots/dexterous_hand_description/dex3_1/dex3_1_l.urdf",
        "hand_frame": HandFrame(approach_axis=(0.0, -1.0, 0.0), finger_axis=(1.0, 0.0, 0.0), grasp_center_mm=(70.0, -55.0, 0.0)),
        "open_dofs": None,
        "standoff_mm": 125.0,
    },
    "unitree_dex3_1_right": {
        "urdf_rel": "robots/dexterous_hand_description/dex3_1/dex3_1_r.urdf",
        "hand_frame": HandFrame(approach_axis=(0.0, 1.0, 0.0), finger_axis=(1.0, 0.0, 0.0), grasp_center_mm=(70.0, 55.0, 0.0)),
        "open_dofs": None,
        "standoff_mm": 125.0,
    },
    "unitree_dex5_1_left": {
        "urdf_rel": "robots/dexterous_hand_description/dex5_1/Dex5-URDF-L/Dex5-URDF-L.urdf",
        "hand_frame": HandFrame(approach_axis=(0.0, 0.0, -1.0), finger_axis=(0.0, 1.0, 0.0), grasp_center_mm=(0.0, 85.0, -55.0)),
        "open_dofs": {"Yaw_11L": 0.45},
        "standoff_mm": 130.0,
    },
    "unitree_dex5_1_right": {
        "urdf_rel": "robots/dexterous_hand_description/dex5_1/Dex5-URDF-R/Dex5-URDF-R.urdf",
        "hand_frame": HandFrame(approach_axis=(0.0, 0.0, 1.0), finger_axis=(0.0, 1.0, 0.0), grasp_center_mm=(0.0, 85.0, 55.0)),
        "open_dofs": {"Yaw_11R": 0.45},
        "standoff_mm": 130.0,
    },
    "unitree_dex2_5_left": {
        "urdf_rel": "robots/dexterous_hand_description/dex2_5/Left_Hand.urdf",
        "hand_frame": HandFrame(approach_axis=(0.0, -1.0, 0.0), finger_axis=(1.0, 0.0, 0.0), grasp_center_mm=(65.0, -45.0, 0.0)),
        "open_dofs": None,
        "standoff_mm": 120.0,
    },
    "unitree_dex2_5_right": {
        "urdf_rel": "robots/dexterous_hand_description/dex2_5/Right_Hand.urdf",
        "hand_frame": HandFrame(approach_axis=(0.0, 1.0, 0.0), finger_axis=(1.0, 0.0, 0.0), grasp_center_mm=(65.0, 45.0, 0.0)),
        "open_dofs": None,
        "standoff_mm": 120.0,
    },
    "unitree_inspire_dfx_left": {
        "urdf_rel": "assets/inspire_hand/inspire_hand_left.urdf",
        "hand_frame": HandFrame(approach_axis=(-1.0, 0.0, 0.0), finger_axis=(0.0, -1.0, 0.0), grasp_center_mm=(-60.0, -150.0, 0.0)),
        "open_dofs": {"L_thumb_proximal_yaw_joint": 1.2},
        "standoff_mm": 130.0,
    },
    "unitree_inspire_dfx_right": {
        "urdf_rel": "assets/inspire_hand/inspire_hand_right.urdf",
        "hand_frame": HandFrame(approach_axis=(-1.0, 0.0, 0.0), finger_axis=(0.0, -1.0, 0.0), grasp_center_mm=(-60.0, -150.0, 0.0)),
        "open_dofs": {"R_thumb_proximal_yaw_joint": 1.2},
        "standoff_mm": 130.0,
    },
    "unitree_brainco_v2_left": {
        "urdf_rel": "assets/brainco_hand/brainco_left.urdf",
        "hand_frame": HandFrame(approach_axis=(1.0, 0.0, 0.0), finger_axis=(0.0, 0.0, 1.0), grasp_center_mm=(36.0, -12.0, 95.0)),
        "open_dofs": {"left_thumb_metacarpal_joint": 1.2},
        "standoff_mm": 130.0,
    },
    "unitree_brainco_v2_right": {
        "urdf_rel": "assets/brainco_hand/brainco_right.urdf",
        "hand_frame": HandFrame(approach_axis=(1.0, 0.0, 0.0), finger_axis=(0.0, 0.0, 1.0), grasp_center_mm=(36.0, 12.0, 95.0)),
        "open_dofs": {"right_thumb_metacarpal_joint": 1.2},
        "standoff_mm": 130.0,
    },
}

OBJECT_SPECS = {
    "cube50": "<geom type=\"box\" size=\"0.025 0.025 0.025\" mass=\"0.1\"/>",
    "cylinder50x100": "<geom type=\"cylinder\" size=\"0.025 0.050\" mass=\"0.15\"/>",
    "sphere60": "<geom type=\"sphere\" size=\"0.030\" mass=\"0.12\"/>",
}


def build_standard_object(object_id: str, out_dir: Path) -> Path:
    """Export one standard primitive object from MuJoCo into GraspIt! XML/OFF."""
    if object_id not in OBJECT_SPECS:
        raise ValueError(f"Unknown object_id {object_id!r}; expected one of {sorted(OBJECT_SPECS)}")
    mjcf = (
        f"<mujoco><worldbody><body name=\"{object_id}\">"
        f"{OBJECT_SPECS[object_id]}</body></worldbody></mujoco>"
    )
    model = mujoco.MjModel.from_xml_string(mjcf)
    return export_body(model, object_id, out_dir)


def open_dof_vector(dof_joints: list[str], overrides: dict[str, float] | None) -> np.ndarray:
    vec = np.zeros(len(dof_joints), dtype=float)
    if overrides:
        for name, val in overrides.items():
            vec[dof_joints.index(name)] = float(val)
    return vec


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", required=True, choices=sorted(HAND_SPECS))
    parser.add_argument("--urdf", type=Path, required=True, help="Path to pinned upstream URDF")
    parser.add_argument("--object", default="cube50", choices=sorted(OBJECT_SPECS))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--mesh-collision", choices=("source", "convex_hull"), default="convex_hull")
    parser.add_argument("--n-directions", type=int, default=16)
    parser.add_argument("--n-rolls", type=int, default=2)
    parser.add_argument("--n-pose-samples", type=int, default=4)
    parser.add_argument("--top-k", type=int, default=5)
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    profile_path = PROFILES_DIR / f"{args.hand}.json"
    spec = HAND_SPECS[args.hand]

    prep_dir = out / "prep"
    export_dir = out / "export"
    obj_dir = out / "object"

    subprocess.check_call([
        sys.executable, str(REPO_ROOT / "examples" / "prepare_urdf_hand.py"),
        str(args.urdf.resolve()), str(prep_dir),
        "--profile", str(profile_path), "--geometry-only",
    ])
    env = dict(os.environ)
    extra_pp = f"{REPO_ROOT}:{REPO_ROOT / 'examples'}"
    env["PYTHONPATH"] = f"{extra_pp}:{env['PYTHONPATH']}" if env.get("PYTHONPATH") else extra_pp
    subprocess.check_call([
        sys.executable, str(REPO_ROOT / "examples" / "export_hand_profile.py"),
        str(prep_dir / "scene.xml"), str(profile_path), str(export_dir),
        "--mesh-collision", args.mesh_collision, "--check",
    ], env=env)

    robot_xml = export_dir / "hand" / f"{args.hand}.xml"
    manifest = json.loads((export_dir / "hand" / f"{args.hand}.json").read_text())
    object_xml = build_standard_object(args.object, obj_dir)

    gp.initialize()
    world = gp.World()
    world.init()
    world.clear()
    if not (world.load_robot(str(robot_xml)) and world.load_graspable_body(str(object_xml))):
        raise RuntimeError("GraspIt! failed to load exported hand or object")

    cfg = PlannerConfig(
        n_directions=args.n_directions,
        n_rolls=args.n_rolls,
        standoff_mm=spec["standoff_mm"],
        n_pose_samples=args.n_pose_samples,
        seed=args.seed,
    )
    open_dofs = open_dof_vector(manifest["dof_joints"], spec["open_dofs"])
    planner = ContactPlanner(world, 0, cfg, hand=spec["hand_frame"], open_dofs=open_dofs)

    t0 = time.perf_counter()
    candidates = planner.plan(top_k=args.top_k)
    elapsed = time.perf_counter() - t0

    payload = {
        "robot": str(robot_xml),
        "object": str(object_xml),
        "hand": asdict(spec["hand_frame"]),
        "planner": {k: (list(v) if isinstance(v, tuple) else v) for k, v in asdict(cfg).items()},
        "dof_joints": manifest["dof_joints"],
        "seconds": elapsed,
        "rejections": planner.rejections,
        "units": {"length": "mm", "angle": "rad", "quaternion": "wxyz"},
        "candidates": [c.to_dict() for c in candidates],
    }
    plan_json = out / "candidates.json"
    plan_json.write_text(json.dumps(payload, indent=2, default=float) + "\n")

    if not candidates:
        print(f"0 candidates in {elapsed:.1f}s; rejections={planner.rejections}")
        return 1

    archive_npz = out / f"{args.hand}_{args.object}.npz"
    export_dataset(
        payload,
        archive_npz,
        hand_id=args.hand,
        object_id=args.object,
        dof_names=manifest["dof_joints"],
        source_path=plan_json,
        model_files={"robot_xml": robot_xml, "object_xml": object_xml},
    )

    records = viewer.load_records(archive_npz)
    hand_model = viewer.load_hand_model(robot_xml)
    obj_model = viewer.load_object_model(object_xml)
    scene = viewer.build_scene(records, hand=hand_model, object_model=obj_model,
                               title=f"{args.hand} on {args.object}")
    viewer_html = viewer.write_html(scene, out / "viewer.html")
    top = candidates[0]
    print(f"Wrote {len(candidates)} candidates ({elapsed:.1f}s), top native_epsilon={top.native_epsilon:.6f}, "
          f"nominal_epsilon={top.nominal_epsilon:.6f}, cvar={top.epsilon_cvar:.6f} -> {viewer_html}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

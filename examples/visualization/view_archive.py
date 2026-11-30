"""Write a grasp viewer for the saved rows with the largest native GraspIt! epsilon.

Extract the public LEAP mustard-bottle example, then run from the repository root:

    mkdir -p output/leap-example
    unzip docs/examples/learning/leap-mustard-example.zip -d output/leap-example
    PYTHONPATH=$PWD python examples/visualization/view_archive.py \
        output/leap-example/ycb_mustard_bottle.npz output/leap-example/mustard.html --top 8

The example archive contains no hand meshes, so the page shows the object
surface samples, contacts, normals, frames and quality labels. Supply the
exported LEAP robot XML and the prepared object XML through --robot and
--object to draw their geometry.
"""
import argparse
from pathlib import Path

import numpy as np

from graspit_py import viewer


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("archive", type=Path, help="schema 1.0 dataset .npz with its JSON sidecar")
    parser.add_argument("out", type=Path, help="output .html file")
    parser.add_argument("--top", type=int, default=8, help="number of rows to include (default: 8)")
    parser.add_argument("--robot", type=Path, help="GraspIt! robot XML with OFF link meshes")
    parser.add_argument("--object", type=Path, help="GraspIt! object XML with an OFF mesh")
    args = parser.parse_args()
    if args.top <= 0:
        parser.error("--top must be positive")
    records = viewer.load_records(args.archive)
    native = np.array([record.scores["native_epsilon"] for record in records.records])
    rows = np.argsort(-native, kind="stable")[:args.top].tolist()
    hand = viewer.load_hand_model(args.robot) if args.robot else None
    obj = viewer.load_object_model(args.object) if args.object else None
    scene = viewer.build_scene(records, hand=hand, object_model=obj, rows=rows,
                               title=f"{args.archive.stem}: {len(rows)} rows by native GraspIt! epsilon")
    path = viewer.write_html(scene, args.out)
    for warning in scene["warnings"]:
        print(f"warning: {warning}")
    print(f"Wrote {path} with source rows {rows}")


if __name__ == "__main__":
    main()

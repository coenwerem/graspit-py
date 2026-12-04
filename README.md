# graspit-py

[![License: GPL-3.0-or-later](https://img.shields.io/badge/license-GPL--3.0--or--later-blue)](LICENSE)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue)](setup.py)
[![Documentation](https://img.shields.io/badge/docs-online-brightgreen)](https://clintonenwerem.com/graspit-py/)
[![Household Dataset](https://img.shields.io/badge/dataset-Hugging%20Face-ffd21e)](https://huggingface.co/datasets/cenwerem/graspit-py-household)
[![arXiv:2611.29011](https://img.shields.io/badge/arXiv-2611.29011-b31b1b)](https://arxiv.org/abs/2611.29011)

A Python interface to [GraspIt!](https://graspit-simulator.github.io/) for grasp synthesis, contact analysis, and interactive visualization.

<details>
<summary>Contents</summary>

- [Demos](#demos)
- [Overview](#overview)
- [Supported Hands and Grasp Examples](#supported-hands-and-grasp-examples)
- [Installation](#installation)
- [First Grasp](#first-grasp)
- [Grasp Planning](#grasp-planning)
- [Interactive Grasp Viewer](#interactive-grasp-viewer)
- [Household Objects and Learning Data](#household-objects-and-learning-data)
- [MuJoCo Model Export](#mujoco-model-export)
- [Citation and References](#citation-and-references)
- [License](#license)
- [Contributing](#contributing)

</details>

## Demos

Click any demo to enlarge.

| LEAP Hand · Mustard Bottle | Shadow Hand · [Stanford Bunny](https://graphics.stanford.edu/data/3Dscanrep/) |
| :---: | :---: |
| <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/grasp-viewer-leap-dark.gif"><source media="(prefers-color-scheme: light)" srcset="docs/figures/grasp-viewer-leap.gif"><img src="docs/figures/grasp-viewer-leap.gif" alt="LEAP mustard-bottle grasp inspection with camera controls, contact normals, and candidate selection" width="460"></picture> | <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/grasp-viewer-shadow-bunny-dark.gif"><source media="(prefers-color-scheme: light)" srcset="docs/figures/grasp-viewer-shadow-bunny.gif"><img src="docs/figures/grasp-viewer-shadow-bunny.gif" alt="Shadow Hand grasping the Stanford Bunny, with contact normals, coordinate frames, and native grasp-quality labels" width="460"></picture> |
| Orbit, zoom, inspect contacts, and compare saved candidates | 11 contacts across five fingertips; native Ferrari–Canny ε = 0.197 |
| **Unitree Dex3-1 · Cylinder (50 mm × 100 mm)** | **Unitree Dex5-1 · Sphere (60 mm)** |
| <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/grasp-viewer-unitree-dex3-1-dark.gif"><source media="(prefers-color-scheme: light)" srcset="docs/figures/grasp-viewer-unitree-dex3-1.gif"><img src="docs/figures/grasp-viewer-unitree-dex3-1.gif" alt="Unitree Dex3-1 three-finger hand grasping a cylinder, with camera orbit, translucent object toggle, and candidate selection" width="460"></picture> | <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/grasp-viewer-unitree-dex5-1-dark.gif"><source media="(prefers-color-scheme: light)" srcset="docs/figures/grasp-viewer-unitree-dex5-1.gif"><img src="docs/figures/grasp-viewer-unitree-dex5-1.gif" alt="Unitree Dex5-1 five-finger hand grasping a sphere, with camera orbit, translucent object toggle, and candidate selection" width="460"></picture> |
| 11 contacts; native Ferrari–Canny ε = 0.273 | 11 contacts; native Ferrari–Canny ε = 0.519 |

[Viewer Usage and Controls](#interactive-grasp-viewer) · [Interactive Docs Demos](https://clintonenwerem.com/graspit-py/visualization.html)

## Overview

`graspit-py` exposes the [GraspIt! simulator](https://graspit-simulator.github.io/)
as a Python library for multifingered grasp synthesis, contact analysis, and
grasp-dataset generation. Researchers can generate grasps, characterize their
contact properties and quality under uncertainty in object pose and friction,
and use the resulting data for numerical analysis, optimization, and learning.

## Supported Hands and Grasp Examples

The [hand-model guide](https://clintonenwerem.com/graspit-py/hands.html) documents
native Barrett support and MuJoCo export profiles for RealHand L6, LEAP,
PSYONIC Ability, Shadow, Inspire, and Unitree-oriented hands (Dex3-1,
Dex5-1, Dex2/5, Inspire DFX, and BrainCo V2 in left and right variants).

| Hand | Interface & DOFs | Example / Grasp Record |
| --- | --- | --- |
| **[Barrett Hand](https://barrett.com/barretthand)** | Native GraspIt! XML (4 DOFs, 9 links) | [barrett_quickstart.py](docs/examples/barrett_quickstart.py) · [barrett-grasp.json](docs/examples/barrett-grasp.json) |
| **[RealHand L6](https://www.realhand.com/)** | MuJoCo export (6 DOFs, 11 hinges) | [examples/l6_workflow](examples/l6_workflow/README.md) · [realhand-l6-cube.json](docs/examples/realhand-l6-cube.json) |
| **[LEAP Hand](https://v1.leaphand.com/)** | MuJoCo export (16 DOFs, 16 hinges) | [examples/household_objects](examples/household_objects/README.md) · [leap.json](examples/household_objects/leap.json) |
| **[PSYONIC Ability Hand](https://www.psyonic.io/robots)** | MuJoCo export (6 DOFs, 10 hinges) | [simulated hold gallery](https://clintonenwerem.com/graspit-py/planning.html#generated-grasps) · [export guide](https://clintonenwerem.com/graspit-py/export.html) |
| **[Shadow Hand (right)](https://shadowrobot.com/dexterous-hand-series/)** | MuJoCo export (18 DOFs, 22 hinges) | [shadow_right.json](examples/hand_profiles/shadow_right.json) · [shadow-grasp.json](docs/examples/shadow-grasp.json) |
| **[Inspire Hand (right)](https://en.inspire-robots.com/product-category/the-dexterous-hands/)** | MuJoCo export (6 DOFs, 12 hinges) | [inspire_right.json](examples/hand_profiles/inspire_right.json) · [inspire-grasp.json](docs/examples/inspire-grasp.json) |
| **[Unitree Dex3-1](https://www.unitree.com/Dex3-1/) (L/R)** | MuJoCo export (7 DOFs, 7 hinges) | [examples/unitree_hands](examples/unitree_hands/README.md) · [left](docs/examples/unitree-dex3-1-left-grasp.json) / [right](docs/examples/unitree-dex3-1-right-grasp.json) |
| **[Unitree Dex5-1](https://www.unitree.com/Dex5-1/) (L/R)** | MuJoCo export (20 DOFs, 20 hinges) | [examples/unitree_hands](examples/unitree_hands/README.md) · [unitree-dex5-1-right-grasp.json](docs/examples/unitree-dex5-1-right-grasp.json) |
| **[Unitree Dex2/5](https://www.unitree.com/Dex2-5/) (L/R)** | MuJoCo export (10 DOFs, 10 hinges) | [examples/unitree_hands](examples/unitree_hands/README.md) · [unitree-dex2-5-right-grasp.json](docs/examples/unitree-dex2-5-right-grasp.json) |
| **[Unitree Inspire DFX](https://en.inspire-robots.com/product/rh56dfx/) (L/R)** | MuJoCo export (6 DOFs, 12 hinges) | [examples/unitree_hands](examples/unitree_hands/README.md) · [unitree-inspire-dfx-right-grasp.json](docs/examples/unitree-inspire-dfx-right-grasp.json) |
| **[Unitree BrainCo V2](https://www.brainco-hz.com/docs/revolimb-hand/) (L/R)** | MuJoCo export (6 DOFs, 11 hinges) | [examples/unitree_hands](examples/unitree_hands/README.md) · [unitree-brainco-v2-right-grasp.json](docs/examples/unitree-brainco-v2-right-grasp.json) |

<table>
  <tr>
    <td align="center" width="33%">
      <a href="https://www.realhand.com/"><strong>RealHand L6</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/l6-insertion-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/l6-insertion.png"><img src="docs/figures/l6-insertion.png" alt="RealHand L6 grasping the insertion key in the interactive viewer with contact normals and coordinate frames" height="190"></picture><br>
      <sub>Insertion key · 6 contacts · ε = 0.056</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://v1.leaphand.com/"><strong>LEAP Hand</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/leap-cube-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/leap-cube-grasp.png"><img src="docs/figures/leap-cube-grasp.png" alt="LEAP Hand grasping a 50 mm cube in the interactive viewer with contact normals and coordinate frames" height="190"></picture><br>
      <sub>50 mm cube · 4 contacts · ε = 0.071</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://www.psyonic.io/robots"><strong>PSYONIC Ability Hand</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/ability-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/ability-grasp.png"><img src="docs/figures/ability-grasp.png" alt="PSYONIC Ability Hand grasping a 60 mm sphere in the interactive viewer with contact normals and coordinate frames" height="190"></picture><br>
      <sub>60 mm sphere · 9 contacts · ε = 0.492</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="33%">
      <a href="https://barrett.com/barretthand"><strong>Barrett Hand</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/barrett-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/barrett-grasp.png"><img src="docs/figures/barrett-grasp.png" alt="Native Barrett cube grasp in the viewer with contact normals and palm and object frames" height="190"></picture><br>
      <sub>50 mm cube · 6 contacts · ε = 0.146</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://shadowrobot.com/dexterous-hand-series/"><strong>Shadow Hand</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/shadow-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/shadow-grasp.png"><img src="docs/figures/shadow-grasp.png" alt="Shadow visual meshes at the closed sphere-grasp configuration in the viewer with palm and object frames" height="190"></picture><br>
      <sub>60 mm sphere (visual) · 11 contacts · ε = 0.423</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://en.inspire-robots.com/product-category/the-dexterous-hands/"><strong>Inspire Hand</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/inspire-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/inspire-grasp.png"><img src="docs/figures/inspire-grasp.png" alt="Exported Inspire sphere grasp in the viewer with contact normals and palm and object frames" height="190"></picture><br>
      <sub>60 mm sphere · 7 contacts · ε = 0.539</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="33%">
      <a href="https://www.unitree.com/Dex3-1/"><strong>Unitree Dex3-1 (left)</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/unitree-dex3-1-left-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/unitree-dex3-1-left-grasp.png"><img src="docs/figures/unitree-dex3-1-left-grasp.png" alt="Unitree Dex3-1 left hand visual meshes grasping a 50 mm cube in the interactive viewer" height="190"></picture><br>
      <sub>50 mm cube · 8 contacts · ε = 0.360</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://www.unitree.com/Dex3-1/"><strong>Unitree Dex3-1 (right)</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/unitree-dex3-1-right-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/unitree-dex3-1-right-grasp.png"><img src="docs/figures/unitree-dex3-1-right-grasp.png" alt="Unitree Dex3-1 right hand visual meshes grasping a 60 mm sphere in the interactive viewer" height="190"></picture><br>
      <sub>60 mm sphere · 5 contacts · ε = 0.332</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://www.unitree.com/Dex5-1/"><strong>Unitree Dex5-1 (right)</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/unitree-dex5-1-right-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/unitree-dex5-1-right-grasp.png"><img src="docs/figures/unitree-dex5-1-right-grasp.png" alt="Unitree Dex5-1 right hand visual meshes grasping a 60 mm sphere in the interactive viewer" height="190"></picture><br>
      <sub>60 mm sphere · 11 contacts · ε = 0.519</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="33%">
      <a href="https://www.unitree.com/Dex2-5/"><strong>Unitree Dex2/5 (right)</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/unitree-dex2-5-right-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/unitree-dex2-5-right-grasp.png"><img src="docs/figures/unitree-dex2-5-right-grasp.png" alt="Unitree Dex2/5 right hand visual meshes grasping a 50 × 100 mm cylinder in the interactive viewer" height="190"></picture><br>
      <sub>50 × 100 mm cylinder · 6 contacts · ε = 0.088</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://en.inspire-robots.com/product/rh56dfx/"><strong>Inspire DFX (right)</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/unitree-inspire-dfx-right-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/unitree-inspire-dfx-right-grasp.png"><img src="docs/figures/unitree-inspire-dfx-right-grasp.png" alt="Unitree-mounted Inspire DFX right hand visual meshes grasping a 50 × 100 mm cylinder in the interactive viewer" height="190"></picture><br>
      <sub>50 × 100 mm cylinder · 5 contacts · ε = 0.243</sub>
    </td>
    <td align="center" width="33%">
      <a href="https://www.brainco-hz.com/docs/revolimb-hand/"><strong>BrainCo V2 (right)</strong></a><br>
      <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/unitree-brainco-v2-right-grasp-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/unitree-brainco-v2-right-grasp.png"><img src="docs/figures/unitree-brainco-v2-right-grasp.png" alt="Unitree-mounted BrainCo V2 right hand visual meshes grasping a 60 mm sphere in the interactive viewer" height="190"></picture><br>
      <sub>60 mm sphere · 8 contacts · ε = 0.603</sub>
    </td>
  </tr>
</table>

All panels show planned GraspIt! closures rendered in the interactive viewer with
contact normals and palm and object frames; higher Ferrari–Canny ε indicates
greater worst-direction wrench resistance under each hand/object model's native
force-budget convention. The Shadow, Dex3-1, Dex5-1, Dex2/5, Inspire DFX, and
BrainCo V2 views display visual STL meshes at the closed joint configuration with
contacts and quality computed from collision geometry.

## Installation

The native extension targets Linux. The reference environment uses Ubuntu 24.04
and Python 3.12; the package requires Python 3.10 or later. Docker supplies the
Linux environment, pinned GraspIt! engine, and dependencies for the commands below.

```sh
git clone https://github.com/coenwerem/graspit-py.git
cd graspit-py
docker buildx build --load -f docker/Dockerfile -t graspit-py .
docker run --rm graspit-py python -m graspit_py.planning --help
```

The final command prints the planner usage beginning with:

```text
usage: python -m graspit_py.planning [-h] --robot ROBOT --object OBJECT
```

The [installation guide](https://clintonenwerem.com/graspit-py/INSTALL.html)
covers native builds, optional dependencies, and headless execution.
Python imports use `graspit_py`.

## First Grasp

The image includes the native Barrett hand and a 50 mm cube, for the closure
example below. Xvfb supplies the virtual display
used by GraspIt! during headless execution.

```sh
mkdir -p output
docker run --rm --user "$(id -u):$(id -g)" \
    -v "$PWD/output:/output" graspit-py \
    xvfb-run -a python /src/examples/contact_quality.py \
    --robot /opt/graspit/models/robots/Barrett/Barrett.xml \
    --object /opt/graspit/models/objects/cube.xml \
    --object-position-mm 0 0 100 --out /output/barrett-cube.json
```

The command prints contact and quality measurements and writes
`output/barrett-cube.json`. The [walkthrough](https://clintonenwerem.com/graspit-py/quickstart.html)
explains the output and continues with RealHand L6 model export and planning.

## Grasp Planning

For an existing GraspIt! model, supply the robot XML, object XML, and a JSON
configuration defining the hand axes, approach search, and task loads. Run
from the directory containing those files; the mount and working directory
make them available at `/work` inside the container.

```sh
docker run --rm --user "$(id -u):$(id -g)" \
    -v "$PWD:/work" --workdir /work graspit-py \
    xvfb-run -a python -m graspit_py.planning \
    --robot hand.xml --object object.xml \
    --config problem.json --out candidates.json
```

Each grasp record connects an object-relative palm pose and closed joint
coordinates to nominal contacts and sampled wrench scores. The
[planning guide](https://clintonenwerem.com/graspit-py/planning.html) provides
configuration examples and output fields; the
[theory guide](https://clintonenwerem.com/graspit-py/theory.html) defines the
contact mechanics, coordinate conventions, and uncertainty objectives.

<img src="docs/figures/architecture.png" alt="Workflow from model conversion and approach settings through finger closure and contact-wrench analysis to grasp records for application clients" width="900">

## Interactive Grasp Viewer

Inspect hand articulation, object geometry, contacts, and coordinate frames in
3-D. Candidate selection updates the configuration and its native and recomputed
quality labels together.

Create a viewer from exported hand and object models and saved grasp records:

```bash
python -m graspit_py.viewer output/candidates.json \
  --robot output/hand/l6.xml --object output/object/cube.xml \
  --out output/candidates.html
```

Open the generated HTML in a WebGL2 browser. The
[viewer guide](https://clintonenwerem.com/graspit-py/visualization.html) covers
controls, input formats, coordinate conventions, and the Python API.

## Household Objects and Learning Data

Download the public [Household Grasps dataset](https://huggingface.co/datasets/cenwerem/graspit-py-household)
or browse its `grasps` and `objects` tables in the Hugging Face Dataset Viewer.
The collection is available under CC BY 4.0, with Parquet tables and the complete
NPZ/JSON archives.

The [household-object workflow](examples/household_objects/README.md) preserves
the physical scale of a YCB mesh, samples its surface, generates grasps through
native finger closure, and exports the resulting configurations and quality labels. The example collection contains
**288 static grasp candidates: 24 for each of six objects on Barrett and LEAP**.
The objects are a sugar box, tomato soup can, mustard bottle, tuna fish can,
banana, and apple. Each record retains the named coordinate order,
object-relative hand pose, contacts, and individual pose/friction quality samples.

| Mustard Bottle | Banana | Tomato Soup Can |
| :---: | :---: | :---: |
| <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/household/leap_ycb_mustard_bottle-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/household/leap_ycb_mustard_bottle.png"><img src="docs/figures/household/leap_ycb_mustard_bottle.png" alt="LEAP Hand grasping an upright YCB mustard bottle in the viewer with contact normals and frames" height="240"></picture> | <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/household/leap_ycb_banana-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/household/leap_ycb_banana.png"><img src="docs/figures/household/leap_ycb_banana.png" alt="LEAP Hand grasping a YCB banana mesh in the viewer with contact normals and frames" height="240"></picture> | <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/household/leap_ycb_tomato_soup_can-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/household/leap_ycb_tomato_soup_can.png"><img src="docs/figures/household/leap_ycb_tomato_soup_can.png" alt="LEAP Hand grasping an upright YCB tomato soup can in the viewer with contact normals and frames" height="240"></picture> |
| 27 contacts; native Ferrari–Canny ε = 0.321 | 9 contacts; native Ferrari–Canny ε = 0.118 | 5 contacts; native Ferrari–Canny ε = 0.350 |

The illustrated LEAP grasps were reconstructed in the interactive viewer directly
from the saved candidate configurations, with upright object frames preserved. The
labels quantify static contact quality under the native model.

<p align="center">
  <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/workflow-xarm7-leap-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/workflow-xarm7-leap.png"><img src="docs/figures/workflow-xarm7-leap.png" alt="GraspIt! LEAP mustard-bottle grasp reconstructed on the mounted xArm7–LEAP model in MuJoCo with projected contact rings" width="880"></picture>
</p>

**GraspIt!-to-MuJoCo Workflow (`xArm7–LEAP`).** Exported hand/object geometry
yields the planned mustard-bottle grasp in GraspIt! (left, 27 contacts,
ε = 0.321), which maps directly through the object-relative palm pose and joint
map into the static MuJoCo `xArm7–LEAP` reconstruction (right; open green rings
mark projected GraspIt! contacts).

The [dataset guide](https://clintonenwerem.com/graspit-py/datasets.html) describes
the wrist-pose checks, SI coordinate contract, ragged contact/sample arrays, model hashes, and
NumPy/PyTorch loading. Poses and contact positions use meters; independent hand
coordinates use radians. Archives also retain 2,048 object-surface points,
preshapes, closing-coordinate masks, and separate native and recomputed quality
values. These fields support quality prediction, candidate ranking, and
point-cloud-conditioned grasp generation with caller-defined acceptance criteria.

Download the [LEAP mustard-bottle example](https://clintonenwerem.com/graspit-py/datasets.html#household-object-examples)
to read 24 records with NumPy:

```python
from graspit_py.dataset import load_dataset

data = load_dataset("ycb_mustard_bottle.npz").arrays
poses_m = data["T_object_hand_m"]  # (24, 4, 4)
dofs_rad = data["dofs_rad"]       # (24, 16)
points_m = data["object_pointcloud_m"]  # (2048, 3)
```

Loading requires NumPy and the Python standard library; the native GraspIt!
extension is needed for synthesis. A [PyTorch DataLoader example](examples/household_objects/load_torch.py)
shows tensor batching. Keep training and evaluation object identities disjoint
when measuring generalization to unseen objects. Object meshes remain
user-supplied, and the downloadable example includes source attribution.

## MuJoCo Model Export

<p align="center">
  <picture><source media="(prefers-color-scheme: dark)" srcset="docs/figures/workflow-ur10e-shadow-dark.png"><source media="(prefers-color-scheme: light)" srcset="docs/figures/workflow-ur10e-shadow.png"><img src="docs/figures/workflow-ur10e-shadow.png" alt="End-to-end GraspIt!-to-MuJoCo workflow showing Shadow Hand sphere closure, Python analysis steps, and UR10e–Shadow reconstruction in MuJoCo" width="920"></picture>
</p>

**GraspIt!-to-MuJoCo Workflow (`UR10e–Shadow`).** Model export maps the hand and
60 mm sphere into GraspIt!, where Python synthesis and contact-wrench analysis
produce a 11-contact closure (ε = 0.423) reconstructed in the mounted
`UR10e–Shadow` MuJoCo scene with projected contact rings.

| MuJoCo Source Scene | Exported RealHand L6 in GraspIt! |
| :---: | :---: |
| <img src="docs/figures/export-source-workcell.png" alt="MuJoCo scene with two A7 arms and RealHand L6 hands during bimanual key insertion" height="210"> | <img src="docs/figures/export-grasp-frames.png" alt="GraspIt! export of the right RealHand L6 at the planned insertion-key grasp" height="210"> |

The MuJoCo panel shows a bimanual key-insertion configuration. The GraspIt!
panel shows the exported right hand closed on the key from a second viewpoint.
The [export guide](https://clintonenwerem.com/graspit-py/export.html) explains the
affine joint map, collision representations, configuration reconstruction, and
link-geometry comparisons. The
[grasp viewer](https://clintonenwerem.com/graspit-py/visualization.html)
displays saved candidates, hand geometry, contacts, coordinate frames, and quality
samples in a self-contained interactive HTML file.

## Citation and References

Cite `graspit-py` using [CITATION.cff](CITATION.cff) and record the software
revision used. The [companion paper](https://arxiv.org/abs/2611.29011)
describes the interface, mathematical formulation, and software evaluation.
Cite the corresponding simulator publication for experiments performed in
GraspIt! or MuJoCo.

- Enwerem, C., Baras, J. S., and Belta, C. (2026). [graspit-py: A Python Interface to GraspIt! for Grasp Planning Under Pose and Friction Uncertainty](https://arxiv.org/abs/2611.29011). arXiv:2611.29011.
- Miller, A. T., and Allen, P. K. (2004). [GraspIt! A Versatile Simulator for Robotic Grasping](https://www.cs.columbia.edu/~allen/PAPERS/graspit.final.pdf). *IEEE Robotics & Automation Magazine*, 11(4), 110–122.
- Todorov, E., Erez, T., and Tassa, Y. (2012). [MuJoCo: A Physics Engine for Model-Based Control](https://doi.org/10.1109/IROS.2012.6386109). *IEEE/RSJ International Conference on Intelligent Robots and Systems*, 5026–5033.

See the [full reference list](https://clintonenwerem.com/graspit-py/references.html)
for contact mechanics, grasp quality, and risk-sensitive planning references.
## License

Copyright (C) 2026 Clinton Enwerem. `graspit-py` is licensed under the
[GNU General Public License, version 3 or later](LICENSE), without warranty.
See [COPYRIGHT](COPYRIGHT) for the project notice and the upstream GraspIt!
notice. GraspIt! is also distributed under GPL-3.0-or-later; its bundled
components and model assets retain their own notices. The example dataset
is distributed separately under [CC BY 4.0](https://huggingface.co/datasets/cenwerem/graspit-py-household).

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for development setup, issue reports,
and contribution guidelines.

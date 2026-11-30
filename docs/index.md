# graspit-py

## Overview

**graspit-py** exposes the [GraspIt! simulator](https://graspit-simulator.github.io/)
as a Python library for multifingered grasp synthesis, contact analysis, and
grasp-dataset generation. Researchers can generate grasps, characterize their
contact properties and quality under uncertainty in object pose and friction,
and use the resulting data for numerical analysis, optimization, and learning.

```{container} project-links
[GitHub](https://github.com/coenwerem/graspit-py)
[Paper](https://arxiv.org/abs/2611.29011)
[Dataset](https://huggingface.co/datasets/cenwerem/graspit-py-household)
[Installation](INSTALL.md)
```

## Supported Hands

````{container} hand-gallery hand-gallery-overview
```{figure} figures/l6-insertion.png
:alt: RealHand L6 at the planned grasp on a blue insertion key.

**RealHand L6.** Planned key grasp.
```
```{figure} figures/leap-hold.png
:alt: Four-finger LEAP Hand retaining a blue cube.

**LEAP Hand.** Simulated cube hold.
```
```{figure} figures/ability-hold.png
:alt: PSYONIC Ability Hand holding a blue sphere.

**PSYONIC Ability Hand.** Simulated sphere hold.
```
```{figure} figures/barrett-grasp-preview.png
:target: hands.html#grasps-on-native-and-exported-hands
:alt: Native Barrett hand closed around a cube with six verified contacts.

**Barrett Hand.** Cube grasp.
```
```{figure} figures/shadow-grasp-preview.png
:target: hands.html#grasps-on-native-and-exported-hands
:alt: Shadow Hand visual meshes at the closed sphere-grasp configuration.

**Shadow Hand.** Planned sphere grasp.
```
```{figure} figures/inspire-grasp-preview.png
:target: hands.html#grasps-on-native-and-exported-hands
:alt: Exported Inspire hand grasping a sphere with all five fingers.

**Inspire Hand.** Planned sphere grasp.
```
````

## Generate a Grasp in Python

After [building the Docker image](INSTALL.md#docker-installation), run the
following example from any directory. It closes the bundled Barrett Hand on
a 50 mm cube and computes native GraspIt! Ferrari–Canny quality and object-frame
contacts. The virtual display supports native initialization without an
interactive GraspIt! window.

```bash
docker run --rm graspit-py \
  xvfb-run -a python /src/docs/examples/barrett_quickstart.py
```

```{literalinclude} examples/barrett_quickstart.py
:language: python
:lines: 2-
```

Contact positions use millimeters in the object frame, and normals point into
the object. The [first-grasp walkthrough](quickstart.md) saves the result to
JSON; the [planning guide](planning.md) extends prescribed closure to approach
search with scene constraints and pose/friction sampling.

## From Models to Grasp Data

Python calls set scene and hand state, close fingers, query collisions and
contacts, and compute wrench-space metrics. `ContactPlanner` searches approach
commands and ranks closures by Ferrari–Canny quality or task-wrench capacity.
MuJoCo export produces GraspIt! hand and object models and preserves the joint
map used to reconstruct planned hand configurations in the source MuJoCo scene.
See {ref}`Miller and Allen <ref-miller-allen>` for the simulator's design.

Each grasp record associates an object-relative palm pose and independent joint
coordinates after closure with contacts and sampled quality scores. Dataset
tools serialize these fields, coordinate names, and object point clouds to
versioned NPZ/JSON exports.

```{figure} figures/architecture.png
:alt: Workflow from model conversion and approach settings through finger closure and contact-wrench analysis to grasp records for application clients.
:target: _images/architecture.png

Model conversion supplies geometry and the joint map. Finger closure provides contacts, and numerical analysis supplies wrench-quality samples. A grasp record connects the command to its nominal contacts and scores. Select the figure for a full-size view.
```

Start with [Installation](INSTALL.md) and the [first-grasp walkthrough](quickstart.md).
The [planning guide](planning.md), [export guide](export.md), and
[dataset guide](datasets.md) cover the configuration, model, and data workflows
shown above. Consult the [API reference](api.md) for scene, hand, contact, and
geometry operations, and the [theory guide](theory.md) for their mathematical
definitions.

The [source repository](https://github.com/coenwerem/graspit-py) contains the
code and examples. The [companion paper on arXiv](https://arxiv.org/abs/2611.29011)
describes the interface and its evaluation. See [Citation and References](references.md)
for the paper citation and software metadata.

## Inspect Grasps Interactively

The [grasp viewer](visualization.md) opens saved candidates in an interactive
3-D scene, with hand geometry, contacts, coordinate frames, and quality samples.
Candidate selection and sorting retain the association between each grasp and
its native and recomputed scores. The output is one HTML file, which opens in
a browser without a server or native GraspIt! installation.

After the [L6 walkthrough](quickstart.md), write a viewer from its saved models
and candidates:

```bash
python -m graspit_py.viewer output/candidates.json \
  --robot output/hand/l6.xml --object output/object/cube.xml \
  --out output/candidates.html
```

```{figure} figures/grasp-viewer-leap.gif
:target: _images/grasp-viewer-leap.gif
:width: 960px
:align: center
:alt: Animated LEAP grasp viewer showing camera rotation, zoom, contact-normal controls, candidate selection, and the corresponding quality labels.

**LEAP Grasp Inspection.** Camera rotation and zoom reveal the saved contact geometry, while candidate selection updates the hand configuration and quality panels. The demonstration uses the public 24-candidate mustard-bottle example and the OFF meshes used for contact computation.
```

The [viewer guide](visualization.md) also covers NPZ/JSON archives, controls,
frame conventions, and supported hand geometry.

## MuJoCo Model Export

The exporter converts a compiled MuJoCo hand and object into GraspIt! models,
preserving hand articulation, affine joint couplings, and individual collision
components. The joint map and object-relative palm pose support reconstruction
of the planned configuration in the MuJoCo source scene.

```{figure} figures/export-correspondence.png
:target: _images/export-correspondence.png
:alt: MuJoCo hand geometry above its corresponding GraspIt! export for RealHand L6, LEAP, and Ability, with palm frames and finger labels.

**Source and Exported Hand Models.** Top: MuJoCo. Bottom: GraspIt!. Palm frames and finger labels identify corresponding links for three hand models.
```

```{figure} figures/export-source-workcell.png
:target: _images/export-source-workcell.png
:width: 480px
:align: center
:alt: MuJoCo bimanual scene with the RealHand L6 grasping the insertion key.

**MuJoCo Source Scene.** Arm, hand, object, and fixture geometry for key insertion.
```

[Model Export](export.md) gives the Python entry point, joint-map equations,
geometry conventions, and link-by-link correspondence measurements.

## Household Objects and Learning Data

The public [Household Grasps dataset](https://huggingface.co/datasets/cenwerem/graspit-py-household)
provides the full collection as browsable Parquet tables and downloadable
NPZ/JSON archives under CC BY 4.0. Its Dataset Viewer includes grasp-level and
object-level configurations.

The [household-object workflow](https://github.com/coenwerem/graspit-py/tree/main/examples/household_objects)
generates static grasp candidates on metric YCB meshes and exports their
configurations, contacts, and quality samples. The example collection contains
**288 candidates across six objects using Barrett and LEAP hands**: a sugar box,
tomato soup can, mustard bottle, tuna fish can, banana, and apple.
The subcaptions report contact count and native GraspIt! Ferrari–Canny quality
$\varepsilon_{\mathrm{GI}}$.

````{container} hand-gallery hand-gallery-overview
```{figure} figures/household/leap_ycb_mustard_bottle.png
:target: datasets.html#household-object-examples
:alt: LEAP Hand closed around the YCB mustard bottle, with green contact markers.

**Mustard Bottle.** 27 contacts; $\varepsilon_{\mathrm{GI}}=0.321$.
```
```{figure} figures/household/leap_ycb_banana.png
:target: datasets.html#household-object-examples
:alt: LEAP fingers closed around the curved YCB banana mesh.

**Banana.** 9 contacts; $\varepsilon_{\mathrm{GI}}=0.118$.
```
```{figure} figures/household/leap_ycb_tomato_soup_can.png
:target: datasets.html#household-object-examples
:alt: LEAP Hand grasping the YCB tomato soup can mesh.

**Tomato Soup Can.** 5 contacts; $\varepsilon_{\mathrm{GI}}=0.350$.
```
````

Each NPZ/JSON archive associates named hand coordinates and object-relative
poses with contacts, 2,048 object-surface points, and individual pose/friction
quality samples. Positions use meters, and hand coordinates use radians.
Native and recomputed quality values remain distinct. These static records
support quality prediction, candidate ranking, and point-cloud-conditioned
grasp-generation studies with explicit geometric acceptance criteria.

The [dataset guide](datasets.md) includes a downloadable LEAP mustard-bottle
example and NumPy/PyTorch loading instructions. Reading the arrays requires
NumPy and the Python standard library; new closures require native GraspIt!.
The illustrated grasps were closed again from their saved commands before
rendering. Their wrist poses satisfy ZArm–LEAP joint-limit and collision checks,
and the object-up direction is preserved. See [Arm-Feasible Wrist Poses](datasets.md#arm-feasible-wrist-poses)
for the arm scene and verification scope.

```{toctree}
:hidden:
:maxdepth: 2

INSTALL
quickstart
theory
export
planning
hands
datasets
api
visualization
references
license
```

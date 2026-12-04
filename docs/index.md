# graspit-py

A Python interface to [GraspIt!](https://graspit-simulator.github.io/) for grasp synthesis, contact analysis, and interactive visualization.

```{raw} html
<div class="doc-quick-links" role="navigation" aria-label="Project links">
  <a class="doc-link-btn" href="https://github.com/coenwerem/graspit-py">
    <svg viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path fill-rule="evenodd" d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64-.18 1.32-.27 2-.27.68 0 1.36.09 2 .27 1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2 0 .21.15.46.55.38A8.013 8.013 0 0 0 16 8c0-4.42-3.58-8-8-8z"/></svg>
    GitHub Repository
  </a>
  <a class="doc-link-btn" href="https://arxiv.org/abs/2611.29011">
    <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8z"/><polyline points="14 2 14 8 20 8"/><line x1="8" y1="13" x2="16" y2="13"/><line x1="8" y1="17" x2="14" y2="17"/></svg>
    Paper (arXiv:2611.29011)
  </a>
  <a class="doc-link-btn" href="https://huggingface.co/datasets/cenwerem/graspit-py-household">
    <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><ellipse cx="12" cy="5" rx="9" ry="3"/><path d="M21 12c0 1.66-4 3-9 3s-9-1.34-9-3"/><path d="M3 5v14c0 1.66 4 3 9 3s9-1.34 9-3V5"/></svg>
    Household Dataset
  </a>
</div>
```

(inspect-grasps-interactively)=
## Demos

Click any demonstration to enlarge it with playback controls.

```{raw} html
<div class="viewer-demo-grid">
  <figure class="viewer-demo-card">
    <button type="button" class="viewer-demo-trigger"
      data-video-src="_static/viewer/grasp-viewer-leap.mp4"
      data-video-src-dark="_static/viewer/grasp-viewer-leap-dark.mp4"
      data-poster="_static/viewer/grasp-viewer-leap.png"
      data-poster-dark="_static/viewer/grasp-viewer-leap-dark.png"
      data-title="LEAP Hand · Mustard Bottle"
      data-caption="Orbit and zoom around the hand, inspect contact normals, and select candidates to compare their poses and quality scores.">
      <video autoplay loop muted playsinline preload="metadata" poster="_static/viewer/grasp-viewer-leap.png" width="1280" height="800" aria-label="LEAP Hand grasping a mustard bottle: camera controls, contacts, and candidate selection.">
        <source src="_static/viewer/grasp-viewer-leap.mp4" type="video/mp4">
      </video>
      <span class="viewer-demo-badge">Click to enlarge</span>
    </button>
    <figcaption><strong>LEAP Hand · Mustard Bottle.</strong> Orbit, zoom, inspect contact normals, and switch candidates.</figcaption>
  </figure>

  <figure class="viewer-demo-card">
    <button type="button" class="viewer-demo-trigger"
      data-video-src="_static/viewer/grasp-viewer-shadow-bunny.mp4"
      data-video-src-dark="_static/viewer/grasp-viewer-shadow-bunny-dark.mp4"
      data-poster="_static/viewer/grasp-viewer-shadow-bunny.png"
      data-poster-dark="_static/viewer/grasp-viewer-shadow-bunny-dark.png"
      data-title="Shadow Hand · Stanford Bunny"
      data-caption="11 contacts across all five fingertips, native GraspIt! Ferrari–Canny quality 0.197; Stanford Bunny mesh normalized to 110 mm height.">
      <video autoplay loop muted playsinline preload="metadata" poster="_static/viewer/grasp-viewer-shadow-bunny.png" width="1280" height="800" aria-label="Shadow Hand grasping the Stanford Bunny: camera controls, finger contacts, and candidate selection.">
        <source src="_static/viewer/grasp-viewer-shadow-bunny.mp4" type="video/mp4">
      </video>
      <span class="viewer-demo-badge">Click to enlarge</span>
    </button>
    <figcaption><strong>Shadow Hand · Stanford Bunny.</strong> 11 contacts across five fingertips; native Ferrari–Canny quality 0.197.</figcaption>
  </figure>

  <figure class="viewer-demo-card">
    <button type="button" class="viewer-demo-trigger"
      data-video-src="_static/viewer/grasp-viewer-unitree-dex3-1.mp4"
      data-video-src-dark="_static/viewer/grasp-viewer-unitree-dex3-1-dark.mp4"
      data-poster="_static/viewer/grasp-viewer-unitree-dex3-1.png"
      data-poster-dark="_static/viewer/grasp-viewer-unitree-dex3-1-dark.png"
      data-title="Unitree Dex3-1 · Cylinder (50 mm × 100 mm)"
      data-caption="11 contacts on a 50 mm × 100 mm cylinder, native GraspIt! Ferrari–Canny quality 0.273; viewer displays detailed visual meshes over the planned collision configuration.">
      <video autoplay loop muted playsinline preload="metadata" poster="_static/viewer/grasp-viewer-unitree-dex3-1.png" width="1280" height="800" aria-label="Unitree Dex3-1 three-finger hand grasping a cylinder: camera controls, translucent object toggle, and candidate selection.">
        <source src="_static/viewer/grasp-viewer-unitree-dex3-1.mp4" type="video/mp4">
      </video>
      <span class="viewer-demo-badge">Click to enlarge</span>
    </button>
    <figcaption><strong>Unitree Dex3-1 · Cylinder.</strong> 11 contacts (50 mm × 100 mm cylinder); native Ferrari–Canny quality 0.273.</figcaption>
  </figure>

  <figure class="viewer-demo-card">
    <button type="button" class="viewer-demo-trigger"
      data-video-src="_static/viewer/grasp-viewer-unitree-dex5-1.mp4"
      data-video-src-dark="_static/viewer/grasp-viewer-unitree-dex5-1-dark.mp4"
      data-poster="_static/viewer/grasp-viewer-unitree-dex5-1.png"
      data-poster-dark="_static/viewer/grasp-viewer-unitree-dex5-1-dark.png"
      data-title="Unitree Dex5-1 · Sphere (60 mm)"
      data-caption="11 contacts on a 60 mm sphere and native GraspIt! Ferrari–Canny quality 0.519 across the five-finger source mesh model.">
      <video autoplay loop muted playsinline preload="metadata" poster="_static/viewer/grasp-viewer-unitree-dex5-1.png" width="1280" height="800" aria-label="Unitree Dex5-1 five-finger hand grasping a sphere: camera controls, translucent object toggle, and candidate selection.">
        <source src="_static/viewer/grasp-viewer-unitree-dex5-1.mp4" type="video/mp4">
      </video>
      <span class="viewer-demo-badge">Click to enlarge</span>
    </button>
    <figcaption><strong>Unitree Dex5-1 · Sphere.</strong> 11 contacts (60 mm sphere); native Ferrari–Canny quality 0.519.</figcaption>
  </figure>
</div>
```

[Viewer Usage and Controls](visualization.md)

## Overview

**graspit-py** exposes the [GraspIt! simulator](https://graspit-simulator.github.io/)
as a Python library for multifingered grasp synthesis, contact analysis, and
grasp-dataset generation. Researchers can generate grasps, characterize their
contact properties and quality under uncertainty in object pose and friction,
and use the resulting data for numerical analysis, optimization, and learning.

## Supported Hands

````{container} hand-gallery hand-gallery-overview
```{figure} figures/l6-insertion.png
:alt: RealHand L6 grasping the insertion key in the interactive viewer with contact normals and coordinate frames.
:figclass: only-light

**[RealHand L6](https://www.realhand.com/).** Planned key grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.056$).
```
```{figure} figures/l6-insertion-dark.png
:alt: RealHand L6 grasping the insertion key in the interactive viewer with contact normals and coordinate frames.
:figclass: only-dark

**[RealHand L6](https://www.realhand.com/).** Planned key grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.056$).
```
```{figure} figures/leap-cube-grasp.png
:alt: LEAP Hand grasping a 50 mm cube in the interactive viewer with contact normals and coordinate frames.
:figclass: only-light

**[LEAP Hand](https://v1.leaphand.com/).** Planned cube grasp (4 contacts; $\varepsilon_{\mathrm{GI}}=0.071$).
```
```{figure} figures/leap-cube-grasp-dark.png
:alt: LEAP Hand grasping a 50 mm cube in the interactive viewer with contact normals and coordinate frames.
:figclass: only-dark

**[LEAP Hand](https://v1.leaphand.com/).** Planned cube grasp (4 contacts; $\varepsilon_{\mathrm{GI}}=0.071$).
```
```{figure} figures/ability-grasp.png
:alt: PSYONIC Ability Hand grasping a 60 mm sphere in the interactive viewer with contact normals and coordinate frames.
:figclass: only-light

**[PSYONIC Ability Hand](https://www.psyonic.io/robots).** Planned sphere grasp (9 contacts; $\varepsilon_{\mathrm{GI}}=0.492$).
```
```{figure} figures/ability-grasp-dark.png
:alt: PSYONIC Ability Hand grasping a 60 mm sphere in the interactive viewer with contact normals and coordinate frames.
:figclass: only-dark

**[PSYONIC Ability Hand](https://www.psyonic.io/robots).** Planned sphere grasp (9 contacts; $\varepsilon_{\mathrm{GI}}=0.492$).
```
```{figure} figures/barrett-grasp.png
:alt: Native Barrett cube grasp in the interactive viewer with contact normals and palm and object frames.
:figclass: only-light
:target: hands.html#grasps-on-native-and-exported-hands

**[Barrett Hand](https://barrett.com/barretthand).** Cube grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.146$).
```
```{figure} figures/barrett-grasp-dark.png
:alt: Native Barrett cube grasp in the interactive viewer with contact normals and palm and object frames.
:figclass: only-dark
:target: hands.html#grasps-on-native-and-exported-hands

**[Barrett Hand](https://barrett.com/barretthand).** Cube grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.146$).
```
```{figure} figures/shadow-grasp.png
:alt: Shadow visual meshes at the closed sphere-grasp configuration in the interactive viewer, with palm and object frames.
:figclass: only-light
:target: hands.html#grasps-on-native-and-exported-hands

**[Shadow Hand](https://shadowrobot.com/dexterous-hand-series/).** Planned sphere grasp (11 contacts; $\varepsilon_{\mathrm{GI}}=0.423$).
```
```{figure} figures/shadow-grasp-dark.png
:alt: Shadow visual meshes at the closed sphere-grasp configuration in the interactive viewer, with palm and object frames.
:figclass: only-dark
:target: hands.html#grasps-on-native-and-exported-hands

**[Shadow Hand](https://shadowrobot.com/dexterous-hand-series/).** Planned sphere grasp (11 contacts; $\varepsilon_{\mathrm{GI}}=0.423$).
```
```{figure} figures/inspire-grasp.png
:alt: Exported Inspire sphere grasp in the interactive viewer with contact normals and palm and object frames.
:figclass: only-light
:target: hands.html#grasps-on-native-and-exported-hands

**[Inspire Hand](https://en.inspire-robots.com/product-category/the-dexterous-hands/).** Planned sphere grasp (7 contacts; $\varepsilon_{\mathrm{GI}}=0.539$).
```
```{figure} figures/inspire-grasp-dark.png
:alt: Exported Inspire sphere grasp in the interactive viewer with contact normals and palm and object frames.
:figclass: only-dark
:target: hands.html#grasps-on-native-and-exported-hands

**[Inspire Hand](https://en.inspire-robots.com/product-category/the-dexterous-hands/).** Planned sphere grasp (7 contacts; $\varepsilon_{\mathrm{GI}}=0.539$).
```
````

## Generate a Grasp in Python

After [building the Docker image](INSTALL.md#docker-installation), run the
following example from any directory. It closes the bundled Barrett Hand on
a 50 mm cube and computes native GraspIt! Ferrari–Canny quality and object-frame
contacts. Xvfb supplies the display required by native GraspIt! initialization.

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

```{figure} figures/workflow-ur10e-shadow.png
:alt: GraspIt!-to-MuJoCo workflow for Shadow Hand on a 60 mm sphere reconstructed on UR10e–Shadow in MuJoCo.
:figclass: only-light
:target: _images/workflow-ur10e-shadow.png

**GraspIt!-to-MuJoCo Workflow (`UR10e–Shadow`).** Hand/object export, Python planning and contact-wrench analysis, and static MuJoCo reconstruction with projected GraspIt! contacts.
```
```{figure} figures/workflow-ur10e-shadow-dark.png
:alt: GraspIt!-to-MuJoCo workflow for Shadow Hand on a 60 mm sphere reconstructed on UR10e–Shadow in MuJoCo.
:figclass: only-dark
:target: _images/workflow-ur10e-shadow-dark.png

**GraspIt!-to-MuJoCo Workflow (`UR10e–Shadow`).** Hand/object export, Python planning and contact-wrench analysis, and static MuJoCo reconstruction with projected GraspIt! contacts.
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
:alt: LEAP Hand closed around the YCB mustard bottle in the interactive viewer, with contact normals and frames.
:figclass: only-light
:target: datasets.html#household-object-examples

**Mustard Bottle.** 27 contacts; $\varepsilon_{\mathrm{GI}}=0.321$.
```
```{figure} figures/household/leap_ycb_mustard_bottle-dark.png
:alt: LEAP Hand closed around the YCB mustard bottle in the interactive viewer, with contact normals and frames.
:figclass: only-dark
:target: datasets.html#household-object-examples

**Mustard Bottle.** 27 contacts; $\varepsilon_{\mathrm{GI}}=0.321$.
```
```{figure} figures/household/leap_ycb_banana.png
:alt: LEAP Hand closed around the curved YCB banana mesh in the interactive viewer.
:figclass: only-light
:target: datasets.html#household-object-examples

**Banana.** 9 contacts; $\varepsilon_{\mathrm{GI}}=0.118$.
```
```{figure} figures/household/leap_ycb_banana-dark.png
:alt: LEAP Hand closed around the curved YCB banana mesh in the interactive viewer.
:figclass: only-dark
:target: datasets.html#household-object-examples

**Banana.** 9 contacts; $\varepsilon_{\mathrm{GI}}=0.118$.
```
```{figure} figures/household/leap_ycb_tomato_soup_can.png
:alt: LEAP Hand grasping the YCB tomato soup can mesh in the interactive viewer.
:figclass: only-light
:target: datasets.html#household-object-examples

**Tomato Soup Can.** 5 contacts; $\varepsilon_{\mathrm{GI}}=0.350$.
```
```{figure} figures/household/leap_ycb_tomato_soup_can-dark.png
:alt: LEAP Hand grasping the YCB tomato soup can mesh in the interactive viewer.
:figclass: only-dark
:target: datasets.html#household-object-examples

**Tomato Soup Can.** 5 contacts; $\varepsilon_{\mathrm{GI}}=0.350$.
```
````

```{figure} figures/workflow-xarm7-leap.png
:alt: GraspIt! LEAP mustard-bottle grasp reconstructed on the mounted xArm7–LEAP model in MuJoCo.
:figclass: only-light
:target: _images/workflow-xarm7-leap.png

**GraspIt!-to-MuJoCo Workflow (`xArm7–LEAP`).** Static MuJoCo reconstruction of the saved mustard-bottle grasp (`27` contacts, $\varepsilon_{\mathrm{GI}}=0.321$) with projected contact rings.
```
```{figure} figures/workflow-xarm7-leap-dark.png
:alt: GraspIt! LEAP mustard-bottle grasp reconstructed on the mounted xArm7–LEAP model in MuJoCo.
:figclass: only-dark
:target: _images/workflow-xarm7-leap-dark.png

**GraspIt!-to-MuJoCo Workflow (`xArm7–LEAP`).** Static MuJoCo reconstruction of the saved mustard-bottle grasp (`27` contacts, $\varepsilon_{\mathrm{GI}}=0.321$) with projected contact rings.
```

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
rendering. The mustard-bottle configuration also maps cleanly onto the mounted `xArm7–LEAP` model in MuJoCo, and saved wrist poses pass arm joint-limit and collision checks,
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
visualization
hands
datasets
api
references
license
```

```{toctree}
:hidden:
:caption: Project Links

GitHub Repository <https://github.com/coenwerem/graspit-py>
Paper (arXiv:2611.29011) <https://arxiv.org/abs/2611.29011>
Household Dataset <https://huggingface.co/datasets/cenwerem/graspit-py-household>
```

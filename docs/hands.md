# Supported Hands

The wrapper accepts native GraspIt! robot XML and exports compatible
MuJoCo palm-and-finger models to the same interface. Model support is
specified by the kinematic representation and evaluated operations.
A native model supplies its own joint transmission and closure behavior.
An exported model supplies serial hinge chains, collision geometry, and
an affine map from independent coordinates to source hinges. The
[theory guide](theory.md) defines the map and coordinate conventions;
the [export guide](export.md) describes source triangles and compiled
collision hulls.

## Model Coverage

| Hand | Model Interface | Geometry Coverage | Evaluated Operation |
|---|---|---|---|
| [RealHand L6](https://www.realhand.com/), right | MuJoCo export; 6 independent coordinates, 11 hinges | 49 configurations per mode, 12 links | Planned key grasp and bimanual A7–L6 insertion |
| [LEAP Hand](https://v1.leaphand.com/) | MuJoCo export; 16 independent coordinates, 16 hinges | 4 configurations per mode, 17 links | Planned cube grasp and ZArm–LEAP lift-and-hold |
| [PSYONIC Ability Hand](https://www.psyonic.io/robots) | MuJoCo export; 6 independent coordinates, 10 hinges | 12 configurations per mode, 11 links | Planned sphere grasp and Franka–Ability lift-and-hold |
| [Barrett](https://barrett.com/barretthand) | Upstream native GraspIt! XML; 4 coordinates, 9 links | Native pose and contact queries | Cube closure, object-frame contacts, and wrench metrics |
| [Shadow Hand](https://shadowrobot.com/dexterous-hand-series/), right palm | MuJoCo export; 18 independent coordinates, 22 hinges | 5 configurations per mode, 23 links | Sphere closure, contacts, quality, and link-geometry queries |
| [Inspire Hand](https://en.inspire-robots.com/product-category/the-dexterous-hands/), right | MuJoCo export; 6 independent coordinates, 12 hinges | 5 configurations per mode, 13 links | Sphere closure, contacts, quality, and affine coupling |
| [Unitree Dex3-1](https://www.unitree.com/Dex3-1/), left and right | MuJoCo export; 7 independent coordinates, 7 hinges | 12 configurations per mode, 8 links | Cube, cylinder, and sphere planning, contacts, quality, and fresh replay |
| [Unitree Dex5-1](https://www.unitree.com/Dex5-1/), left and right | MuJoCo export; 20 independent coordinates, 20 hinges | 12 configurations per mode, 21 links | Cube, cylinder, and sphere planning, contacts, quality, and fresh replay |
| [Unitree Dex2/5](https://www.unitree.com/Dex2-5/), left and right | MuJoCo export; 10 independent coordinates, 10 hinges | 12 configurations per mode, 11 links | Cube, cylinder, and sphere planning, contacts, quality, and fresh replay |
| [Inspire DFX](https://en.inspire-robots.com/product/rh56dfx/) (Unitree mount), left and right | MuJoCo export; 6 independent coordinates, 12 hinges | 12 configurations per mode, 13 links | Cube, cylinder, and sphere planning, contacts, affine coupling, and replay |
| [BrainCo V2](https://www.brainco-hz.com/docs/revolimb-hand/) (Unitree mount), left and right | MuJoCo export; 6 independent coordinates, 11 hinges | 12 configurations per mode, 12 links | Cube, cylinder, and sphere planning, contacts, affine coupling, and replay |

The export comparisons evaluated both `source` and `convex_hull` modes
at the stated configurations. The [planning gallery](planning.md)
presents the planned and executed L6, LEAP, and Ability configurations.

## Grasps on Native and Exported Hands

The matrix below illustrates planned GraspIt! closures rendered in the
interactive viewer using the native model for Barrett and MuJoCo export
profiles for RealHand L6, LEAP, PSYONIC Ability, Shadow, and Inspire
(insertion key for L6; 50 mm cube for LEAP and Barrett; 60 mm sphere for
Ability, Shadow, and Inspire). Orange markers and arrows show recorded
object-frame contacts and inward normals alongside palm and object
coordinate frames. The Shadow view uses URDF visual meshes at the closed
joint configuration; its contact positions and quality were computed with
collision geometry. Select any image to view it at full size, or follow a
hand name to its product page.

````{container} hand-gallery hand-detail-gallery
```{figure} figures/l6-insertion.png
:alt: RealHand L6 grasping the insertion key in the interactive viewer with contact normals and coordinate frames.
:figclass: only-light
:target: _images/l6-insertion.png

[RealHand L6](https://www.realhand.com/) insertion-key grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.056$).
```
```{figure} figures/l6-insertion-dark.png
:alt: RealHand L6 grasping the insertion key in the interactive viewer with contact normals and coordinate frames.
:figclass: only-dark
:target: _images/l6-insertion-dark.png

[RealHand L6](https://www.realhand.com/) insertion-key grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.056$).
```
```{figure} figures/leap-cube-grasp.png
:alt: LEAP Hand grasping a 50 mm cube in the interactive viewer with contact normals and coordinate frames.
:figclass: only-light
:target: _images/leap-cube-grasp.png

[LEAP Hand](https://v1.leaphand.com/) cube grasp (4 contacts; $\varepsilon_{\mathrm{GI}}=0.071$).
```
```{figure} figures/leap-cube-grasp-dark.png
:alt: LEAP Hand grasping a 50 mm cube in the interactive viewer with contact normals and coordinate frames.
:figclass: only-dark
:target: _images/leap-cube-grasp-dark.png

[LEAP Hand](https://v1.leaphand.com/) cube grasp (4 contacts; $\varepsilon_{\mathrm{GI}}=0.071$).
```
```{figure} figures/ability-grasp.png
:alt: PSYONIC Ability Hand grasping a 60 mm sphere in the interactive viewer with contact normals and coordinate frames.
:figclass: only-light
:target: _images/ability-grasp.png

[PSYONIC Ability Hand](https://www.psyonic.io/robots) sphere grasp (9 contacts; $\varepsilon_{\mathrm{GI}}=0.492$).
```
```{figure} figures/ability-grasp-dark.png
:alt: PSYONIC Ability Hand grasping a 60 mm sphere in the interactive viewer with contact normals and coordinate frames.
:figclass: only-dark
:target: _images/ability-grasp-dark.png

[PSYONIC Ability Hand](https://www.psyonic.io/robots) sphere grasp (9 contacts; $\varepsilon_{\mathrm{GI}}=0.492$).
```
```{figure} figures/barrett-grasp.png
:alt: Barrett grasp on a cube in the interactive viewer with palm and object frames and contact normals.
:figclass: only-light
:target: _images/barrett-grasp.png

Native [Barrett Hand](https://barrett.com/barretthand) cube grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.146$).
```
```{figure} figures/barrett-grasp-dark.png
:alt: Barrett grasp on a cube in the interactive viewer with palm and object frames and contact normals.
:figclass: only-dark
:target: _images/barrett-grasp-dark.png

Native [Barrett Hand](https://barrett.com/barretthand) cube grasp (6 contacts; $\varepsilon_{\mathrm{GI}}=0.146$).
```
```{figure} figures/shadow-grasp.png
:alt: Shadow visual meshes closed around a sphere in the interactive viewer with palm and object frames.
:figclass: only-light
:target: _images/shadow-grasp.png

[Shadow Hand](https://shadowrobot.com/dexterous-hand-series/) sphere grasp with visual meshes (11 contacts; $\varepsilon_{\mathrm{GI}}=0.423$).
```
```{figure} figures/shadow-grasp-dark.png
:alt: Shadow visual meshes closed around a sphere in the interactive viewer with palm and object frames.
:figclass: only-dark
:target: _images/shadow-grasp-dark.png

[Shadow Hand](https://shadowrobot.com/dexterous-hand-series/) sphere grasp with visual meshes (11 contacts; $\varepsilon_{\mathrm{GI}}=0.423$).
```
```{figure} figures/inspire-grasp.png
:alt: Exported Inspire grasp on a sphere in the interactive viewer with coordinate frames and contact normals.
:figclass: only-light
:target: _images/inspire-grasp.png

Exported [Inspire Hand](https://en.inspire-robots.com/product-category/the-dexterous-hands/) sphere grasp (7 contacts; $\varepsilon_{\mathrm{GI}}=0.539$).
```
```{figure} figures/inspire-grasp-dark.png
:alt: Exported Inspire grasp on a sphere in the interactive viewer with coordinate frames and contact normals.
:figclass: only-dark
:target: _images/inspire-grasp-dark.png

Exported [Inspire Hand](https://en.inspire-robots.com/product-category/the-dexterous-hands/) sphere grasp (7 contacts; $\varepsilon_{\mathrm{GI}}=0.539$).
```
````

| Hand | Object Contacts | Contacting Finger Chains | Native Ferrari–Canny Quality |
|---|---:|---:|---:|
| Barrett | 6 | 3 | 0.146 |
| Shadow | 11 | 5 | 0.423 |
| Inspire | 7 | 5 | 0.539 |

These scores describe normalized wrench resistance under GraspIt!'s
native wrench-budget convention for each hand/object model. Higher
values indicate greater worst-direction resistance under this convention.
Comparisons require a common object, friction coefficient, moment
scale, and force-budget convention.

The [Barrett](examples/barrett-grasp.json),
[Shadow](examples/shadow-grasp.json), and
[Inspire](examples/inspire-grasp.json) records contain object-frame
contact positions and inward normals, the object-relative palm pose,
independent coordinates, and source asset hashes. They connect each
illustrated configuration to its closure and numerical score.

The Shadow profile covers the palm and fingers; the two wrist joints
remain outside the exported subtree. Its four distal pairs use an
explicit equal-angle planning approximation, $q_{J1}=q_{J2}$. The
[manufacturer's model repository](https://github.com/shadow-robot/sr_common)
provides the broader hardware description. Contact-dependent tendon
motion requires its own closure model; this affine profile specifies
a kinematic planning model. The Inspire profile preserves six URDF
mimic relations, including
$q_{\mathrm{intermediate}}=1.06399q_{\mathrm{proximal}}-0.04545$ rad
for each non-thumb finger.

The [GraspIt! Barrett assets](https://github.com/graspit-simulator/graspit/tree/master/models/robots/Barrett)
and [Inspire model collection](https://github.com/dexsuite/dex-urdf/tree/main/robots/hands/inspire_hand)
provide model-source entry points. The evaluated Inspire source is the
right-hand dex-urdf model at revision `f5e7132`, distributed under its
MIT asset license. The evaluated Shadow source derives from the assets
in [XRoboToolkit's hand example](https://github.com/RealHand-Robotics/XRoboToolkit_Realhand_Dexterous_Hand_Example),
with the equal-angle planning couplings stated above; its retained
asset notices include Apache-2.0 and BSD-3-Clause. The
[validation record](validation/hand-support.json) identifies exact
source files by SHA-256. Obtain model assets from the source repositories and retain their license notices.

## Use the Native Barrett Model

The Docker image includes the upstream GraspIt! model collection. From
the wrapper repository, this command closes Barrett on the supplied
50 mm cube and records contacts, coordinates, and quality. The cube
center is expressed in the hand frame in millimeters. The evaluated
configuration returned six contacts and positive Ferrari–Canny quality.

```bash
mkdir -p output
docker run --rm --user "$(id -u):$(id -g)" \
  -v "$PWD/output:/output" graspit-py \
  xvfb-run -a python /src/examples/contact_quality.py \
  --robot /opt/graspit/models/robots/Barrett/Barrett.xml \
  --object /opt/graspit/models/objects/cube.xml \
  --object-position-mm 0 0 100 --out /output/barrett-cube.json
```

## Prepare Shadow and Inspire Models

Reusable profiles in `examples/hand_profiles/` declare the palm root,
expected independent-coordinate and hinge counts, preshape joints,
and affine couplings. The preparation example resolves collision
mesh paths and converts URDF mimics into MJCF joint equalities. For
$q_f=b+a q_d$, MuJoCo's displacement-coordinate coefficients are
$c_0=b-q_f^0+a q_d^0$ and $c_1=a$, where the superscript denotes a
reference coordinate. This preserves the absolute URDF offset when
reference coordinates are nonzero.

Place a source URDF and its meshes under `input/`. Replace the filename
below with your local model. For Shadow, use `shadow_right.json` and
a right-hand URDF with the named `rh_*` joints. Its profile makes the
four planning couplings explicit and rejects conflicting source values.
The Inspire profile retains the source's six affine mimics.

```bash
.venv/bin/python examples/prepare_urdf_hand.py input/inspire_hand_right.urdf \
  output/inspire --profile examples/hand_profiles/inspire_right.json \
  --geometry-only

xvfb-run -a .venv/bin/python examples/export_hand_profile.py \
  output/inspire/scene.xml examples/hand_profiles/inspire_right.json \
  output/inspire-export --mesh-collision convex_hull --check
```

Install `trimesh` and `yourdfpy` in the native virtual environment for
these URDF helpers. Preparation and export use the `urdf` and `mjcf` extras from
[Installation](INSTALL.md). Native GraspIt! is needed for `--check`.
Preparation writes `prepared.urdf`, `scene.xml`, and `preparation.json`.
The scene references source meshes, which must remain available.
Resolve a `package://name/path` mesh URI with
`--package-root name=/absolute/package/root`. A Docker invocation
mounts the source directory read-only and the output directory writable.

Use `--geometry-only` for geometry-based GraspIt! planning: it removes
source inertial elements so MuJoCo derives inertias from collision
geometry during compilation. Omit it to retain input inertial elements.
Both modes remove visual elements. Actuator definitions, calibrated
physical parameters, and the execution controller belong to the source
execution model.

## Write a Profile for a New Hand

A profile is an input to the example preparation and validation helpers.
It describes the source model. The exporter discovers the independent-coordinate
order and writes it to `dof_joints` in the manifest.

This minimal schema example assumes a palm named `palm`, an independent
hinge `finger_base`, and a serial driven hinge `finger_tip`. Both hinge
ranges are illustratively `[0, 1]` rad, with
$q_{\mathrm{finger\_tip}}=1.0q_{\mathrm{finger\_base}}+0.0$ rad.

```json
{
  "id": "my_hand",
  "palm": "palm",
  "independent_dofs": 1,
  "hinges": 2,
  "preshape_joints": [],
  "couplings": {
    "finger_tip": [1.0, 0.0]
  },
  "mimic_joints": {
    "finger_tip": {
      "driver": "finger_base",
      "ratio": 1.0,
      "offset_rad": 0.0
    }
  },
  "scope": "Illustrative serial finger; replace with the source model scope."
}
```

Set `id` to the export name and `palm` to the source root body. Set
`independent_dofs` and `hinges` to the actual counts; the helper checks
them. `mimic_joints` can install a missing URDF mimic and rejects a
conflicting relation. Its `driver` must name an independent rotational
joint; affine mimic chaining is unsupported. Ratios are dimensionless
and offsets are in radians. `couplings` validates the exported
multiplier and offset. Use `mimic_joints` to install the source relation.

`preshape_joints` contains independent joint names held at their current
caller-set values during autograsp. The empty list here allows the
single independent coordinate to close. List `finger_base` only if you
intend to hold it, and set its value before closure. `scope` records
the modeled subtree and approximations. Run the preparation and export
commands with the new profile and verify the resulting report.

## Obtain RealHand L6 Source Assets

The [vendor's right L6 directory](https://github.com/RealHand-Robotics/Realhand_description/tree/main/l6/right)
provides `realhand_l6_right.urdf` and meshes. That source uses the palm
`hand_base_link` and independent joints `thunb_cmc_roll`,
`thumb_cmc_pitch`, `index_mcp_pitch`, `middle_mcp_pitch`,
`ring_mcp_pitch`, and `pinky_mcp_pitch`. Preserve the vendor's spelling
`thunb_cmc_roll` when naming the joint. Its five distal mimic relations
use a thumb multiplier of 2.22 and other multipliers of 1.9, with zero
offsets.

These unprefixed names and source couplings differ from the evaluated
L6 reference scene. The bundled `examples/l6_workflow` source scene
requires external DexReach `xarm7_l6` arm/hand meshes at revision
`c939934ca8e0b9b6dc336afe03c2e044b8b6ba8c`. The public vendor model
provides another source route; prepare its own profile and verify its
export before use.

## Verify Couplings and Geometry

The profile exporter intersects each driven hinge's limits with those
of its independent coordinate. For $q_i=a_i u_j+b_i$, it constrains
$u_j$ using $q_i^{\min}\leq a_i u_j+b_i\leq q_i^{\max}$, reversing
interval endpoints for a negative multiplier. With `--check`, it
samples five interior configurations of the feasible intervals and
queries native geometry at the applied coordinates. Source and hull
comparisons use the same named coordinates and the corresponding
geometric representation.

The output contains `hand/<id>.xml`, `hand/<id>.json`, `hand/iv/`,
`configurations.json`, and `profile-report.json`. The report includes
coordinate order, feasible intervals, model/profile hashes, and
per-link errors.

| Palm Model | Source-Mesh Maximum Error | Compiled-Hull Maximum Error | Requested-to-Applied Joint Error |
|---|---:|---:|---:|
| Shadow | 3.92 nm | 3.92 nm | 0 rad |
| Inspire | 0.836 µm | 1.29 µm | 0 rad |

These maxima cover every link across five configurations in each mode.
The original native `ShadowHand.xml` uses fixed dynamic joints outside
the current loader's chain support; use the verified palm export
profile for Shadow planning. The application supplies arm kinematics,
execution controllers, and physical parameter identification.

## Unitree and Partner Hand Profiles

Ten profiles under `examples/hand_profiles/` cover the left and right
variants of Unitree Dex3-1, Unitree Dex5-1, Unitree Dex2/5, the
Unitree-mounted Inspire DFX hand, and the Unitree-mounted BrainCo V2
hand. Left and right models in Unitree's upstream descriptions mirror
joint signs and palm axes, so each profile declares its exact palm body,
`preshape_joints`, affine `mimic_joints`, and signed `dof_velocities`
from source forward kinematics. Across all ten profiles and twelve
sampled configurations per mode (`source` and `convex_hull`), the maximum
link-vertex discrepancy against MuJoCo was 5.24 nm for Dex3-1, Dex5-1,
Dex2/5, and BrainCo V2, and 1.272 µm for Inspire DFX, with zero DOF
clamping error.

### Detailed-Mesh Grasp Examples

Each view below renders the closed hand with detailed source visual STL
meshes in `graspit_py.viewer`, together with object-frame contact
markers, inward normal arrows, and palm and object coordinate frames.
Closure states, contacts, and wrench metrics were computed with the
compiled convex-hull collision models and verified across two independent
fresh processes.

````{container} hand-gallery hand-detail-gallery
```{figure} figures/unitree-dex3-1-left-grasp.png
:alt: Unitree Dex3-1 left hand visual meshes grasping a 50 mm cube with contact markers and palm and object frames.
:figclass: only-light
:target: _images/unitree-dex3-1-left-grasp.png

[Unitree Dex3-1](https://www.unitree.com/Dex3-1/) left on 50 mm cube (8 contacts; $\varepsilon_{\mathrm{GI}}=0.360$, nominal $\varepsilon=0.206$).
```
```{figure} figures/unitree-dex3-1-left-grasp-dark.png
:alt: Unitree Dex3-1 left hand visual meshes grasping a 50 mm cube with contact markers and palm and object frames.
:figclass: only-dark
:target: _images/unitree-dex3-1-left-grasp-dark.png

[Unitree Dex3-1](https://www.unitree.com/Dex3-1/) left on 50 mm cube (8 contacts; $\varepsilon_{\mathrm{GI}}=0.360$, nominal $\varepsilon=0.206$).
```
```{figure} figures/unitree-dex3-1-right-grasp.png
:alt: Unitree Dex3-1 right hand visual meshes grasping a 60 mm sphere with contact markers and palm and object frames.
:figclass: only-light
:target: _images/unitree-dex3-1-right-grasp.png

[Unitree Dex3-1](https://www.unitree.com/Dex3-1/) right on 60 mm sphere (5 contacts; $\varepsilon_{\mathrm{GI}}=0.332$, nominal $\varepsilon=0.177$).
```
```{figure} figures/unitree-dex3-1-right-grasp-dark.png
:alt: Unitree Dex3-1 right hand visual meshes grasping a 60 mm sphere with contact markers and palm and object frames.
:figclass: only-dark
:target: _images/unitree-dex3-1-right-grasp-dark.png

[Unitree Dex3-1](https://www.unitree.com/Dex3-1/) right on 60 mm sphere (5 contacts; $\varepsilon_{\mathrm{GI}}=0.332$, nominal $\varepsilon=0.177$).
```
```{figure} figures/unitree-dex5-1-right-grasp.png
:alt: Unitree Dex5-1 right hand visual meshes grasping a 60 mm sphere with contact markers and coordinate frames.
:figclass: only-light
:target: _images/unitree-dex5-1-right-grasp.png

[Unitree Dex5-1](https://www.unitree.com/Dex5-1/) right on 60 mm sphere (11 contacts; $\varepsilon_{\mathrm{GI}}=0.519$, nominal $\varepsilon=0.248$).
```
```{figure} figures/unitree-dex5-1-right-grasp-dark.png
:alt: Unitree Dex5-1 right hand visual meshes grasping a 60 mm sphere with contact markers and coordinate frames.
:figclass: only-dark
:target: _images/unitree-dex5-1-right-grasp-dark.png

[Unitree Dex5-1](https://www.unitree.com/Dex5-1/) right on 60 mm sphere (11 contacts; $\varepsilon_{\mathrm{GI}}=0.519$, nominal $\varepsilon=0.248$).
```
```{figure} figures/unitree-dex2-5-right-grasp.png
:alt: Unitree Dex2/5 right hand visual meshes grasping a 50 by 100 mm cylinder with contact markers and coordinate frames.
:figclass: only-light
:target: _images/unitree-dex2-5-right-grasp.png

[Unitree Dex2/5](https://www.unitree.com/Dex2-5/) right on 50 × 100 mm cylinder (6 contacts; $\varepsilon_{\mathrm{GI}}=0.088$, nominal $\varepsilon=0.056$).
```
```{figure} figures/unitree-dex2-5-right-grasp-dark.png
:alt: Unitree Dex2/5 right hand visual meshes grasping a 50 by 100 mm cylinder with contact markers and coordinate frames.
:figclass: only-dark
:target: _images/unitree-dex2-5-right-grasp-dark.png

[Unitree Dex2/5](https://www.unitree.com/Dex2-5/) right on 50 × 100 mm cylinder (6 contacts; $\varepsilon_{\mathrm{GI}}=0.088$, nominal $\varepsilon=0.056$).
```
```{figure} figures/unitree-inspire-dfx-right-grasp.png
:alt: Unitree-mounted Inspire DFX right hand visual meshes grasping a 50 by 100 mm cylinder with contact markers and coordinate frames.
:figclass: only-light
:target: _images/unitree-inspire-dfx-right-grasp.png

[Inspire DFX](https://en.inspire-robots.com/product/rh56dfx/) right on 50 × 100 mm cylinder (5 contacts; $\varepsilon_{\mathrm{GI}}=0.243$, nominal $\varepsilon=0.146$).
```
```{figure} figures/unitree-inspire-dfx-right-grasp-dark.png
:alt: Unitree-mounted Inspire DFX right hand visual meshes grasping a 50 by 100 mm cylinder with contact markers and coordinate frames.
:figclass: only-dark
:target: _images/unitree-inspire-dfx-right-grasp-dark.png

[Inspire DFX](https://en.inspire-robots.com/product/rh56dfx/) right on 50 × 100 mm cylinder (5 contacts; $\varepsilon_{\mathrm{GI}}=0.243$, nominal $\varepsilon=0.146$).
```
```{figure} figures/unitree-brainco-v2-right-grasp.png
:alt: Unitree-mounted BrainCo V2 right hand visual meshes grasping a 60 mm sphere with contact markers and coordinate frames.
:figclass: only-light
:target: _images/unitree-brainco-v2-right-grasp.png

[BrainCo V2](https://www.brainco-hz.com/docs/revolimb-hand/) right on 60 mm sphere (8 contacts; $\varepsilon_{\mathrm{GI}}=0.603$, nominal $\varepsilon=0.362$).
```
```{figure} figures/unitree-brainco-v2-right-grasp-dark.png
:alt: Unitree-mounted BrainCo V2 right hand visual meshes grasping a 60 mm sphere with contact markers and coordinate frames.
:figclass: only-dark
:target: _images/unitree-brainco-v2-right-grasp-dark.png

[BrainCo V2](https://www.brainco-hz.com/docs/revolimb-hand/) right on 60 mm sphere (8 contacts; $\varepsilon_{\mathrm{GI}}=0.603$, nominal $\varepsilon=0.362$).
```
````

| Hand and Side | Object | Contacts | Contacting Chains | Native Ferrari–Canny Quality | Recomputed Nominal Quality | Recomputed CVaR Quality | Record |
|---|---|---:|---:|---:|---:|---:|---|
| [Dex3-1](https://www.unitree.com/Dex3-1/), left | 50 mm cube | 8 | 3 | 0.360 | 0.206 | 0.034 | [JSON](examples/unitree-dex3-1-left-grasp.json) |
| [Dex3-1](https://www.unitree.com/Dex3-1/), right | 60 mm sphere | 5 | 3 | 0.332 | 0.177 | 0.080 | [JSON](examples/unitree-dex3-1-right-grasp.json) |
| [Dex5-1](https://www.unitree.com/Dex5-1/), right | 60 mm sphere | 11 | 4 | 0.519 | 0.248 | 0.062 | [JSON](examples/unitree-dex5-1-right-grasp.json) |
| [Dex2/5](https://www.unitree.com/Dex2-5/), right | 50 × 100 mm cylinder | 6 | 5 | 0.088 | 0.056 | 0.005 | [JSON](examples/unitree-dex2-5-right-grasp.json) |
| [Inspire DFX](https://en.inspire-robots.com/product/rh56dfx/), right | 50 × 100 mm cylinder | 5 | 5 | 0.243 | 0.146 | 0.023 | [JSON](examples/unitree-inspire-dfx-right-grasp.json) |
| [BrainCo V2](https://www.brainco-hz.com/docs/revolimb-hand/), right | 60 mm sphere | 8 | 5 | 0.603 | 0.362 | 0.086 | [JSON](examples/unitree-brainco-v2-right-grasp.json) |

Native Ferrari–Canny quality uses GraspIt!'s wrench-budget convention,
whereas recomputed nominal and lower-tail (CVaR) scores use the Python
`graspit_py.grasp` formulation over the planner friction prior and pose
perturbations. A positive static wrench score establishes geometric force
closure under the modeled friction cone; it does not establish dynamic
hold retention or arm-reachability feasibility.

### Pinned Upstream Sources and Licenses

Mesh and URDF assets remain external to `graspit-py`. Clone the pinned
upstream repositories and retain their license notices before preparing
models:

| Profile ID | Upstream Repository | Pinned Commit | URDF Path | License |
|---|---|---|---|---|
| `unitree_dex3_1_left`, `unitree_dex3_1_right` | [unitree_ros](https://github.com/unitreerobotics/unitree_ros) | `de7f712acbe0b9dde77ca4e1c35183396c2a9b82` | `robots/dexterous_hand_description/dex3_1/dex3_1_{l,r}.urdf` | BSD-3-Clause |
| `unitree_dex5_1_left`, `unitree_dex5_1_right` | [unitree_ros](https://github.com/unitreerobotics/unitree_ros) | `de7f712acbe0b9dde77ca4e1c35183396c2a9b82` | `robots/dexterous_hand_description/dex5_1/Dex5-URDF-{L,R}/Dex5-URDF-{L,R}.urdf` | BSD-3-Clause |
| `unitree_dex2_5_left`, `unitree_dex2_5_right` | [unitree_ros](https://github.com/unitreerobotics/unitree_ros) | `de7f712acbe0b9dde77ca4e1c35183396c2a9b82` | `robots/dexterous_hand_description/dex2_5/{Left,Right}_Hand.urdf` | BSD-3-Clause |
| `unitree_inspire_dfx_left`, `unitree_inspire_dfx_right` | [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) | `7e5026e4732cf166bcd1210d7958a75575d5fc95` | `assets/inspire_hand/inspire_hand_{left,right}.urdf` | Apache-2.0 |
| `unitree_brainco_v2_left`, `unitree_brainco_v2_right` | [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) | `7e5026e4732cf166bcd1210d7958a75575d5fc95` | `assets/brainco_hand/brainco_{left,right}.urdf` | Apache-2.0 |

### Prepare and Run Unitree Hands

The end-to-end script `examples/unitree_hands/run_workflow.py` runs URDF
preparation, profile export with `--check`, native grasp planning on a
standard object (`cube50`, `cylinder50x100`, or `sphere60`), schema 1.0
NPZ/JSON dataset export, and HTML viewer generation:

```bash
git clone https://github.com/unitreerobotics/unitree_ros.git upstream/unitree_ros
git -C upstream/unitree_ros checkout de7f712acbe0b9dde77ca4e1c35183396c2a9b82

PYTHONPATH=$PWD xvfb-run -a python3 examples/unitree_hands/run_workflow.py \
  --hand unitree_dex3_1_left \
  --urdf upstream/unitree_ros/robots/dexterous_hand_description/dex3_1/dex3_1_l.urdf \
  --object cube50 \
  --out output/unitree_dex3_1_left_cube50
```

For manual two-step preparation and export on any profile:

```bash
python3 examples/prepare_urdf_hand.py \
  upstream/unitree_ros/robots/dexterous_hand_description/dex3_1/dex3_1_l.urdf \
  output/dex3_1_left_prep --profile examples/hand_profiles/unitree_dex3_1_left.json \
  --geometry-only

PYTHONPATH=$PWD:$PWD/examples xvfb-run -a python3 examples/export_hand_profile.py \
  output/dex3_1_left_prep/scene.xml examples/hand_profiles/unitree_dex3_1_left.json \
  output/dex3_1_left_export --mesh-collision convex_hull --check
```

### Model-Specific Notes and Unsupported Variants

- **Mirrored Closing Directions.** In `dex3_1_l.urdf`, the index and
  middle joints span $[-1.5708, 0]$ and $[-1.7453, 0]$ rad and close
  with `dof_velocities` set to `-1.0`, while the thumb flexion joints
  close with `+1.0`; `dex3_1_r.urdf` reverses these signs. Dex2/5
  follows the same left/right sign reversal, and Dex5-1 left requires
  `-1.0` on `Roll_12L`. Upstream palm and joint identifiers (`Link_41L`
  on Dex5-1 left, `base_link00` on Dex5-1 right) are preserved verbatim.
- **Dex3-1 Collision vs. Visual Thumb Geometry.** In upstream
  `dex3_1_{l,r}.urdf`, `left_hand_thumb_1_link` and
  `right_hand_thumb_1_link` specify a $20 \times 30 \times 20$ mm box
  for collision and an STL mesh for visualization. Native planning and
  contact evaluation use the collision box. For display-only inspection
  of the detailed STL thumb mesh in `graspit_py.viewer`, pass
  `--visual-display-only` to `examples/prepare_urdf_hand.py` and export
  with `--mesh-collision source`.
- **Inspire Variant Distinctions.** The `unitree_inspire_dfx_{left,right}`
  profiles match the DFX URDFs in `xr_teleoperate` (`L_`/`R_` link and
  joint prefixes, thumb mimic ratios `1.6` and `2.4`, finger mimic ratio
  `1.0`, zero offsets). They are distinct from `inspire_right.json`
  (`dex-urdf` revision `f5e7132`) and from the H1-2 Inspire FTP model in
  `unitree_ros` (`robots/h1_2_description/h1_2_with_FTP_hand.urdf`),
  which is embedded in a full humanoid URDF with fixed force-sensor
  links and chained thumb mimics (`left_thumb_4_joint` mimics
  `left_thumb_3_joint`, which mimics `left_thumb_2_joint`).
- **Dex1-1 Parallel Gripper.** `robots/dexterous_hand_description/dex1_1/dex1_1.urdf`
  in `unitree_ros` models a two-jaw prismatic parallel gripper
  (`Dex1_finger_joint_1` and `Dex1_finger_joint_2` with $[0, 0.041]$ m
  travel) plus a fixed camera link. It sits outside the multifingered-hand
  gallery and outside `mjcf_hand.export_hand`, which supports serial
  revolute finger chains.
- **Dex5-S.** Unitree's Dex5-S has a public announcement video only;
  no URDF, MJCF, mesh assets, or redistribution license were present in
  the pinned upstream repositories at integration time, so no profile is
  provided.

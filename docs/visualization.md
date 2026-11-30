# Grasp Viewer

`graspit_py.viewer` writes saved grasp candidates to a single HTML file. The
page draws hand and object geometry, the object and palm frames, and the saved
contacts with their normals. For the selected candidate, it also lists the
quality labels and uncertainty samples. A browser opens the file directly: the
page loads no network resources and needs no server. Writing the file requires
NumPy and the Python standard library and does not import the native GraspIt!
extension, so records generated on another machine can be inspected without a
GraspIt! build.

Two record formats are accepted: the JSON payload written by
`python -m graspit_py.planning` and a schema 1.0 NPZ archive from the
[dataset exporter](datasets.md). Geometry comes from a GraspIt! robot XML and an
object XML whose bodies reference OFF triangle meshes, such as the files written
by the [MuJoCo exporter](export.md). Pure-Python forward kinematics from
`graspit_py.kinematics` places each hand link at the saved DOF values. The
display is therefore a reconstruction of the saved configuration from the
model files, not a native GraspIt! replay of the closure.

```{figure} figures/grasp-viewer-leap.gif
:target: _images/grasp-viewer-leap.gif
:width: 960px
:align: center
:alt: Animated LEAP grasp viewer showing camera rotation, zoom, contact-normal controls, candidate selection, and the corresponding quality labels.

**LEAP Grasp Inspection.** Camera rotation and zoom reveal the saved contact geometry, while candidate selection updates the hand configuration and quality panels. The demonstration uses the public 24-candidate mustard-bottle example and the OFF meshes used for contact computation.
```

## Write a Viewer

The [RealHand L6 walkthrough](quickstart.md) writes an exported hand, an object,
and ranked candidates under `output/`. This command writes a viewer for them:

```bash
python -m graspit_py.viewer output/candidates.json \
  --robot output/hand/l6.xml --object output/object/cube.xml \
  --out output/candidates.html
```

Open `output/candidates.html` in a browser that supports WebGL2. The command
prints the output path and any input warnings. An invalid or unsupported input
ends the command with exit status 2 and an explanatory message, and no output
file is written. From a source checkout without the native build, run the
command from the repository root with `PYTHONPATH=$PWD`.

Dataset archives use the same command. The
{download}`LEAP mustard-bottle example <examples/learning/leap-mustard-example.zip>`
contains an NPZ archive, its JSON sidecar, and 2,048 object-surface points, but
no hand meshes. Extract it and omit `--robot`:

```bash
mkdir -p output/leap-example
unzip docs/examples/learning/leap-mustard-example.zip -d output/leap-example
python -m graspit_py.viewer output/leap-example/ycb_mustard_bottle.npz \
  --out output/leap-example/mustard.html
```

Without a robot XML, the page draws each candidate's palm (hand-base) frame and
states that no hand geometry was supplied. Supplying the exported LEAP robot XML
through `--robot` and the object XML prepared by the
[household-object workflow](https://github.com/coenwerem/graspit-py/tree/main/examples/household_objects)
through `--object` adds both surfaces. The script
`examples/visualization/view_archive.py` uses the Python interface to select
the rows with the largest native GraspIt! epsilon.

| Option | Meaning |
|---|---|
| `INPUT` | Planner `.json` payload or schema 1.0 `.npz` archive |
| `--out` | Output `.html` file; missing parent directories are created |
| `--robot` | GraspIt! robot XML; its palm and link XML files are read from the adjacent `iv/` directory |
| `--object` | GraspIt! object XML |
| `--metadata` | Archive JSON sidecar, when it does not share the `.npz` stem |
| `--rows` | Comma-separated zero-based source rows, shown in the given order (default: all rows) |
| `--normal-length-mm` | Drawn length of each normal arrow (default: 0.22 times half the diagonal of the object geometry's bounding box, or of the first candidate's hand and contacts without object geometry) |
| `--contact-tolerance-mm` | Contact-to-hand distance above which a warning is added (default: 1.0) |
| `--title` | Page title |

## Navigate the Display

| Action | Input |
|---|---|
| Orbit about the view center | Drag, or arrow keys when the 3-D view has focus |
| Pan | Shift-drag, right-drag, or middle-drag |
| Zoom | Mouse wheel, two-finger pinch, or `+` and `-` when the 3-D view has focus |
| Fit the scene | Double-click, **Fit view**, or `f` when the 3-D view has focus |
| Next or previous candidate | `j` or `k`, following the current table order |

Orbiting keeps object +z upward; the **Up axis** control selects object +y
instead. On narrow screens, the 3-D view appears above the candidate table.
Selecting a row in the candidate table shows that candidate. The
**Order** control sorts the table by source order, planner score, native
epsilon, recomputed nominal epsilon, or contact count, without changing any
record. When every grasp ID shares a prefix ending in `/`, the table omits that
prefix and states it once above the table. The page address records the selected
source row as `#row=N`, and opening the file with that fragment selects the same
row. Checkboxes show or hide each layer. Hovering over a contact point lists its
position and inward normal and, when a hand model is supplied, its distance to
the reconstructed hand surface.

## Coordinates and Geometry

Every drawn coordinate is expressed in the object frame in millimeters. Planner
JSON already uses millimeters. For archives, the viewer multiplies the
translation of `T_object_hand_m`, the contact positions, and
`object_pointcloud_m` by 1000 and copies rotations, normals, DOF values, and
quality labels unchanged. The palm frame is the hand-base frame of the robot XML
and is drawn at `T_object_hand`.

Palm and link XML files are resolved under the `iv/` directory beside the robot
XML, as GraspIt! resolves them, and each body's `geometryFile type="off"` is
resolved beside its body XML. A vertex $p$ of link $l$ in chain $c$, given in
that link's frame, is drawn at

$$
p_O = T_{OH}\, B_c\, A_0(q)\cdots A_l(q)\, p,
$$

where $T_{OH}$ is `T_object_hand`, $B_c$ is the chain transform stored in the
robot XML, and $A_k(q)=R_z(\theta_k)\,T_z(d_k)\,T_x(a_k)\,R_x(\alpha_k)$ is the
DH transform of joint $k$. The joint angle $\theta_k$ is the coupling ratio times
the joint's DOF value plus the constant offset in its `<theta>` element. The
palm mesh is drawn at $T_{OH}$.

GraspIt! loads these link meshes for collision detection and contact
computation, so the drawn hand surface is the geometry used during closure. For
hands exported from MuJoCo, these meshes are the exported collision geoms. The
hand manifest does not record the selected
[mesh representation](export.md#choose-the-mesh-collision-representation)
(`source` or `convex_hull`), and MuJoCo visual meshes are not drawn.
The object mesh is drawn at the identity pose of its own frame.
Archive surface samples, when present, form a
separate layer.

An archive's `mesh_scale` records a scale that was already applied to the model
files. The page lists it, and OFF coordinates are drawn as stored without
applying it again. Contacts are the saved nominal contacts. Each normal is
drawn as an arrow that ends at its contact and points into the object.
Execution-error closures appear only through their quality samples, because the
records do not store the sampled hand poses or contact sets.

## Quality Labels and Samples

The candidate panel groups native and recomputed values separately:

| Field | Displayed label | Group |
|---|---|---|
| `native_epsilon` | Native GraspIt! epsilon | Native GraspIt! quality |
| `nominal_epsilon` | Recomputed epsilon, nominal closure | Recomputed by graspit-py |
| `expected_epsilon` | Recomputed epsilon, sample mean | Recomputed by graspit-py |
| `epsilon_cvar` | Recomputed epsilon, lower-tail mean | Recomputed by graspit-py |
| `nominal_task` | Recomputed task wrench capacity, nominal closure | Recomputed by graspit-py |
| `expected_task` | Recomputed task wrench capacity, sample mean | Recomputed by graspit-py |
| `score` | Planner ranking score | Planner ranking |

Each value appears with the field description that the dataset exporter stores
in archive metadata, and
the lower-tail mean also shows the planner's tail mass when it is recorded. The
native value follows GraspIt!'s material and normalization conventions.
Recomputed values come from the Python grasp wrench space analysis in the
source planner; [Candidate Records](planning.md#interpret-candidate-records)
defines them. A field absent from the source record reads "not recorded".
Numbers are rounded for display, and hovering over a value shows the
stored number.

The sample table shows the recomputed epsilon matrix of the selected candidate.
Row 0 is the nominal closure, later rows are closures after perturbed
approaches, and columns follow `planner.friction_samples`. Task samples use
the same layout and appear even if the source record omits epsilon samples.
A zero entry is either a failed closure, which the planner scores as zero,
or a closure whose recomputed wrench
set is not force closure. These labels describe modeled contact geometry; they
are not measured grasp outcomes.

## Input Checks

Records are validated with the rules of the dataset exporter: millimeter and
radian units, rigid homogeneous transforms, unit normals, one DOF count for all
records, and sample columns that match the friction coefficients. Model inputs
that the viewer cannot draw faithfully are rejected:

- DOFs of breakaway (`type="b"`) or compliant (`type="c"`) type, whose joint
  angles depend on contact history during closure. The native Barrett model
  uses breakaway coordinates, as described in
  [Barrett Breakaway Coordinates](datasets.md#barrett-breakaway-coordinates);
  display its records without `--robot`.
- Joints other than revolute DH joints, `<theta>` expressions other than
  `d<k>` with an optional `*<ratio>` and `+<degrees>`, chain transforms other
  than `translation` and `rotationMatrix`, links other than `Revolute` links,
  and chains whose link count differs from their joint count.
- Chain translations without exactly three values, rotation matrices without
  exactly nine values, nonrigid chain transforms, and nonfinite base or DH
  parameters, including coupling ratios and angle offsets.
- Body geometry other than `geometryFile type="off"`, including Inventor files,
  and bodies with `geometryScaling` or `transform` elements.
- OFF files without a plain `OFF` header, faces with more than three vertices,
  nonfinite coordinates, and out-of-range vertex indices.
- Records whose DOF count differs from the robot XML, and missing referenced
  files.

Other conditions produce warnings without preventing display. The page lists
them, and the command also prints them to standard error:

- a robot, object, or object-mesh SHA-256 that differs from the archive
  provenance record;
- a supplied robot or object filename that differs from the filename recorded
  with the candidates;
- archive DOF names that differ from the `dof_joints` of a
  [hand manifest](export.md#read-the-hand-manifest) beside the robot XML;
- a saved contact farther than `--contact-tolerance-mm` from the reconstructed
  hand triangles.

Saved contacts lie where the closed hand touched the object, so a large
contact-to-hand distance indicates that the supplied model, DOF order, or pose
does not reproduce the saved closure. The distance is a consistency check of
the inputs, not a GraspIt! contact computation.

## Python Interface

```python
from graspit_py import viewer

records = viewer.load_records("output/candidates.json")
hand = viewer.load_hand_model("output/hand/l6.xml")
obj = viewer.load_object_model("output/object/cube.xml")
scene = viewer.build_scene(records, hand=hand, object_model=obj, rows=[0, 1, 2])
viewer.write_html(scene, "output/top-three.html")
```

`load_records` reads planner `.json` payloads and `.npz` archives, and
`load_planner_records` also accepts an in-memory payload dictionary. For each
candidate, the scene returned by `build_scene` includes the object-frame mesh
transforms in `link_transforms_mm` and the contact distances in
`contact_hand_distance_mm`. For a single record, `hand_link_transforms` and
`hand_vertices_object_mm` return these placements as NumPy arrays. Input errors
raise `ViewerInputError`, a subclass of `ValueError`.

## Browser Requirements and File Size

The page renders with WebGL2. Without WebGL2, it reports that the 3-D view is
disabled and still shows the tables. Meshes are embedded as base64 float32
vertices and uint32 triangle indices, so the file size grows with the triangle
count of the supplied meshes. Poses, DOF values, and quality labels are embedded
as JSON numbers at their stored precision. The page follows the browser's light
or dark color preference.

"""Grasp viewer: input validation, coordinates, data association, labels, HTML."""
from __future__ import annotations

import base64
import copy
import hashlib
import importlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
LEAP_EXAMPLE = REPO / "docs" / "examples" / "learning" / "leap-mustard-example.zip"


def viewer():
    return importlib.import_module("graspit_py.viewer")


# ---------------------------------------------------------------- fixtures
def _write_off(path, vertices, faces, face_tail=""):
    lines = ["OFF", f"{len(vertices)} {len(faces)} 0"]
    lines += [" ".join(repr(float(x)) for x in v) for v in vertices]
    lines += [f"{len(f)} " + " ".join(str(i) for i in f) + face_tail for f in faces]
    path.write_text("\n".join(lines) + "\n")


def _box(half, center=(0, 0, 0)):
    v = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
    v = v * np.asarray(half, float) + np.asarray(center, float)
    f = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
         [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]
    return v, f


# Two revolute joints on one chain; the second is coupled to DOF 0 with
# ratio 0.5. Values are in GraspIt! units (mm, degrees in the XML).
CHAIN_BASE = np.array([[0, -1, 0, 10.0], [1, 0, 0, 2.0], [0, 0, 1, -3.0], [0, 0, 0, 1]])
JOINTS = [  # (theta offset deg, ratio, d mm, a mm, alpha deg)
    (0.0, 1.0, 0.0, 40.0, 0.0),
    (90.0, 0.5, 5.0, 30.0, -90.0),
]


def write_hand(root, *, dof_type="r", geometry_type="off", body_extra="", links=None,
               palm_faces=None, theta=None):
    root.mkdir(parents=True, exist_ok=True)
    iv = root / "iv"
    iv.mkdir(exist_ok=True)
    pv, pf = _box([20, 15, 5])
    _write_off(iv / "palm.off", pv, palm_faces if palm_faces is not None else pf)
    for name, center in (("l0", (20, 0, 0)), ("l1", (15, 0, 0))):
        v, f = _box([8, 4, 4], center)
        _write_off(iv / f"{name}.off", v, f)
    for name in ("palm", "l0", "l1"):
        (iv / f"{name}.xml").write_text(
            f'<?xml version="1.0" ?>\n<root>\n<material>rubber</material>\n{body_extra}'
            f'<geometryFile type="{geometry_type}">{name}.off</geometryFile>\n</root>\n')
    rotation = " ".join(repr(float(x)) for x in CHAIN_BASE[:3, :3].T.reshape(-1))  # GraspIt stores R^T
    joints = ""
    for k, (offset, ratio, d, a, alpha) in enumerate(JOINTS):
        expr = theta[k] if theta else f"d0{'' if ratio == 1 else f'*{ratio}'}+{offset}"
        joints += (f"<joint type='Revolute'><theta>{expr}</theta><d>{d}</d><a>{a}</a>"
                   f"<alpha>{alpha}</alpha><minValue>-180</minValue><maxValue>180</maxValue></joint>\n")
    link_names = ["l0", "l1"] if links is None else links
    links_xml = "".join(f"<link dynamicJointType='Revolute'>{n}.xml</link>\n" for n in link_names)
    robot = root / "hand.xml"
    robot.write_text(
        '<?xml version="1.0" ?>\n<robot type="Hand">\n<palm>palm.xml</palm>\n'
        f"<dof type='{dof_type}'><defaultVelocity>1</defaultVelocity><maxEffort>100</maxEffort></dof>\n"
        "<chain><transform>"
        f"<translation>{' '.join(repr(float(x)) for x in CHAIN_BASE[:3, 3])}</translation>"
        f"<rotationMatrix>{rotation}</rotationMatrix></transform>\n"
        f"{joints}{links_xml}</chain>\n</robot>\n")
    return robot


def write_object(root, *, extra=""):
    root.mkdir(parents=True, exist_ok=True)
    v, f = _box([25, 25, 25])
    _write_off(root / "cube.off", v, f)
    xml = root / "cube.xml"
    xml.write_text('<?xml version="1.0" ?>\n<root>\n<material>plastic</material>\n<mass>100</mass>\n'
                   f'<cog>0 0 1.5</cog>\n{extra}<geometryFile type="off">cube.off</geometryFile>\n</root>\n')
    return xml


def _rot_z(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _pose(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


T0 = _pose(_rot_z(90), [123.456789012345, -250.0, 50.0])
T1 = _pose(_rot_z(-30) @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]), [-40.0, 12.5, 80.0])


def planner_payload():
    """Two candidates with deliberately distinct values in every score field."""
    return {
        "robot": "elsewhere/hand.xml", "object": "elsewhere/cube.xml",
        "units": {"length": "mm", "angle": "rad", "quaternion": "wxyz"},
        "hand": {"approach_axis": [1, 0, 0]},
        "planner": {"friction_samples": [0.4, 0.8], "tail_mass": 0.5, "seed": 3},
        "candidates": [
            {"T_object_hand_mm": T0.tolist(), "dofs_rad": [0.3], "preshape": [0.0],
             "contacts": [{"position_mm": [25.0, 1.0, 2.0], "normal": [-1.0, 0.0, 0.0]},
                          {"position_mm": [-25.0, 3.0, 4.0], "normal": [1.0, 0.0, 0.0]}],
             "native_epsilon": 0.111, "nominal_epsilon": 0.222, "expected_epsilon": 0.333,
             "epsilon_cvar": 0.044, "score": 0.044,
             "epsilon_samples": [[0.1, 0.4], [0.0, 0.2]],
             "approach_dir": [0.0, 0.0, -1.0], "roll_deg": 90.0, "closing": None,
             "task_samples": None, "nominal_task": None, "expected_task": None},
            {"T_object_hand_mm": T1.tolist(), "dofs_rad": [-0.7], "preshape": [0.1],
             "contacts": [{"position_mm": [0.0, 25.0, 7.0], "normal": [0.0, -1.0, 0.0]}],
             "native_epsilon": -0.5, "nominal_epsilon": 0.6, "expected_epsilon": 0.7,
             "epsilon_cvar": 0.08, "score": 1.25,
             "epsilon_samples": [[0.5, 0.6], [0.05, 0.9]],
             "approach_dir": [1.0, 0.0, 0.0], "roll_deg": 0.0, "closing": [0],
             "task_samples": [[1.0, 1.5], [2.0, 2.5]], "nominal_task": 1.5, "expected_task": 1.75},
        ],
    }


def _dh(theta_deg, d, a, alpha_deg):
    """Independent DH link transform Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st = np.cos(np.radians(theta_deg)), np.sin(np.radians(theta_deg))
    ca, sa = np.cos(np.radians(alpha_deg)), np.sin(np.radians(alpha_deg))
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d], [0, 0, 0, 1]])


def _decode(b64, dtype):
    return np.frombuffer(base64.b64decode(b64), dtype=dtype)


# ------------------------------------------------------------ OFF and XML
def test_off_reader_returns_triangles_and_ignores_face_colors(tmp_path):
    v, f = _box([1, 2, 3])
    _write_off(tmp_path / "box.off", v, f, face_tail=" 255 0 0")
    vertices, triangles = viewer().read_off(tmp_path / "box.off")
    np.testing.assert_array_equal(vertices, v)
    np.testing.assert_array_equal(triangles, f)
    assert vertices.dtype == np.float64 and triangles.dtype == np.int64


@pytest.mark.parametrize("faces,match", [
    ([[0, 1, 2, 3]], "triangular"),
    ([[0, 1, 9]], "index"),
])
def test_off_reader_rejects_polygons_and_bad_indices(tmp_path, faces, match):
    _write_off(tmp_path / "bad.off", [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], faces)
    with pytest.raises(ValueError, match=match):
        viewer().read_off(tmp_path / "bad.off")


def test_off_reader_rejects_nonfinite_vertices_and_other_headers(tmp_path):
    (tmp_path / "nan.off").write_text("OFF\n3 1 0\n0 0 0\nnan 0 0\n0 1 0\n3 0 1 2\n")
    with pytest.raises(ValueError, match="finite"):
        viewer().read_off(tmp_path / "nan.off")
    (tmp_path / "color.off").write_text("COFF\n3 1 0\n0 0 0 1 1 1 1\n1 0 0 1 1 1 1\n0 1 0 1 1 1 1\n3 0 1 2\n")
    with pytest.raises(ValueError, match="OFF"):
        viewer().read_off(tmp_path / "color.off")


def test_breakaway_dofs_are_rejected(tmp_path):
    # Breakaway joint angles depend on contact history, not only on saved DOF values.
    robot = write_hand(tmp_path / "hand", dof_type="b")
    with pytest.raises(ValueError, match="breakaway"):
        viewer().load_hand_model(robot)


@pytest.mark.parametrize("kwargs,match", [
    ({"geometry_type": "Inventor"}, "Inventor"),
    ({"body_extra": "<geometryScaling>2</geometryScaling>\n"}, "geometryScaling"),
    ({"links": ["l0"]}, "links"),
    ({"links": ["l0", "missing"]}, "missing.xml"),
    ({"palm_faces": [[0, 1, 2, 3]]}, "triangular"),
    ({"theta": ["d0", "d3+90"]}, "DOF 3"),
])
def test_unsupported_hand_inputs_fail_clearly(tmp_path, kwargs, match):
    robot = write_hand(tmp_path / "hand", **kwargs)
    with pytest.raises(ValueError, match=match):
        viewer().load_hand_model(robot)


def test_object_scaling_is_rejected(tmp_path):
    xml = write_object(tmp_path / "object", extra="<geometryScaling>0.001</geometryScaling>\n")
    with pytest.raises(ValueError, match="geometryScaling"):
        viewer().load_object_model(xml)


@pytest.mark.parametrize("tag,text", [
    ("translation", "7"),
    ("translation", "1 2"),
    ("translation", "1 nan 3"),
    ("rotationMatrix", "2 0 0 0 2 0 0 0 2"),
    ("rotationMatrix", "-1 0 0 0 1 0 0 0 1"),
    ("rotationMatrix", "1 0 0 0 nan 0 0 0 1"),
])
def test_hand_rejects_malformed_chain_transforms(tmp_path, tag, text):
    # A broadcast translation or nonrigid base would invent link placements.
    robot = write_hand(tmp_path / "hand")
    tree = ET.parse(robot)
    tree.find(f"chain/transform/{tag}").text = text
    tree.write(robot)
    with pytest.raises(viewer().ViewerInputError, match="chain 0"):
        viewer().load_hand_model(robot)


@pytest.mark.parametrize("tag,text", [
    ("d", "nan"), ("a", "inf"), ("alpha", "-inf"),
    ("theta", "d0+1e309"), ("theta", "d0*" + "9" * 400),
])
def test_hand_rejects_nonfinite_dh_parameters(tmp_path, tag, text):
    robot = write_hand(tmp_path / "hand")
    tree = ET.parse(robot)
    tree.find(f"chain/joint/{tag}").text = text
    tree.write(robot)
    with pytest.raises(viewer().ViewerInputError, match="chain 0.*joint 0"):
        viewer().load_hand_model(robot)


# -------------------------------------------------------------- records
@pytest.mark.parametrize("mutate,match", [
    (lambda p: p["units"].update(length="m"), "mm"),
    (lambda p: p["candidates"][0]["T_object_hand_mm"][0].__setitem__(0, 2.0), "orthonormal"),
    (lambda p: p["candidates"][0]["contacts"][0].update(normal=[2.0, 0.0, 0.0]), "unit"),
    (lambda p: p["candidates"][1].update(epsilon_samples=[[0.1, 0.2, 0.3]]), "friction"),
    (lambda p: p["candidates"][1].pop("dofs_rad"), "dofs_rad"),
])
def test_planner_records_reject_malformed_inputs(mutate, match):
    payload = planner_payload()
    mutate(payload)
    with pytest.raises(ValueError, match=match):
        viewer().load_planner_records(payload)


def test_dataset_sidecar_is_not_a_planner_payload(tmp_path):
    from graspit_py.dataset import export_dataset
    npz, meta = export_dataset(planner_payload(), tmp_path / "bank.npz", hand_id="h",
                               object_id="cube", dof_names=["flex"])
    with pytest.raises(ValueError, match="npz"):
        viewer().load_records(meta)
    with pytest.raises(ValueError, match="suffix"):
        viewer().load_records(tmp_path / "bank.txt")


def test_task_only_samples_must_match_the_friction_axis():
    payload = planner_payload()
    candidate = payload["candidates"][1]
    candidate.pop("epsilon_samples")
    candidate["task_samples"] = [[1.0, 2.0, 3.0]]
    with pytest.raises(viewer().ViewerInputError, match="task_samples.*friction_samples"):
        viewer().load_planner_records(payload)


def test_dof_count_must_match_the_robot(tmp_path):
    v = viewer()
    hand = v.load_hand_model(write_hand(tmp_path / "hand"))
    payload = planner_payload()
    for candidate in payload["candidates"]:
        candidate.update(dofs_rad=[0.1, 0.2], preshape=[0.0, 0.0])
    records = v.load_planner_records(payload)
    with pytest.raises(ValueError, match="defines 1 DOFs"):
        v.build_scene(records, hand=hand)


# ---------------------------------------------------- coordinates and FK
def test_link_transforms_compose_object_hand_chain_and_dh(tmp_path):
    v = viewer()
    hand = v.load_hand_model(write_hand(tmp_path / "hand"))
    records = v.load_planner_records(planner_payload())
    for record, T_oh in zip(records.records, (T0, T1)):
        q = record.dofs_rad[0]
        T_link = CHAIN_BASE.copy()
        expected = {}
        for k, (offset, ratio, d, a, alpha) in enumerate(JOINTS):
            T_link = T_link @ _dh(np.degrees(ratio * q) + offset, d, a, alpha)
            expected[(0, k)] = T_oh @ T_link
        transforms = v.hand_link_transforms(hand, record)
        assert [m.key for m in hand.meshes] == [None, (0, 0), (0, 1)]
        np.testing.assert_allclose(transforms[0], T_oh, atol=1e-12, rtol=0)
        for mesh, T in zip(hand.meshes[1:], transforms[1:]):
            np.testing.assert_allclose(T, expected[mesh.key], atol=1e-9, rtol=0)
        # Vertex placement uses the same transforms, without any extra scale.
        vertices = v.hand_vertices_object_mm(hand, record)
        local = hand.meshes[2].vertices_mm
        np.testing.assert_allclose(vertices[2], local @ expected[(0, 1)][:3, :3].T + expected[(0, 1)][:3, 3],
                                   atol=1e-9, rtol=0)


def test_viewer_geometry_matches_mujoco_vertices(exported_gripper, gripper_mjcf):
    # Independent check: MuJoCo places the source collision geoms; the viewer
    # places the exported OFF links with GraspIt! DH kinematics.
    mujoco = pytest.importorskip("mujoco")
    from graspit_python_wrapper.convert.mjcf_hand import geom_mesh
    v = viewer()
    model, hand_export = gripper_mjcf, exported_gripper
    hand = v.load_hand_model(hand_export.robot_xml)
    data = mujoco.MjData(model)
    dofs = np.array([0.9, 0.4, 1.1, -0.3])
    for chain in hand_export.chains:
        for j in chain:
            data.joint(j.mujoco_joint).qpos[0] = j.ratio * dofs[j.dof] + j.offset_rad
    mujoco.mj_kinematics(model, data)
    T_oh = _pose(_rot_z(35) @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]), [31.0, -12.0, 140.0])
    payload = planner_payload()
    payload["candidates"] = [dict(payload["candidates"][0], T_object_hand_mm=T_oh.tolist(),
                                  dofs_rad=dofs.tolist(), preshape=[0.0] * 4)]
    record = v.load_planner_records(payload).records[0]
    placed = v.hand_vertices_object_mm(hand, record)
    palm = model.body("palm").id
    names = {None: "palm", **hand_export.links}
    links = {model.body(name).id for name in names.values()}

    def owner(body):          # bodies without a joint belong to their nearest link ancestor
        while body not in links:
            body = model.body_parentid[body]
        return body

    for mesh, vertices in zip(hand.meshes, placed):
        body = model.body(names[mesh.key]).id
        source = []
        for g in range(model.ngeom):
            if owner(model.geom_bodyid[g]) == body and (model.geom_contype[g] or model.geom_conaffinity[g]):
                gv, _ = geom_mesh(model, g)
                world = data.geom_xpos[g] + gv @ data.geom_xmat[g].reshape(3, 3).T
                source.append((world - data.xpos[palm]) @ data.xmat[palm].reshape(3, 3) * 1000)
        source = np.vstack(source) @ T_oh[:3, :3].T + T_oh[:3, 3]
        assert vertices.shape == source.shape
        assert np.max(np.linalg.norm(vertices - source, axis=1)) < 1e-2, names[mesh.key]


def test_planner_json_and_exported_archive_give_the_same_scene(tmp_path):
    from graspit_py.dataset import export_dataset
    v = viewer()
    hand = v.load_hand_model(write_hand(tmp_path / "hand"))
    obj = v.load_object_model(write_object(tmp_path / "object"))
    payload = planner_payload()
    npz, _ = export_dataset(payload, tmp_path / "bank.npz", hand_id="h", object_id="cube",
                            dof_names=["flex"])
    from_json = v.build_scene(v.load_planner_records(payload), hand=hand, object_model=obj)
    from_npz = v.build_scene(v.load_records(npz), hand=hand, object_model=obj)
    for a, b in zip(from_json["candidates"], from_npz["candidates"]):
        np.testing.assert_allclose(a["T_object_hand_mm"], b["T_object_hand_mm"], atol=1e-9, rtol=0)
        np.testing.assert_allclose(a["link_transforms_mm"], b["link_transforms_mm"], atol=1e-9, rtol=0)
        np.testing.assert_allclose(a["contacts_mm"], b["contacts_mm"], atol=1e-9, rtol=0)
        np.testing.assert_array_equal(a["contact_normals"], b["contact_normals"])
        np.testing.assert_array_equal(a["dofs_rad"], b["dofs_rad"])
        assert a["scores"] == b["scores"]
        assert a["epsilon_samples"] == b["epsilon_samples"]
        assert a["task_samples"] == b["task_samples"]
    assert from_npz["source"]["dof_names"] == ["flex"]
    assert from_npz["units"] == {"length": "mm", "angle": "rad", "roll": "deg"}


def test_archive_mesh_scale_is_recorded_but_not_reapplied(tmp_path):
    from graspit_py.dataset import export_dataset
    v = viewer()
    hand = v.load_hand_model(write_hand(tmp_path / "hand"))
    obj = v.load_object_model(write_object(tmp_path / "object"))
    scenes = []
    for scale in (1.0, [2.0, 2.0, 0.5]):
        npz, _ = export_dataset(planner_payload(), tmp_path / f"s{len(scenes)}" / "bank.npz",
                                hand_id="h", object_id="cube", dof_names=["flex"], mesh_scale=scale)
        scenes.append(v.build_scene(v.load_records(npz), hand=hand, object_model=obj))
    assert scenes[1]["source"]["mesh_scale"] == [2.0, 2.0, 0.5]
    for key in ("positions_f32", "bounds_mm"):
        assert scenes[0]["object"][key] == scenes[1]["object"][key]
        assert [m[key] for m in scenes[0]["hand"]["meshes"]] == [m[key] for m in scenes[1]["hand"]["meshes"]]
    assert scenes[0]["candidates"] == scenes[1]["candidates"]
    off, _ = v.read_off(tmp_path / "object" / "cube.off")
    np.testing.assert_array_equal(_decode(scenes[1]["object"]["positions_f32"], "<f4").reshape(-1, 3),
                                  off.astype(np.float32))


# --------------------------------------------- selection and association
def test_selected_rows_keep_their_own_contacts_scores_and_samples():
    v = viewer()
    payload = planner_payload()
    scene = v.build_scene(v.load_planner_records(payload), rows=[1, 0])
    assert [c["row"] for c in scene["candidates"]] == [1, 0]
    for c in scene["candidates"]:
        source = payload["candidates"][c["row"]]
        np.testing.assert_array_equal(c["T_object_hand_mm"], source["T_object_hand_mm"])
        assert c["contacts_mm"] == [x["position_mm"] for x in source["contacts"]]
        assert c["contact_normals"] == [x["normal"] for x in source["contacts"]]
        for key in ("native_epsilon", "nominal_epsilon", "expected_epsilon", "epsilon_cvar", "score"):
            assert c["scores"][key] == source[key]
        assert c["epsilon_samples"] == source["epsilon_samples"]
        assert c["grasp_id"] == f"row {c['row']}"
    with pytest.raises(ValueError, match="row"):
        v.build_scene(v.load_planner_records(payload), rows=[2])
    with pytest.raises(ValueError, match="row"):
        v.build_scene(v.load_planner_records(payload), rows=[0, 0])


def test_point_triangle_distance_matches_reference_and_dense_sampling():
    from graspit_python_wrapper.utils.geometry import point_to_triangle_distance
    v = viewer()
    rng = np.random.default_rng(4)
    triangles = rng.normal(size=(40, 3, 3)) * 10
    u, w = np.meshgrid(np.linspace(0, 1, 121), np.linspace(0, 1, 121))
    keep = (u + w) <= 1
    u, w = u[keep], w[keep]
    for p in rng.normal(size=(12, 3)) * 15:
        got = v.point_triangle_distances(p, triangles[:, 0], triangles[:, 1], triangles[:, 2])
        dense = triangles[:, 0, None] + u[:, None] * (triangles[:, 1, None] - triangles[:, 0, None]) \
            + w[:, None] * (triangles[:, 2, None] - triangles[:, 0, None])
        brute = np.linalg.norm(dense - p, axis=2).min(axis=1)
        reference = [point_to_triangle_distance(p, t) for t in triangles]
        np.testing.assert_allclose(got, reference, rtol=0, atol=1e-9)
        assert np.all(got <= brute + 1e-9)


def test_pruned_contact_distances_equal_exhaustive_distances(tmp_path):
    v = viewer()
    hand = v.load_hand_model(write_hand(tmp_path / "hand"))
    payload = planner_payload()
    rng = np.random.default_rng(9)
    record = v.load_planner_records(payload).records[0]
    placed = v.hand_vertices_object_mm(hand, record)
    center = np.vstack(placed).mean(axis=0)
    points = center + rng.normal(size=(25, 3)) * 30
    payload["candidates"][0]["contacts"] = [{"position_mm": p.tolist(), "normal": [0.0, 0.0, 1.0]} for p in points]
    record = v.load_planner_records(payload).records[0]
    triangles = np.vstack([vertices[mesh.triangles] for mesh, vertices in zip(hand.meshes, placed)])
    expected = [v.point_triangle_distances(p, triangles[:, 0], triangles[:, 1], triangles[:, 2]).min() for p in points]
    np.testing.assert_allclose(v.contact_hand_distances_mm(hand, record), expected, rtol=0, atol=1e-9)


def test_contact_distance_diagnostic_flags_a_mismatched_configuration(tmp_path):
    v = viewer()
    hand = v.load_hand_model(write_hand(tmp_path / "hand"))
    payload = planner_payload()
    record = v.load_planner_records(payload).records[0]
    tip = v.hand_vertices_object_mm(hand, record)[2][0]     # a vertex of the distal link
    payload["candidates"][0]["contacts"] = [{"position_mm": tip.tolist(), "normal": [0.0, 0.0, 1.0]}]
    good = v.build_scene(v.load_planner_records(payload), hand=hand, rows=[0])
    assert good["candidates"][0]["contact_hand_distance_mm"][0] == pytest.approx(0.0, abs=1e-9)
    assert not any("row 0" in w for w in good["warnings"])
    payload["candidates"][0]["dofs_rad"] = [1.4]
    bad = v.build_scene(v.load_planner_records(payload), hand=hand, rows=[0])
    assert bad["candidates"][0]["contact_hand_distance_mm"][0] > 5
    assert any("row 0" in w and "hand surface" in w for w in bad["warnings"])


# ------------------------------------------------------------- labels
def test_native_and_recomputed_scores_keep_distinct_labels_and_values():
    v = viewer()
    scene = v.build_scene(v.load_planner_records(planner_payload()))
    fields = {f["key"]: f for f in scene["score_fields"]}
    assert fields["native_epsilon"]["group"] == "native"
    assert "Native GraspIt!" in fields["native_epsilon"]["label"]
    for key in ("nominal_epsilon", "expected_epsilon", "epsilon_cvar", "nominal_task", "expected_task"):
        assert fields[key]["group"] == "recomputed"
        assert fields[key]["label"].startswith("Recomputed")
        assert "native" not in fields[key]["label"].lower()
    assert fields["score"]["group"] == "ranking"
    assert len({f["label"] for f in scene["score_fields"]}) == len(scene["score_fields"])
    first, second = scene["candidates"]
    assert (first["scores"]["native_epsilon"], first["scores"]["nominal_epsilon"]) == (0.111, 0.222)
    # A task-free record has absent task summaries, not zero-valued ones.
    assert first["scores"]["nominal_task"] is None and first["task_samples"] is None
    assert first["score_kind"] == "epsilon"
    assert second["scores"]["nominal_task"] == 1.5 and second["score_kind"] == "task_wrench_capacity"
    assert scene["source"]["friction_samples"] == [0.4, 0.8]


# --------------------------------------------------------------- HTML
def _html(tmp_path, payload=None, **kwargs):
    v = viewer()
    scene = v.build_scene(v.load_planner_records(payload or planner_payload()), **kwargs)
    out = v.write_html(scene, tmp_path / "out" / "grasps.html")
    return scene, out.read_text(encoding="utf-8")


def _embedded(text):
    match = re.search(r'<script type="application/json" id="grasp-viewer-data">(.*?)</script>', text, re.S)
    assert match
    return json.loads(match.group(1))


def test_html_is_self_contained_and_escapes_record_text(tmp_path):
    payload = planner_payload()
    hostile = '</script><script>alert("x")</script><img src=x onerror=alert(1)>'
    payload["candidates"][0]["grasp_id"] = hostile
    scene, text = _html(tmp_path, payload)
    assert hostile not in text
    assert "<script src" not in text.lower()
    assert not re.search(r"""(src|href)\s*=\s*["']?https?:""", text, re.I)
    assert "import(" not in text and "fetch(" not in text
    data = _embedded(text)
    assert data["candidates"][0]["grasp_id"] == hostile
    assert data == json.loads(json.dumps(scene))
    for label in ("Native GraspIt! epsilon", "Recomputed epsilon, nominal closure"):
        assert any(f["label"] == label for f in data["score_fields"])


def test_html_supplies_an_inline_favicon(tmp_path):
    # An explicit inline icon prevents the browser's implicit favicon.ico load.
    from html.parser import HTMLParser

    class Links(HTMLParser):
        def __init__(self):
            super().__init__()
            self.links = []

        def handle_starttag(self, tag, attrs):
            if tag == "link":
                self.links.append(dict(attrs))

    _, text = _html(tmp_path)
    parser = Links()
    parser.feed(text)
    assert any(link.get("rel") == "icon" and link.get("href", "").startswith("data:")
               for link in parser.links)
    assert all(link.get("href", "").startswith("data:") for link in parser.links)


def _run_viewer_js(tmp_path, parts, setup, check):
    """Run the shipped pure JS functions without a browser or WebGL dependency."""
    node = shutil.which("node")
    if node is None:
        pytest.skip("node is not installed")
    from graspit_python_wrapper._viewer_html import TEMPLATE
    script = re.search(r"<script>(.*?)</script>", TEMPLATE, re.S).group(1)
    sections = [script[script.index(start):script.index(end)] for start, end in parts]
    path = tmp_path / "functions.js"
    path.write_text(setup + "\n" + "\n".join(sections) + "\n" + check)
    result = subprocess.run([node, str(path)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    return json.loads(result.stdout)


@pytest.mark.parametrize("half,with_object,selected,aspect", [
    (2.5, True, 0, 1.5),   # clipping of a hand around a 5-mm object
    (0.25, True, 0, 0.5),  # the fit distance must survive the zoom clamp
    (2.5, False, 1, 0.5),  # later candidates must not use the first one's radius
])
def test_camera_fit_keeps_all_grasp_vertices_inside_the_frustum(tmp_path, half, with_object, selected, aspect):
    v = viewer()
    hand = v.load_hand_model(write_hand(tmp_path / "hand"))
    payload = planner_payload()
    payload["candidates"][0].update(T_object_hand_mm=np.eye(4).tolist(), contacts=[])
    payload["candidates"][1].update(
        T_object_hand_mm=_pose(np.eye(3), [10000, -20000, 1000]).tolist(), contacts=[])
    records = v.load_planner_records(payload)
    obj = None
    if with_object:
        xml = write_object(tmp_path / "object")
        vertices, faces = _box([half] * 3)
        _write_off(xml.with_suffix(".off"), vertices, faces)
        obj = v.load_object_model(xml)
    scene = v.build_scene(records, hand=hand, object_model=obj)
    setup = (f"const DATA = {json.dumps(scene)}; const CANDIDATES = DATA.candidates;\n"
             f"let current = {selected}; const show = {{object: !!DATA.object, points: false}};\n"
             f"const canvas = {{clientWidth: {aspect * 600}, clientHeight: 600}};\n"
             "const camera = {target:[0,0,0], distance:300, azimuth:-0.95, elevation:0.42, up:'z', fov:Math.PI*40/180};\n"
             "const requestRender = () => {};\n")
    result = _run_viewer_js(tmp_path, [
        ("  const add =", "  // ------------------------------------------------------------------ state"),
        ("  function mergeBox(", "  // ------------------------------------------------------------------ WebGL"),
        ("  function upVector(", "  function pan("),
    ], setup, """
fit();
const views = [];
for (const [azimuth, elevation] of [[-0.95,0.42], [0,0], [1.3,-0.4], [-1.3,0]]) {
  camera.azimuth = azimuth; camera.elevation = elevation;
  const m = matrices();
  views.push({view:Array.from(m.view), projection:Array.from(m.projection)});
}
console.log(JSON.stringify(views));
""")
    vertices = np.vstack(v.hand_vertices_object_mm(hand, records.records[selected])
                         + ([] if obj is None else [obj.mesh.vertices_mm]))
    homogeneous = np.column_stack([vertices, np.ones(len(vertices))])
    for matrices in result:
        view = np.array(matrices["view"]).reshape(4, 4, order="F")
        projection = np.array(matrices["projection"]).reshape(4, 4, order="F")
        clip = homogeneous @ view.T @ projection.T
        assert np.all(clip[:, 3] > 0), "fit left geometry behind the camera"
        assert np.all(np.abs(clip[:, :3]) <= clip[:, 3, None] * (1 + 1e-5)), "fit clipped grasp geometry"


def test_task_samples_render_without_epsilon_samples(tmp_path):
    payload = planner_payload()
    payload["candidates"][1].pop("epsilon_samples")
    scene = viewer().build_scene(viewer().load_planner_records(payload), rows=[1])
    # A minimal DOM adapter retains the actual generated table and text. No
    # renderer functions or table construction are replaced by spies.
    result = _run_viewer_js(tmp_path, [
        ("  function el(", "  // ---------------------------------------------------------------- vectors"),
        ("  function sampleTable(", "  function renderPose("),
    ], """
class Element {
  constructor(tag) { this.tag = tag; this.children = []; this.style = {}; }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute(key, value) { this[key] = value; }
}
const box = new Element('div');
const document = {createElement: tag => new Element(tag), getElementById: () => box};
""" + f"const SOURCE = {json.dumps(scene['source'])};\n"
         + f"const candidate = {json.dumps(scene['candidates'][0])};\n",
         "renderSamples(candidate); console.log(JSON.stringify(box));")

    def elements(node):
        if isinstance(node, dict):
            yield node
            for child in node["children"]:
                yield from elements(child)

    assert all(isinstance(child, dict) for child in result["children"])
    tables = [node for node in elements(result) if node["tag"] == "table"]
    assert len(tables) == 1
    caption = next(node for node in elements(tables[0]) if node["tag"] == "caption")
    assert "task wrench capacity" in "".join(caption["children"])
    cells = [node["children"] for node in elements(tables[0]) if node["tag"] == "td"]
    assert cells == [["1.000"], ["1.500"], ["2.000"], ["2.500"]]


def test_embedded_viewer_script_is_valid_javascript(tmp_path):
    node = shutil.which("node")
    if node is None:
        pytest.skip("node is not installed")
    _, text = _html(tmp_path)
    scripts = re.findall(r"<script>(.*?)</script>", text, re.S)
    assert len(scripts) == 1
    js = tmp_path / "viewer.js"
    js.write_text(scripts[0])
    result = subprocess.run([node, "--check", str(js)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


def test_cli_writes_html_and_rejects_bad_input(tmp_path):
    robot = write_hand(tmp_path / "hand")
    obj = write_object(tmp_path / "object")
    source = tmp_path / "candidates.json"
    source.write_text(json.dumps(planner_payload()))
    out = tmp_path / "view.html"
    env = dict(os.environ, PYTHONPATH=str(REPO))
    ok = subprocess.run([sys.executable, "-m", "graspit_py.viewer", str(source), "--robot", str(robot),
                         "--object", str(obj), "--out", str(out), "--rows", "1,0"],
                        capture_output=True, text=True, env=env)
    assert ok.returncode == 0, ok.stderr
    data = _embedded(out.read_text(encoding="utf-8"))
    assert [c["row"] for c in data["candidates"]] == [1, 0]
    assert data["hand"]["dof_count"] == 1 and data["object"]["kind"] == "mesh"
    assert data["source"]["sha256"] == hashlib.sha256(source.read_bytes()).hexdigest()
    # Recorded paths differ only by directory, so no model-name warning is expected.
    assert not any("differs from the recorded" in w for w in data["warnings"])
    bad = subprocess.run([sys.executable, "-m", "graspit_py.viewer", str(source), "--robot",
                          str(write_hand(tmp_path / "b", dof_type="b")), "--out", str(tmp_path / "b.html")],
                         capture_output=True, text=True, env=env)
    assert bad.returncode == 2 and "breakaway" in bad.stderr
    assert not (tmp_path / "b.html").exists()


def test_viewer_import_is_lazy():
    code = ("import sys, graspit_py.viewer\n"
            "bad = [m for m in ('graspit_python_wrapper.core._bindings', 'graspit_python_wrapper.core.bindings',"
            " 'mujoco', 'scipy', 'plotly', 'trimesh') if m in sys.modules]\n"
            "assert not bad, bad\n")
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                            env=dict(os.environ, PYTHONPATH=str(REPO)))
    assert result.returncode == 0, result.stderr


# ------------------------------------------------ public example input
def test_public_leap_example_archive(tmp_path):
    if not LEAP_EXAMPLE.is_file():
        pytest.skip("public LEAP example archive is not in this checkout")
    before = hashlib.sha256(LEAP_EXAMPLE.read_bytes()).hexdigest()
    with zipfile.ZipFile(LEAP_EXAMPLE) as archive:
        archive.extractall(tmp_path)
    from graspit_py.dataset import load_dataset
    arrays = load_dataset(tmp_path / "ycb_mustard_bottle.npz").arrays
    v = viewer()
    scene = v.build_scene(v.load_records(tmp_path / "ycb_mustard_bottle.npz"))
    assert scene["hand"] is None and scene["object"] is None
    points = _decode(scene["object_points"]["positions_f32"], "<f4").reshape(-1, 3)
    np.testing.assert_allclose(points, arrays["object_pointcloud_m"] * 1000, rtol=1e-6, atol=1e-4)
    assert len(scene["candidates"]) == len(arrays["grasp_ids"]) == 24
    offsets = arrays["contact_offsets"]
    for i, c in enumerate(scene["candidates"]):
        assert c["row"] == i and c["grasp_id"] == arrays["grasp_ids"][i]
        np.testing.assert_allclose(c["contacts_mm"], arrays["contact_positions_m"][offsets[i]:offsets[i + 1]] * 1000,
                                   rtol=0, atol=1e-9)
        np.testing.assert_allclose(np.asarray(c["T_object_hand_mm"])[:3, 3],
                                   arrays["T_object_hand_m"][i, :3, 3] * 1000, rtol=0, atol=1e-9)
        np.testing.assert_array_equal(np.asarray(c["T_object_hand_mm"])[:3, :3], arrays["T_object_hand_m"][i, :3, :3])
        assert c["scores"]["native_epsilon"] == arrays["native_epsilon"][i]
        assert c["scores"]["nominal_epsilon"] == arrays["nominal_epsilon"][i]
        b, e = arrays["epsilon_sample_offsets"][i:i + 2]
        np.testing.assert_array_equal(c["epsilon_samples"],
                                      arrays["epsilon_samples"][b:e].reshape(arrays["epsilon_sample_shapes"][i]))
    assert scene["source"]["dof_names"] == arrays["dof_names"].tolist()
    out = v.write_html(scene, tmp_path / "leap.html")
    assert _embedded(out.read_text(encoding="utf-8"))["source"]["hand_id"] == "leap"
    assert hashlib.sha256(LEAP_EXAMPLE.read_bytes()).hexdigest() == before


def test_example_script_selects_rows_by_native_epsilon(tmp_path):
    if not LEAP_EXAMPLE.is_file():
        pytest.skip("public LEAP example archive is not in this checkout")
    with zipfile.ZipFile(LEAP_EXAMPLE) as archive:
        archive.extractall(tmp_path)
    out = tmp_path / "top.html"
    result = subprocess.run([sys.executable, str(REPO / "examples" / "visualization" / "view_archive.py"),
                             str(tmp_path / "ycb_mustard_bottle.npz"), str(out), "--top", "3"],
                            capture_output=True, text=True, env=dict(os.environ, PYTHONPATH=str(REPO)))
    assert result.returncode == 0, result.stderr
    from graspit_py.dataset import load_dataset
    native = load_dataset(tmp_path / "ycb_mustard_bottle.npz").arrays["native_epsilon"]
    data = _embedded(out.read_text(encoding="utf-8"))
    assert [c["row"] for c in data["candidates"]] == np.argsort(-native, kind="stable")[:3].tolist()
    assert [c["scores"]["native_epsilon"] for c in data["candidates"]] == sorted(native, reverse=True)[:3]


@pytest.mark.parametrize('present, expected_labels, expected_groups, expected_values', [
    ({'native_epsilon': 0.0, 'epsilon_cvar': 0.0, 'score': -0.2},
     ['Native GraspIt! epsilon', 'Recomputed epsilon, lower-tail mean, tail mass 0.5',
      'Planner ranking score', 'score_kind'], 3, ['0', '0', '-0.2000', 'epsilon']),
    ({'score': 0.0}, ['Planner ranking score', 'score_kind'], 1, ['0', 'epsilon']),
])
def test_quality_panel_shows_available_labels_and_retains_zero(tmp_path, present, expected_labels,
                                                              expected_groups, expected_values):
    scene = viewer().build_scene(viewer().load_planner_records(planner_payload()), rows=[0])
    candidate = scene['candidates'][0]
    candidate['scores'] = dict.fromkeys(candidate['scores'])
    candidate['scores'].update(present)
    result = _run_viewer_js(tmp_path, [
        ('  function el(', '  // ---------------------------------------------------------------- vectors'),
        ('  function definitionList(', '  function sampleTable('),
    ], '''
class Element {
  constructor(tag) { this.tag = tag; this.children = []; this.style = {}; }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute(key, value) { this[key] = value; }
}
const box = new Element('div');
const document = {createElement: tag => new Element(tag), getElementById: () => box};
const SOURCE = {tail_mass: 0.5};
''' + f"const FIELDS = {json.dumps(scene['score_fields'])};\n"
    + f"const candidate = {json.dumps(candidate)};\n",
    'renderQuality(candidate); console.log(JSON.stringify(box));')

    def elements(node):
        if isinstance(node, dict):
            yield node
            for child in node['children']:
                yield from elements(child)

    nodes = list(elements(result))
    labels = [''.join(node['children']) for node in nodes if node['tag'] == 'dt']
    values = [node['children'][0]['children'][0] for node in nodes if node['tag'] == 'dd']
    assert labels == expected_labels
    assert values == expected_values
    assert sum(node['tag'] == 'section' for node in nodes) == expected_groups

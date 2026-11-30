# Copyright (C) 2026 Clinton Enwerem
# SPDX-License-Identifier: GPL-3.0-or-later
# See COPYRIGHT and LICENSE for the copyright and license notices.

"""Write saved grasp candidates to a self-contained interactive HTML viewer.

Run ``python -m graspit_py.viewer --help`` for the command. The viewer reads
planner JSON or a schema 1.0 NPZ/JSON archive, a GraspIt! robot XML and an
object XML with OFF meshes. It places hand links with the pure-Python DH
kinematics in :mod:`graspit_python_wrapper.kinematics`; it does not import the
native extension or run a closure. Scene coordinates are object-frame
millimeters. See ``docs/visualization.md`` for the inputs and display.
"""
from __future__ import annotations

import argparse
import base64
from dataclasses import dataclass
import hashlib
import html
import json
from pathlib import Path
import re
import sys
from typing import Mapping, Optional, Sequence
import xml.etree.ElementTree as ET

import numpy as np

from .dataset import (SCHEMA_NAME, SCORE_MEANINGS, _numeric, _sample, _text, _transform,
                      _unit_vectors, load_dataset)
from .kinematics import load_chains, link_poses

FORMAT = "graspit-py.grasp-viewer"
FORMAT_VERSION = 1
UNITS = {"length": "mm", "angle": "rad", "roll": "deg"}
SCORE_FIELDS = (
    ("native_epsilon", "Native GraspIt! epsilon", "native"),
    ("nominal_epsilon", "Recomputed epsilon, nominal closure", "recomputed"),
    ("expected_epsilon", "Recomputed epsilon, sample mean", "recomputed"),
    ("epsilon_cvar", "Recomputed epsilon, lower-tail mean", "recomputed"),
    ("nominal_task", "Recomputed task wrench capacity, nominal closure", "recomputed"),
    ("expected_task", "Recomputed task wrench capacity, sample mean", "recomputed"),
    ("score", "Planner ranking score", "ranking"),
)
_BODY_TAGS = {"material", "mass", "cog", "inertia_matrix", "geometryFile"}
_UNSUPPORTED_BODY_TAGS = {"geometryScaling", "transform"}
_DOF_TYPES = {"b": "breakaway", "c": "compliant"}


class ViewerInputError(ValueError):
    """An input the viewer cannot display without misrepresenting it."""


# ------------------------------------------------------------- geometry
@dataclass(frozen=True)
class TriangleMesh:
    """Triangles of one rigid body in its own frame (mm)."""

    name: str
    key: Optional[tuple]          # None for the palm, (chain, link) for a finger link
    vertices_mm: np.ndarray       # (V, 3) float64
    triangles: np.ndarray         # (T, 3) int64
    path: Path
    sha256: str
    ignored_tags: tuple = ()      # body XML elements the viewer does not interpret


@dataclass(frozen=True)
class HandModel:
    robot_xml: Path
    sha256: str
    chains: tuple
    dof_count: int
    meshes: tuple                 # palm first, then chains in XML order
    manifest_dof_joints: Optional[list]
    geometry_label: str


@dataclass(frozen=True)
class ObjectModel:
    object_xml: Path
    sha256: str
    mesh: TriangleMesh
    cog_mm: Optional[list]
    geometry_label: str


def _sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_off(path) -> tuple[np.ndarray, np.ndarray]:
    """Vertices (float64) and triangles (int64) of an ASCII OFF file.

    Only the plain ``OFF`` header and triangular faces are accepted; trailing
    face color values are ignored. Polygons, nonfinite coordinates and invalid
    indices raise :class:`ViewerInputError` instead of being reinterpreted.
    """
    path = Path(path)
    try:
        lines = [line.split("#", 1)[0].strip() for line in path.read_text(encoding="utf-8").splitlines()]
    except (OSError, UnicodeDecodeError) as exc:
        raise ViewerInputError(f"cannot read OFF mesh {path}: {exc}") from exc
    lines = [line for line in lines if line]
    if not lines or lines[0].split()[0] != "OFF":
        raise ViewerInputError(f"{path} must start with a plain OFF header")
    header = lines[0].split()[1:] or (lines[1].split() if len(lines) > 1 else [])
    body = lines[1:] if len(lines[0].split()) > 1 else lines[2:]
    try:
        nv, nf = int(header[0]), int(header[1])
    except (IndexError, ValueError) as exc:
        raise ViewerInputError(f"{path} has no valid vertex and face counts") from exc
    if nv < 3 or nf < 1 or len(body) < nv + nf:
        raise ViewerInputError(f"{path} declares {nv} vertices and {nf} faces but has {len(body)} data lines")
    rows = [line.split()[:3] for line in body[:nv]]
    if any(len(row) != 3 for row in rows):
        raise ViewerInputError(f"{path} has a vertex line with fewer than three coordinates")
    try:
        vertices = np.array(rows, dtype=np.float64)
    except ValueError as exc:
        raise ViewerInputError(f"{path} contains a nonnumeric vertex") from exc
    if vertices.shape != (nv, 3) or not np.isfinite(vertices).all():
        raise ViewerInputError(f"{path} must contain {nv} finite three-dimensional vertices")
    faces = []
    for k, line in enumerate(body[nv:nv + nf]):
        tokens = line.split()
        try:
            count = int(tokens[0])
            face = [int(tokens[1]), int(tokens[2]), int(tokens[3])] if count == 3 else None
        except (IndexError, ValueError) as exc:
            raise ViewerInputError(f"{path} face {k} is malformed") from exc
        if face is None:
            raise ViewerInputError(f"{path} face {k} has {count} vertices; only triangular OFF faces are supported")
        faces.append(face)
    triangles = np.asarray(faces, dtype=np.int64)
    if np.any(triangles < 0) or np.any(triangles >= nv):
        raise ViewerInputError(f"{path} has a face vertex index outside 0..{nv - 1}")
    return vertices, triangles


def _body_mesh(body_xml: Path, name: str, key) -> TriangleMesh:
    """Read a GraspIt! body XML that references one OFF geometry file."""
    try:
        root = ET.parse(body_xml).getroot()
    except (OSError, ET.ParseError) as exc:
        raise ViewerInputError(f"cannot read body XML {body_xml}: {exc}") from exc
    tags = {child.tag for child in root}
    unsupported = sorted(tags & _UNSUPPORTED_BODY_TAGS)
    if unsupported:
        raise ViewerInputError(f"{body_xml} uses {', '.join(unsupported)}, which the viewer does not apply; "
                               "write the scaled or transformed vertices into the OFF file instead")
    element = root.find("geometryFile")
    if element is None or not (element.text or "").strip():
        raise ViewerInputError(f"{body_xml} has no geometryFile")
    kind = element.get("type", "Inventor")
    if kind != "off":
        raise ViewerInputError(f"{body_xml} references {kind} geometry; the viewer reads only "
                               'geometryFile type="off" triangle meshes')
    mesh_path = body_xml.parent / element.text.strip()
    if not mesh_path.is_file():
        raise ViewerInputError(f"{body_xml} references missing geometry file {mesh_path}")
    vertices, triangles = read_off(mesh_path)
    return TriangleMesh(name, key, vertices, triangles, mesh_path, _sha256(mesh_path),
                        tuple(sorted(tags - _BODY_TAGS)))


def load_hand_model(robot_xml) -> HandModel:
    """Parse a GraspIt! robot XML with revolute DH chains and OFF link meshes.

    Link and palm XML files are resolved under ``<robot directory>/iv``, as
    GraspIt! loads them. Breakaway or compliant DOFs, other joint or link
    types, unsupported geometry and missing files raise
    :class:`ViewerInputError`.
    """
    robot_xml = Path(robot_xml)
    try:
        root = ET.parse(robot_xml).getroot()
    except (OSError, ET.ParseError) as exc:
        raise ViewerInputError(f"cannot read robot XML {robot_xml}: {exc}") from exc
    dofs = root.findall("dof")
    if not dofs:
        raise ViewerInputError(f"{robot_xml} defines no <dof> elements")
    for index, dof in enumerate(dofs):
        kind = dof.get("type", "r")
        if kind in _DOF_TYPES:
            raise ViewerInputError(
                f"{robot_xml} DOF {index} is a {_DOF_TYPES[kind]} DOF; its joint angles depend on contact "
                "history during closure and cannot be reconstructed from saved DOF values. Replay the "
                "grasp in native GraspIt! instead")
        if kind != "r":
            raise ViewerInputError(f"{robot_xml} DOF {index} has unsupported type {kind!r}")
    for ci, chain_xml in enumerate(root.findall("chain")):
        transform = chain_xml.find("transform")
        if transform is not None:
            for tag, count in (("translation", 3), ("rotationMatrix", 9)):
                element = transform.find(tag)
                if element is not None and len((element.text or "").split()) != count:
                    raise ViewerInputError(f"{robot_xml} chain {ci} {tag} must contain exactly {count} values")
    try:
        chains = load_chains(robot_xml)
    except (NotImplementedError, AttributeError, ValueError) as exc:
        raise ViewerInputError(f"{robot_xml}: unsupported kinematic chain: {exc}") from exc
    for ci, chain in enumerate(chains):
        try:
            _transform(chain.base, f"{robot_xml} chain {ci} base")
        except ValueError as exc:
            raise ViewerInputError(str(exc)) from exc
        for ji, joint in enumerate(chain.joints):
            try:
                _numeric([joint.theta_offset_deg, joint.ratio, joint.d, joint.a, joint.alpha_deg],
                         f"{robot_xml} chain {ci} joint {ji} DH parameters", (5,))
            except ValueError as exc:
                raise ViewerInputError(str(exc)) from exc
            if joint.dof >= len(dofs):
                raise ViewerInputError(f"{robot_xml} chain {ci} references DOF {joint.dof}, "
                                       f"but the robot defines {len(dofs)} DOFs")
    link_dir = robot_xml.parent / "iv"
    palm = root.find("palm")
    if palm is None or not (palm.text or "").strip():
        raise ViewerInputError(f"{robot_xml} has no <palm> body")

    def body(text, name, key):
        path = link_dir / text.strip()
        if not path.is_file():
            raise ViewerInputError(f"{robot_xml} references missing body file {path}")
        return _body_mesh(path, name, key)

    meshes = [body(palm.text, "palm", None)]
    for ci, (chain_xml, chain) in enumerate(zip(root.findall("chain"), chains)):
        links = chain_xml.findall("link")
        if len(links) != len(chain.joints):
            raise ViewerInputError(f"{robot_xml} chain {ci} has {len(chain.joints)} joints but {len(links)} links; "
                                   "the viewer requires one revolute joint per link")
        for li, link in enumerate(links):
            if link.get("dynamicJointType", "Revolute") != "Revolute":
                raise ViewerInputError(f"{robot_xml} chain {ci} link {li} uses dynamicJointType "
                                       f"{link.get('dynamicJointType')!r}; only Revolute links are supported")
            meshes.append(body(link.text or "", f"chain {ci} link {li}", (ci, li)))
    manifest_path = robot_xml.with_suffix(".json")
    manifest_dofs = None
    label = (f"GraspIt! link geometry from {robot_xml.name}: the OFF triangle meshes GraspIt! loads for "
             "collision detection and contact computation, placed by pure-Python DH forward kinematics "
             "from the saved DOF values.")
    if manifest_path.is_file():
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            manifest_dofs = list(manifest["dof_joints"])
        except (ValueError, KeyError, TypeError):
            manifest_dofs = None
        if manifest_dofs is not None:
            label += (" The adjacent manifest identifies a hand exported from MuJoCo collision geoms by "
                      "graspit_py.convert; it does not record the source or convex_hull mesh mode. "
                      "MuJoCo visual meshes are not shown.")
    return HandModel(robot_xml, _sha256(robot_xml), tuple(chains), len(dofs), tuple(meshes),
                     manifest_dofs, label)


def load_object_model(object_xml) -> ObjectModel:
    """Parse a GraspIt! graspable-body XML that references one OFF mesh."""
    object_xml = Path(object_xml)
    mesh = _body_mesh(object_xml, "object", None)
    cog = ET.parse(object_xml).getroot().findtext("cog")
    cog_mm = None
    if cog:
        try:
            cog_mm = [float(x) for x in cog.split()]
        except ValueError:
            cog_mm = None
        if cog_mm is not None and (len(cog_mm) != 3 or not np.isfinite(cog_mm).all()):
            cog_mm = None
    label = (f"GraspIt! object geometry from {object_xml.name}: the OFF triangle mesh GraspIt! loads for "
             "collision detection, in object-frame millimeters.")
    return ObjectModel(object_xml, _sha256(object_xml), mesh, cog_mm, label)


# --------------------------------------------------------------- records
@dataclass(frozen=True)
class GraspRecord:
    row: int
    grasp_id: str
    T_object_hand_mm: np.ndarray
    dofs_rad: np.ndarray
    preshape_rad: Optional[np.ndarray]
    closing_mask: Optional[list]
    contacts_mm: np.ndarray
    normals: np.ndarray
    scores: dict
    score_kind: str
    epsilon_samples: Optional[np.ndarray]
    task_samples: Optional[np.ndarray]
    approach_dir: Optional[np.ndarray]
    roll_deg: Optional[float]


@dataclass(frozen=True)
class GraspRecords:
    kind: str
    source_path: Optional[Path]
    source_sha256: Optional[str]
    records: tuple
    dof_names: Optional[list]
    friction_samples: list
    tail_mass: Optional[float]
    hand_id: Optional[str]
    object_id: Optional[str]
    mesh_scale: Optional[list]
    object_points_mm: Optional[np.ndarray]
    recorded_robot: Optional[str]
    recorded_object: Optional[str]
    model_hashes: dict


def _optional_scalar(candidate, key, row):
    value = candidate.get(key)
    if value is None:
        return None
    return float(_numeric(value, f"candidate {row} {key}", ()))


def load_planner_records(source, *, source_path=None) -> GraspRecords:
    """Validate a planning CLI payload (a mapping or a JSON file path).

    Candidate fields follow ``GraspCandidate.to_dict()``. Units must be
    millimeters and radians. Score fields and samples that are absent are
    kept as absent; they are never replaced by zeros.
    """
    digest = None
    if not isinstance(source, Mapping):
        source_path = Path(source)
        raw = source_path.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        try:
            source = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as exc:
            raise ViewerInputError(f"{source_path} is not a JSON document: {exc}") from exc
    if not isinstance(source, Mapping):
        raise ViewerInputError("planner payload must be a JSON object")
    if source.get("schema_name") == SCHEMA_NAME:
        raise ViewerInputError("this JSON file is a dataset metadata sidecar; pass its .npz archive instead")
    if not isinstance(source.get("candidates"), list):
        raise ViewerInputError("planner payload must contain a candidates list")
    units = source.get("units", {})
    if not isinstance(units, Mapping) or units.get("length", "mm") != "mm" or units.get("angle", "rad") != "rad":
        raise ViewerInputError("planner payload units must be mm and rad")
    planner = source.get("planner", {})
    if not isinstance(planner, Mapping):
        raise ViewerInputError("planner configuration must be a JSON object")
    try:
        friction = _numeric(planner.get("friction_samples", []), "friction_samples")
        if friction.ndim != 1 or np.any(friction < 0):
            raise ValueError("friction_samples must be a nonnegative vector")
        tail = planner.get("tail_mass")
        tail = None if tail is None else float(_numeric(tail, "tail_mass", ()))
    except ValueError as exc:
        raise ViewerInputError(str(exc)) from exc
    joint_map = source.get("hand_joint_map")
    names = None
    if isinstance(joint_map, Mapping) and isinstance(joint_map.get("dof_joints"), list):
        names = [str(n) for n in joint_map["dof_joints"]]
    records = []
    ndof = None
    for row, candidate in enumerate(source["candidates"]):
        if not isinstance(candidate, Mapping):
            raise ViewerInputError(f"candidate {row} must be a JSON object")
        try:
            T = _transform(candidate["T_object_hand_mm"], f"candidate {row}")
            dofs = _numeric(candidate["dofs_rad"], f"candidate {row} dofs_rad")
            if dofs.ndim != 1 or dofs.size == 0:
                raise ValueError(f"candidate {row} dofs_rad must be a nonempty vector")
            if ndof is None:
                ndof = dofs.size
            elif dofs.size != ndof:
                raise ValueError(f"candidate {row} has {dofs.size} DOF values; earlier candidates have {ndof}")
            preshape = candidate.get("preshape")
            if preshape is not None:
                preshape = _numeric(preshape, f"candidate {row} preshape", (ndof,))
            contacts = candidate["contacts"]
            if not isinstance(contacts, list):
                raise ValueError(f"candidate {row} contacts must be a list")
            positions = np.array([_numeric(c["position_mm"], "contact position_mm", (3,)) for c in contacts],
                                 dtype=np.float64).reshape(-1, 3)
            normals = np.array([_numeric(c["normal"], "contact normal", (3,)) for c in contacts],
                               dtype=np.float64).reshape(-1, 3)
            if len(normals):
                _unit_vectors(normals, f"candidate {row} contact normals")
            scores = {key: _optional_scalar(candidate, key, row) for key, _, _ in SCORE_FIELDS}
            eps = candidate.get("epsilon_samples")
            eps = None if eps is None else _sample(eps, f"candidate {row} epsilon_samples")
            if eps is not None and friction.size and eps.shape[1] != friction.size:
                raise ValueError(f"candidate {row} epsilon_samples columns must match the friction_samples count")
            task = candidate.get("task_samples")
            task = None if task is None else _sample(task, f"candidate {row} task_samples")
            if task is not None and friction.size and task.shape[1] != friction.size:
                raise ValueError(f"candidate {row} task_samples columns must match the friction_samples count")
            if task is not None and eps is not None and task.shape != eps.shape:
                raise ValueError(f"candidate {row} task_samples shape must match epsilon_samples")
            approach = candidate.get("approach_dir")
            if approach is not None:
                approach = _numeric(approach, f"candidate {row} approach_dir", (3,))
            roll = _optional_scalar(candidate, "roll_deg", row)
            closing = candidate.get("closing")
            mask = None
            if closing is not None:
                if (not isinstance(closing, list) or any(type(j) is not int or not 0 <= j < ndof for j in closing)
                        or len(set(closing)) != len(closing)):
                    raise ValueError(f"candidate {row} closing must contain unique DOF indices")
                mask = [j in closing for j in range(ndof)]
            grasp_id = candidate.get("grasp_id", f"row {row}")
            _text(grasp_id, f"candidate {row} grasp_id")
        except KeyError as exc:
            raise ViewerInputError(f"candidate {row} is missing required field {exc}") from exc
        except (TypeError, ValueError) as exc:
            raise ViewerInputError(str(exc)) from exc
        records.append(GraspRecord(
            row, grasp_id, T, dofs, preshape, mask, positions, normals, scores,
            "task_wrench_capacity" if task is not None else "epsilon", eps, task, approach, roll))
    if names is not None and ndof is not None and len(names) != ndof:
        names = None
    return GraspRecords(
        "planner-json", None if source_path is None else Path(source_path), digest, tuple(records), names,
        friction.tolist(), tail, None, None, None, None,
        source.get("robot") if isinstance(source.get("robot"), str) else None,
        source.get("object") if isinstance(source.get("object"), str) else None, {})


def load_dataset_records(npz_path, metadata_path=None) -> GraspRecords:
    """Load a schema 1.0 archive with :func:`graspit_py.dataset.load_dataset`.

    Translations, contacts and point clouds are converted from meters to
    millimeters by multiplying by 1000; rotations, normals, angles and labels
    are copied. ``mesh_scale`` is recorded and never applied again.
    """
    npz_path = Path(npz_path)
    try:
        dataset = load_dataset(npz_path, metadata_path)
    except (OSError, ValueError, KeyError) as exc:
        raise ViewerInputError(f"cannot load dataset archive {npz_path}: {exc}") from exc
    a, meta = dataset.arrays, dataset.metadata
    records = []
    contact_offsets = a["contact_offsets"]
    for i, grasp_id in enumerate(a["grasp_ids"].tolist()):
        T = a["T_object_hand_m"][i].copy()
        T[:3, 3] *= 1000.0
        begin, end = contact_offsets[i:i + 2]
        scores = {key: float(a[key][i]) for key in ("native_epsilon", "nominal_epsilon", "expected_epsilon",
                                                    "epsilon_cvar", "score")}
        for key in ("nominal_task", "expected_task"):
            scores[key] = float(a[key][i]) if a[key + "_present"][i] else None
        b, e = a["epsilon_sample_offsets"][i:i + 2]
        eps = a["epsilon_samples"][b:e].reshape(a["epsilon_sample_shapes"][i])
        task = None
        if a["task_present"][i]:
            b, e = a["task_sample_offsets"][i:i + 2]
            task = a["task_samples"][b:e].reshape(a["task_sample_shapes"][i])
        records.append(GraspRecord(
            i, grasp_id, T, a["dofs_rad"][i].copy(), a["preshape_rad"][i].copy(),
            a["closing_mask"][i].tolist(), a["contact_positions_m"][begin:end] * 1000.0,
            a["contact_normals"][begin:end].copy(), scores, str(a["score_kind"][i]), eps, task,
            a["approach_dir"][i].copy(), float(a["roll_deg"][i])))
    source = meta.get("source") if isinstance(meta.get("source"), dict) else {}
    tail = source.get("planner", {}).get("tail_mass") if isinstance(source.get("planner"), dict) else None
    points = a.get("object_pointcloud_m")
    hashes = {}
    provenance = meta.get("provenance")
    files = provenance.get("model_files") if isinstance(provenance, dict) else None
    for label, entry in (files.items() if isinstance(files, dict) else ()):
        if isinstance(entry, dict) and isinstance(entry.get("sha256"), str):
            hashes[label] = entry["sha256"]
    return GraspRecords(
        "dataset-npz", npz_path, _sha256(npz_path), tuple(records), a["dof_names"].tolist(),
        a["friction_samples"].tolist(), None if tail is None else float(tail),
        a["hand_id"].item(), a["object_id"].item(), a["mesh_scale"].tolist(),
        None if points is None else points * 1000.0,
        source.get("robot") if isinstance(source.get("robot"), str) else None,
        source.get("object") if isinstance(source.get("object"), str) else None, hashes)


def load_records(path, metadata_path=None) -> GraspRecords:
    """Dispatch on suffix: ``.json`` planner payloads, ``.npz`` dataset archives."""
    path = Path(path)
    if path.suffix == ".npz":
        return load_dataset_records(path, metadata_path)
    if path.suffix == ".json":
        if metadata_path is not None:
            raise ViewerInputError("a metadata path applies only to .npz archives")
        return load_planner_records(path)
    raise ViewerInputError(f"unsupported input suffix {path.suffix!r}; use planner .json or dataset .npz")


# ------------------------------------------------------ placement checks
def hand_link_transforms(hand: HandModel, record: GraspRecord) -> list:
    """Object-frame 4x4 transform (mm) of every hand mesh, in ``hand.meshes`` order."""
    if record.dofs_rad.size != hand.dof_count:
        raise ViewerInputError(f"row {record.row} has {record.dofs_rad.size} DOF values, but "
                               f"{hand.robot_xml.name} defines {hand.dof_count} DOFs")
    poses = link_poses(hand.chains, record.dofs_rad)
    T = record.T_object_hand_mm
    return [T.copy() if mesh.key is None else T @ poses[mesh.key] for mesh in hand.meshes]


def hand_vertices_object_mm(hand: HandModel, record: GraspRecord) -> list:
    """Object-frame vertices (mm) of every hand mesh for one record."""
    return [mesh.vertices_mm @ T[:3, :3].T + T[:3, 3]
            for mesh, T in zip(hand.meshes, hand_link_transforms(hand, record))]


def point_triangle_distances(p, a, b, c) -> np.ndarray:
    """Euclidean distance from point ``p`` to each triangle ``(a[i], b[i], c[i])``.

    Vectorized closest-point regions from Ericson, *Real-Time Collision
    Detection*, section 5.1.5. Degenerate triangles use their nearest vertex.
    """
    p = np.asarray(p, float)
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = p - b
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = p - c
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        denom = va + vb + vc
        closest = a + ab * (vb / denom)[:, None] + ac * (vc / denom)[:, None]
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        closest = np.where(((va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0))[:, None], b + (c - b) * w[:, None], closest)
        w = d2 / (d2 - d6)
        closest = np.where(((vb <= 0) & (d2 >= 0) & (d6 <= 0))[:, None], a + ac * w[:, None], closest)
        closest = np.where(((d6 >= 0) & (d5 <= d6))[:, None], c, closest)
        v = d1 / (d1 - d3)
        closest = np.where(((vc <= 0) & (d1 >= 0) & (d3 <= 0))[:, None], a + ab * v[:, None], closest)
        closest = np.where(((d3 >= 0) & (d4 <= d3))[:, None], b, closest)
        closest = np.where(((d1 <= 0) & (d2 <= 0))[:, None], a, closest)
        distance = np.linalg.norm(closest - p, axis=1)
    nearest_vertex = np.min(np.linalg.norm(np.stack([a, b, c]) - p, axis=2), axis=0)
    return np.where(np.isfinite(distance), distance, nearest_vertex)


def contact_hand_distances_mm(hand: HandModel, record: GraspRecord) -> np.ndarray:
    """Distance (mm) from each saved contact to the reconstructed hand triangles.

    A mesh is skipped only when the distance to its bounding sphere already
    exceeds the nearest triangle found, so the result is exact.
    """
    transforms = hand_link_transforms(hand, record)
    spheres = []
    for mesh in hand.meshes:
        center = 0.5 * (mesh.vertices_mm.min(axis=0) + mesh.vertices_mm.max(axis=0))
        spheres.append((center, float(np.linalg.norm(mesh.vertices_mm - center, axis=1).max())))
    corners = {}
    out = np.full(len(record.contacts_mm), np.inf)
    for i, point in enumerate(record.contacts_mm):
        local = [(point - T[:3, 3]) @ T[:3, :3] for T in transforms]     # contact in each mesh frame
        lower = [max(0.0, float(np.linalg.norm(q - c)) - r) for q, (c, r) in zip(local, spheres)]
        for k in np.argsort(lower, kind="stable"):
            if lower[k] >= out[i]:
                break
            if k not in corners:
                mesh = hand.meshes[k]
                corners[k] = tuple(mesh.vertices_mm[mesh.triangles[:, j]] for j in range(3))
            out[i] = min(out[i], float(point_triangle_distances(local[k], *corners[k]).min()))
    return out


# ----------------------------------------------------------------- scene
def _f32(array) -> str:
    return base64.b64encode(np.ascontiguousarray(array, dtype="<f4").tobytes()).decode("ascii")


def _u32(array) -> str:
    return base64.b64encode(np.ascontiguousarray(array, dtype="<u4").tobytes()).decode("ascii")


def _bounds(vertices) -> list:
    return [np.min(vertices, axis=0).tolist(), np.max(vertices, axis=0).tolist()]


def _mesh_payload(mesh: TriangleMesh) -> dict:
    return {"name": mesh.name, "link": None if mesh.key is None else list(mesh.key),
            "file": str(mesh.path), "sha256": mesh.sha256,
            "vertex_count": len(mesh.vertices_mm), "triangle_count": len(mesh.triangles),
            "positions_f32": _f32(mesh.vertices_mm), "indices_u32": _u32(mesh.triangles),
            "bounds_mm": _bounds(mesh.vertices_mm)}


def _matrix(value):
    return None if value is None else np.asarray(value).tolist()


def _compare_hash(label, supplied, records, checks, warnings):
    recorded = records.model_hashes.get(label)
    if recorded is None:
        return
    if recorded == supplied:
        checks.append(f"The supplied {label} file matches the archive provenance SHA-256.")
    else:
        warnings.append(f"The supplied {label} file SHA-256 differs from the archive provenance record "
                        f"({recorded[:12]}...); confirm that it is the model used to generate the records.")


def build_scene(records: GraspRecords, *, hand: Optional[HandModel] = None,
                object_model: Optional[ObjectModel] = None, rows: Optional[Sequence[int]] = None,
                normal_length_mm: Optional[float] = None, contact_tolerance_mm: float = 1.0,
                title: Optional[str] = None) -> dict:
    """Assemble the JSON scene embedded in the HTML viewer.

    ``rows`` selects zero-based source rows in the given order (default: all).
    Each candidate keeps its own pose, contacts, scores and samples. With a
    hand model, every record must have the robot's DOF count; each saved
    contact's distance to the reconstructed hand triangles is reported, and a
    distance above ``contact_tolerance_mm`` adds a warning.
    """
    selected = list(range(len(records.records))) if rows is None else [int(r) for r in rows]
    if len(set(selected)) != len(selected) or any(not 0 <= r < len(records.records) for r in selected):
        raise ViewerInputError(f"rows must be unique indices in 0..{len(records.records) - 1}")
    if normal_length_mm is not None and not (np.isfinite(normal_length_mm) and normal_length_mm > 0):
        raise ViewerInputError("normal_length_mm must be positive")
    if not (np.isfinite(contact_tolerance_mm) and contact_tolerance_mm >= 0):
        raise ViewerInputError("contact_tolerance_mm must be nonnegative")
    checks, warnings, notes = [], [], []
    names = records.dof_names
    if hand is not None:
        bad = [r.row for r in records.records if r.dofs_rad.size != hand.dof_count]
        if bad:
            raise ViewerInputError(f"{hand.robot_xml.name} defines {hand.dof_count} DOFs, but row {bad[0]} has "
                                   f"{records.records[bad[0]].dofs_rad.size} DOF values")
        checks.append(f"{hand.robot_xml.name} defines {hand.dof_count} rigid DOFs; every record has "
                      f"{hand.dof_count} DOF values.")
        if names is not None and hand.manifest_dof_joints is not None and names != hand.manifest_dof_joints:
            warnings.append("The record DOF names differ from the adjacent hand manifest dof_joints "
                            f"{hand.manifest_dof_joints}; confirm the coordinate order.")
        if names is None and hand.manifest_dof_joints is not None and len(hand.manifest_dof_joints) == hand.dof_count:
            names = hand.manifest_dof_joints
        _compare_hash("hand", hand.sha256, records, checks, warnings)
        if records.recorded_robot and Path(records.recorded_robot).name != hand.robot_xml.name:
            warnings.append(f"The supplied robot XML name {hand.robot_xml.name!r} differs from the recorded "
                            f"robot path {records.recorded_robot!r}.")
    else:
        notes.append("Hand geometry was not supplied; the palm (hand-base) frame is drawn at each "
                     "T_object_hand without a hand surface.")
    if object_model is not None:
        _compare_hash("object", object_model.sha256, records, checks, warnings)
        _compare_hash("object_mesh", object_model.mesh.sha256, records, checks, warnings)
        if records.recorded_object and Path(records.recorded_object).name != object_model.object_xml.name:
            warnings.append(f"The supplied object XML name {object_model.object_xml.name!r} differs from the "
                            f"recorded object path {records.recorded_object!r}.")
    elif records.object_points_mm is None:
        notes.append("Object geometry was not supplied.")
    if records.mesh_scale is not None:
        notes.append(f"The archive records mesh_scale {records.mesh_scale}, which was already applied to the "
                     "model files; the viewer has not reapplied it.")
    meshes = ([] if hand is None else list(hand.meshes)) + ([] if object_model is None else [object_model.mesh])
    ignored = sorted({tag for mesh in meshes for tag in mesh.ignored_tags})
    if ignored:
        notes.append(f"Body XML elements not interpreted by the viewer: {', '.join(ignored)}.")
    notes.append("Contacts are the saved nominal contacts in the object frame. Normals point into the object; "
                 "each arrow ends at its contact.")
    notes.append("Execution-error closures are represented only by their quality samples; the source records "
                 "do not contain the sampled hand poses or contact sets, so the viewer does not draw them.")
    candidates = []
    for row in selected:
        record = records.records[row]
        entry = {
            "row": record.row, "grasp_id": record.grasp_id,
            "T_object_hand_mm": record.T_object_hand_mm.tolist(),
            "link_transforms_mm": None, "dofs_rad": record.dofs_rad.tolist(),
            "preshape_rad": _matrix(record.preshape_rad), "closing_mask": record.closing_mask,
            "approach_dir": _matrix(record.approach_dir), "roll_deg": record.roll_deg,
            "contacts_mm": record.contacts_mm.tolist(), "contact_normals": record.normals.tolist(),
            "contact_hand_distance_mm": None, "scores": dict(record.scores), "score_kind": record.score_kind,
            "epsilon_samples": _matrix(record.epsilon_samples), "task_samples": _matrix(record.task_samples),
        }
        if hand is not None:
            entry["link_transforms_mm"] = [T.tolist() for T in hand_link_transforms(hand, record)]
            if len(record.contacts_mm):
                distances = contact_hand_distances_mm(hand, record)
                entry["contact_hand_distance_mm"] = distances.tolist()
                worst = int(np.argmax(distances))
                if distances[worst] > contact_tolerance_mm:
                    warnings.append(f"Source row {record.row}: saved contact {worst} lies "
                                    f"{distances[worst]:.3g} mm from the reconstructed hand surface "
                                    f"(viewer tolerance {contact_tolerance_mm:g} mm). Check that the robot XML "
                                    "and DOF order match the records.")
        candidates.append(entry)
    if hand is not None and candidates:
        checks.append("Contact-to-hand distances use the reconstructed link triangles; they are a consistency "
                      "check of the inputs, not a GraspIt! contact computation.")
    fields = [{"key": key, "label": label, "group": group, "meaning": SCORE_MEANINGS[key]}
              for key, label, group in SCORE_FIELDS]
    source_name = records.source_path.name if records.source_path is not None else "planner payload"
    scene = {
        "format": FORMAT, "format_version": FORMAT_VERSION,
        "title": title or f"Grasp candidates: {source_name}",
        "units": dict(UNITS),
        "source": {
            "kind": records.kind, "path": None if records.source_path is None else str(records.source_path),
            "sha256": records.source_sha256, "hand_id": records.hand_id, "object_id": records.object_id,
            "recorded_robot": records.recorded_robot, "recorded_object": records.recorded_object,
            "mesh_scale": records.mesh_scale, "friction_samples": records.friction_samples,
            "tail_mass": records.tail_mass, "dof_names": names, "record_count": len(records.records),
        },
        "score_fields": fields,
        "hand": None, "object": None, "object_points": None,
        "candidates": candidates,
        "display": {"normal_length_mm": normal_length_mm, "contact_tolerance_mm": contact_tolerance_mm},
        "checks": checks, "warnings": warnings, "notes": notes,
    }
    if hand is not None:
        scene["hand"] = {"robot_xml": str(hand.robot_xml), "sha256": hand.sha256, "label": hand.geometry_label,
                         "dof_count": hand.dof_count, "meshes": [_mesh_payload(m) for m in hand.meshes]}
    if object_model is not None:
        scene["object"] = {"kind": "mesh", "object_xml": str(object_model.object_xml),
                           "sha256": object_model.sha256, "label": object_model.geometry_label,
                           "cog_mm": object_model.cog_mm, **_mesh_payload(object_model.mesh)}
    if records.object_points_mm is not None:
        points = records.object_points_mm
        scene["object_points"] = {
            "label": "Object-frame surface samples from the archive field object_pointcloud_m, shown in mm.",
            "count": len(points), "positions_f32": _f32(points),
            "bounds_mm": _bounds(points) if len(points) else None}
    return scene


def render_html(scene: dict) -> str:
    """Return the standalone HTML document for a scene from :func:`build_scene`."""
    from ._viewer_html import TEMPLATE
    data = json.dumps(scene, allow_nan=False, separators=(",", ":"))
    # Keep record text inert inside the data block; JSON.parse restores it.
    data = data.replace("<", "\\u003c").replace(">", "\\u003e").replace("&", "\\u0026")
    values = {"@@TITLE@@": html.escape(scene["title"]), "@@DATA@@": data}
    # One pass, so placeholder text inside the data or title is never substituted.
    return re.sub("@@TITLE@@|@@DATA@@", lambda match: values[match.group(0)], TEMPLATE)


def write_html(scene: dict, path) -> Path:
    """Write :func:`render_html` output to ``path`` and return the path."""
    path = Path(path)
    if path.suffix.lower() not in (".html", ".htm"):
        raise ViewerInputError("the output path must end in .html")
    text = render_html(scene)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    return path


# ------------------------------------------------------------------- CLI
def _rows(text):
    try:
        return [int(x) for x in text.split(",") if x.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("--rows takes comma-separated zero-based integers") from exc


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m graspit_py.viewer",
        description="Write saved grasp candidates and their GraspIt! hand/object geometry to a "
                    "self-contained interactive HTML file. No native GraspIt! build is required.")
    parser.add_argument("input", type=Path, help="planner JSON payload or schema 1.0 dataset .npz")
    parser.add_argument("--out", type=Path, required=True, help="output .html file")
    parser.add_argument("--robot", type=Path, help="GraspIt! robot XML with OFF link meshes under iv/")
    parser.add_argument("--object", type=Path, help="GraspIt! object XML with an OFF mesh")
    parser.add_argument("--metadata", type=Path, help="dataset JSON sidecar (default: same stem as the .npz)")
    parser.add_argument("--rows", type=_rows, help="comma-separated zero-based source rows to include, in order")
    parser.add_argument("--normal-length-mm", type=float, help="drawn length of contact normal arrows")
    parser.add_argument("--contact-tolerance-mm", type=float, default=1.0,
                        help="contact-to-hand distance above which a warning is shown (default: 1.0)")
    parser.add_argument("--title", help="page title")
    args = parser.parse_args(argv)
    try:
        records = load_records(args.input, args.metadata)
        hand = load_hand_model(args.robot) if args.robot else None
        obj = load_object_model(args.object) if args.object else None
        scene = build_scene(records, hand=hand, object_model=obj, rows=args.rows,
                            normal_length_mm=args.normal_length_mm,
                            contact_tolerance_mm=args.contact_tolerance_mm, title=args.title)
        out = write_html(scene, args.out)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    for warning in scene["warnings"]:
        print(f"warning: {warning}", file=sys.stderr)
    print(f"Wrote {out} with {len(scene['candidates'])} candidates")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

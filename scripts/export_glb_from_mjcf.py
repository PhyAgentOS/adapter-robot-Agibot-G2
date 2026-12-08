#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Export Agibot G2 MuJoCo scene (`scene.xml`) to a glTF 2.0 binary (`assets/glb/g2.glb`).

Uses MuJoCo's compiled mesh geometry & world transforms directly (zero external
3D conversion libraries required), converting MuJoCo's Z-up world coordinates into
standard glTF 2.0 Y-up coordinates (`(x, y, z) -> (x, z, -y)`) with the robot
resting at `y = 0` in its standby pose.
"""

from __future__ import annotations

import json
import struct
import sys
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_DEFAULT_STANDBY_POSE,
)

SCENE_XML = REPO_ROOT / "assets" / "mjcf" / "g2_mujoco" / "scene.xml"
OUT_GLB = REPO_ROOT / "assets" / "glb" / "g2.glb"

OMNIPICKER_MIMICS = (
    ("idx32_gripper_l_inner_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx33_gripper_l_inner_joint4", "idx31_gripper_l_inner_joint1", 0.25),
    ("idx39_gripper_l_inner_joint0", "idx31_gripper_l_inner_joint1", -0.7),
    ("idx41_gripper_l_outer_joint1", "idx31_gripper_l_inner_joint1", -1.0),
    ("idx42_gripper_l_outer_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx43_gripper_l_outer_joint4", "idx31_gripper_l_inner_joint1", -0.25),
    ("idx49_gripper_l_outer_joint0", "idx31_gripper_l_inner_joint1", 0.7),
    ("idx72_gripper_r_inner_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx73_gripper_r_inner_joint4", "idx71_gripper_r_inner_joint1", 0.25),
    ("idx79_gripper_r_inner_joint0", "idx71_gripper_r_inner_joint1", -0.7),
    ("idx81_gripper_r_outer_joint1", "idx71_gripper_r_inner_joint1", -1.0),
    ("idx82_gripper_r_outer_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx83_gripper_r_outer_joint4", "idx71_gripper_r_inner_joint1", -0.25),
    ("idx89_gripper_r_outer_joint0", "idx71_gripper_r_inner_joint1", 0.7),
)

# Proper right-handed rotation from MuJoCo Z-up to glTF 2.0 Y-up:
# (x, y, z)_mj -> (x, z, -y)_gltf  (det = +1, preserves triangle winding)
R_ZUP_TO_YUP = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)


def _compute_vertex_normals(verts: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Compute area-weighted smooth unit normals per vertex."""
    normals = np.zeros_like(verts, dtype=np.float64)
    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    np.add.at(normals, faces[:, 0], fn)
    np.add.at(normals, faces[:, 1], fn)
    np.add.at(normals, faces[:, 2], fn)
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    safe = np.where(lengths > 1e-12, lengths, 1.0)
    normals = normals / safe
    # Fallback for any degenerate vertices
    deg = (lengths[:, 0] <= 1e-12)
    if np.any(deg):
        normals[deg] = np.array([0.0, 1.0, 0.0])
    return normals.astype(np.float32)


def _pad4(buf: bytearray, pad_byte: bytes = b"\x00") -> None:
    rem = len(buf) % 4
    if rem:
        buf.extend(pad_byte * (4 - rem))


def export_glb(scene_xml: Path = SCENE_XML, out_glb: Path = OUT_GLB) -> dict[str, Any]:
    model = mujoco.MjModel.from_xml_path(str(scene_xml))
    data = mujoco.MjData(model)

    # Set clean standby pose with slightly open OmniPickers
    pose = dict(AGIBOT_G2_DEFAULT_STANDBY_POSE)
    pose["idx31_gripper_l_inner_joint1"] = -0.35
    pose["idx71_gripper_r_inner_joint1"] = -0.35
    for i, jname in enumerate(AGIBOT_G2_ACTUATOR_ORDER):
        val = float(pose[jname])
        data.ctrl[i] = val
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"item_1/{jname}")
        data.qpos[model.jnt_qposadr[jid]] = val
    for slave, master, mult in OMNIPICKER_MIMICS:
        m_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"item_1/{master}")
        s_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"item_1/{slave}")
        data.qpos[model.jnt_qposadr[s_jid]] = mult * data.qpos[model.jnt_qposadr[m_jid]]
    mujoco.mj_forward(model, data)

    bin_buf = bytearray()
    buffer_views: list[dict[str, Any]] = []
    accessors: list[dict[str, Any]] = []
    materials: list[dict[str, Any]] = []
    mat_index_map: dict[int, int] = {}
    meshes: list[dict[str, Any]] = []
    mesh_nodes: list[dict[str, Any]] = []

    def _get_material_idx(mat_id: int, geom_rgba: np.ndarray) -> int:
        key = int(mat_id)
        if key in mat_index_map:
            return mat_index_map[key]
        if mat_id >= 0:
            rgba = [float(x) for x in model.mat_rgba[mat_id]]
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MATERIAL, mat_id) or f"mat_{mat_id}"
            shin = float(model.mat_shininess[mat_id])
            roughness = float(np.clip(1.0 - 0.6 * shin, 0.25, 0.90))
            metallic = 0.25 if "silver" in name or "metal" in name else 0.05
        else:
            rgba = [float(x) for x in geom_rgba]
            name = f"geom_mat_{len(materials)}"
            roughness = 0.55
            metallic = 0.05
        idx = len(materials)
        materials.append(
            {
                "name": name,
                "pbrMetallicRoughness": {
                    "baseColorFactor": rgba,
                    "roughnessFactor": roughness,
                    "metallicFactor": metallic,
                },
                "alphaMode": "OPAQUE",
                "doubleSided": False,
            }
        )
        mat_index_map[key] = idx
        return idx

    def _append_buffer_view(raw: bytes, target: int) -> int:
        _pad4(bin_buf)
        offset = len(bin_buf)
        bin_buf.extend(raw)
        bv_idx = len(buffer_views)
        buffer_views.append(
            {
                "buffer": 0,
                "byteOffset": offset,
                "byteLength": len(raw),
                "target": target,
            }
        )
        return bv_idx

    global_min = np.array([np.inf, np.inf, np.inf], dtype=np.float64)
    global_max = np.array([-np.inf, -np.inf, -np.inf], dtype=np.float64)
    total_verts = 0
    total_tris = 0

    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        if model.geom_group[g] != 2:  # Export visual meshes only (exclude hidden convex hulls)
            continue

        mesh_id = int(model.geom_dataid[g])
        if mesh_id < 0:
            continue

        v_adr = int(model.mesh_vertadr[mesh_id])
        v_num = int(model.mesh_vertnum[mesh_id])
        f_adr = int(model.mesh_faceadr[mesh_id])
        f_num = int(model.mesh_facenum[mesh_id])
        if v_num == 0 or f_num == 0:
            continue

        local_verts = model.mesh_vert[v_adr : v_adr + v_num].astype(np.float64)
        faces = model.mesh_face[f_adr : f_adr + f_num].astype(np.uint32)

        # Transform local mesh vertices -> MuJoCo world -> glTF 2.0 Y-up
        pos = data.geom_xpos[g].astype(np.float64)
        rot = data.geom_xmat[g].reshape(3, 3).astype(np.float64)
        world_mj = (local_verts @ rot.T) + pos
        world_gltf = (world_mj @ R_ZUP_TO_YUP.T).astype(np.float32)

        normals_gltf = _compute_vertex_normals(world_gltf.astype(np.float64), faces)

        v_min = world_gltf.min(axis=0).astype(float).tolist()
        v_max = world_gltf.max(axis=0).astype(float).tolist()
        global_min = np.minimum(global_min, world_gltf.min(axis=0))
        global_max = np.maximum(global_max, world_gltf.max(axis=0))
        total_verts += v_num
        total_tris += f_num

        # Pack POSITION (VEC3 float32), NORMAL (VEC3 float32), INDICES (SCALAR uint32)
        pos_bv = _append_buffer_view(world_gltf.tobytes(), target=34962)  # ARRAY_BUFFER
        pos_acc = len(accessors)
        accessors.append(
            {
                "bufferView": pos_bv,
                "componentType": 5126,  # FLOAT
                "count": v_num,
                "type": "VEC3",
                "min": v_min,
                "max": v_max,
            }
        )

        nrm_bv = _append_buffer_view(normals_gltf.tobytes(), target=34962)
        nrm_acc = len(accessors)
        accessors.append(
            {
                "bufferView": nrm_bv,
                "componentType": 5126,  # FLOAT
                "count": v_num,
                "type": "VEC3",
            }
        )

        flat_idx = faces.reshape(-1).astype(np.uint32)
        idx_bv = _append_buffer_view(flat_idx.tobytes(), target=34963)  # ELEMENT_ARRAY_BUFFER
        idx_acc = len(accessors)
        accessors.append(
            {
                "bufferView": idx_bv,
                "componentType": 5125,  # UNSIGNED_INT
                "count": int(flat_idx.size),
                "type": "SCALAR",
                "min": [int(flat_idx.min())],
                "max": [int(flat_idx.max())],
            }
        )

        mat_idx = _get_material_idx(int(model.geom_matid[g]), model.geom_rgba[g])
        body_name = (
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[g]))
            or f"geom_{g}"
        ).replace("item_1/", "")
        mesh_name = (
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mesh_id)
            or body_name
        )

        m_idx = len(meshes)
        meshes.append(
            {
                "name": mesh_name,
                "primitives": [
                    {
                        "attributes": {
                            "POSITION": pos_acc,
                            "NORMAL": nrm_acc,
                        },
                        "indices": idx_acc,
                        "material": mat_idx,
                        "mode": 4,  # TRIANGLES
                    }
                ],
            }
        )
        mesh_nodes.append({"name": f"{body_name}_{m_idx}", "mesh": m_idx})

    _pad4(bin_buf)

    # Standard scene hierarchy matching PhysicalAgentOS (world -> model -> visual parts)
    nodes: list[dict[str, Any]] = [
        {"name": "world", "children": [1]},
        {"name": "agibot_g2", "children": list(range(2, 2 + len(mesh_nodes)))},
        *mesh_nodes,
    ]

    gltf_doc = {
        "asset": {
            "version": "2.0",
            "generator": "adapter-robot-agibot-g2/scripts/export_glb_from_mjcf.py",
        },
        "scene": 0,
        "scenes": [{"name": "agibot_g2_scene", "nodes": [0]}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(bin_buf)}],
    }

    json_bytes = bytearray(json.dumps(gltf_doc, separators=(",", ":")).encode("utf-8"))
    _pad4(json_bytes, b" ")

    total_length = 12 + 8 + len(json_bytes) + 8 + len(bin_buf)
    header = struct.pack("<4sII", b"glTF", 2, total_length)
    json_chunk = struct.pack("<I4s", len(json_bytes), b"JSON") + bytes(json_bytes)
    bin_chunk = struct.pack("<I4s", len(bin_buf), b"BIN\x00") + bytes(bin_buf)

    out_glb.parent.mkdir(parents=True, exist_ok=True)
    out_glb.write_bytes(header + json_chunk + bin_chunk)

    info = {
        "path": str(out_glb),
        "bytes": total_length,
        "meshes": len(meshes),
        "materials": len(materials),
        "vertices": total_verts,
        "triangles": total_tris,
        "bbox_min_yup": [round(float(x), 4) for x in global_min],
        "bbox_max_yup": [round(float(x), 4) for x in global_max],
    }
    print(
        f"[glb] exported {out_glb} ({total_length / 1024 / 1024:.2f} MB) | "
        f"meshes={len(meshes)}, mats={len(materials)}, tris={total_tris} | "
        f"Y-up bbox: min={info['bbox_min_yup']}, max={info['bbox_max_yup']}"
    )
    return info


if __name__ == "__main__":
    export_glb()

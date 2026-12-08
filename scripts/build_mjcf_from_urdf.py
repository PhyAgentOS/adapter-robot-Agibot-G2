#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0

"""Build MuJoCo MJCF (`G2.xml` + `scene.xml`) from `G2_t2v2_crsB_omnipicker.urdf`.

Steps:
  1. Copy referenced `.STL` meshes and convert OmniPicker `.dae` (Collada) meshes
     into `.obj` files under `assets/mjcf/g2_mujoco/assets/`.
  2. Compile the sanitized URDF through MuJoCo's native URDF compiler and export
     exact kinematics/inertias via `mj_saveLastXML`.
  3. Post-process `G2.xml` to add clean visual/collision defaults, realistic G2
     materials, `gravcomp="1"`, 14 OmniPicker mimic `<equality>` joints, all 24
     position `<actuator>` entries matching `AGIBOT_G2_ACTUATOR_ORDER`, onboard
     cameras (`head_front_rgb`, `hand_left_rgb`, `hand_right_rgb`), and contact
     exclusions.
  4. Generate `assets/mjcf/g2_mujoco/scene.xml` using PhysicalAgentOS's standard
     `<attach model="RobotModel" body="base_link" prefix="item_1/" />` layout.
"""

from __future__ import annotations

import math
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from robots_agibot_g2.config import (
    AGIBOT_G2_ACTUATOR_ORDER,
    AGIBOT_G2_JOINT_SPECS_BY_NAME,
)

URDF_DIR = REPO_ROOT / "assets" / "urdf"
URDF_PATH = URDF_DIR / "G2_t2v2_crsB_omnipicker.urdf"
SRDF_PATH = URDF_DIR / "G2_t2v2_crsB_omnipicker.srdf"
MJCF_DIR = REPO_ROOT / "assets" / "mjcf" / "g2_mujoco"
MJCF_ASSETS_DIR = MJCF_DIR / "assets"

COLLADA_NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}

OMNIPICKER_MIMICS: list[tuple[str, str, float]] = [
    # Left OmniPicker
    ("idx32_gripper_l_inner_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx33_gripper_l_inner_joint4", "idx31_gripper_l_inner_joint1", 0.25),
    ("idx39_gripper_l_inner_joint0", "idx31_gripper_l_inner_joint1", -0.7),
    ("idx41_gripper_l_outer_joint1", "idx31_gripper_l_inner_joint1", -1.0),
    ("idx42_gripper_l_outer_joint3", "idx31_gripper_l_inner_joint1", 0.1),
    ("idx43_gripper_l_outer_joint4", "idx31_gripper_l_inner_joint1", -0.25),
    ("idx49_gripper_l_outer_joint0", "idx31_gripper_l_inner_joint1", 0.7),
    # Right OmniPicker
    ("idx72_gripper_r_inner_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx73_gripper_r_inner_joint4", "idx71_gripper_r_inner_joint1", 0.25),
    ("idx79_gripper_r_inner_joint0", "idx71_gripper_r_inner_joint1", -0.7),
    ("idx81_gripper_r_outer_joint1", "idx71_gripper_r_inner_joint1", -1.0),
    ("idx82_gripper_r_outer_joint3", "idx71_gripper_r_inner_joint1", 0.1),
    ("idx83_gripper_r_outer_joint4", "idx71_gripper_r_inner_joint1", -0.25),
    ("idx89_gripper_r_outer_joint0", "idx71_gripper_r_inner_joint1", 0.7),
]

WHEEL_JOINTS: tuple[str, ...] = (
    "idx111_chassis_lwheel_front_joint1",
    "idx112_chassis_lwheel_front_joint2",
    "idx131_chassis_rwheel_front_joint1",
    "idx132_chassis_rwheel_front_joint2",
    "idx141_chassis_rwheel_rear_joint1",
    "idx142_chassis_rwheel_rear_joint2",
    "idx121_chassis_lwheel_rear_joint1",
    "idx122_chassis_lwheel_rear_joint2",
)


def _flat_mesh_name(rel_path: str) -> str:
    """Create a collision-free flat filename for MuJoCo's meshdir."""
    parts = Path(rel_path).parts
    if parts and parts[0] == "meshes":
        parts = parts[1:]
    stem = "_".join(parts[:-1] + (Path(parts[-1]).stem,))
    ext = Path(parts[-1]).suffix.lower()
    if ext == ".dae":
        ext = ".obj"
    return f"{stem}{ext}".lower()


def _parse_collada_to_obj(dae_path: Path, obj_path: Path) -> None:
    """Convert a Blender-exported Collada `.dae` mesh into Wavefront `.obj`."""
    tree = ET.parse(dae_path)
    root = tree.getroot()

    unit_el = root.find("c:asset/c:unit", COLLADA_NS)
    unit_scale = float(unit_el.attrib.get("meter", "1.0")) if unit_el is not None else 1.0
    up_axis_el = root.find("c:asset/c:up_axis", COLLADA_NS)
    up_axis = up_axis_el.text.strip() if up_axis_el is not None and up_axis_el.text else "Z_UP"

    # Map geometry id -> 4x4 transform from visual_scene if present.
    geom_transforms: dict[str, list[np.ndarray]] = {}

    def _walk_nodes(node: ET.Element, parent_mat: np.ndarray) -> None:
        local = np.eye(4, dtype=np.float64)
        mat_el = node.find("c:matrix", COLLADA_NS)
        if mat_el is not None and mat_el.text:
            vals = [float(x) for x in mat_el.text.split()]
            if len(vals) == 16:
                local = np.array(vals, dtype=np.float64).reshape(4, 4)
        world = parent_mat @ local
        for inst in node.findall("c:instance_geometry", COLLADA_NS):
            url = inst.attrib.get("url", "").lstrip("#")
            if url:
                geom_transforms.setdefault(url, []).append(world)
        for child in node.findall("c:node", COLLADA_NS):
            _walk_nodes(child, world)

    for scene in root.findall("c:library_visual_scenes/c:visual_scene", COLLADA_NS):
        for node in scene.findall("c:node", COLLADA_NS):
            _walk_nodes(node, np.eye(4, dtype=np.float64))

    all_verts: list[np.ndarray] = []
    all_faces: list[tuple[int, int, int]] = []
    vert_offset = 0

    for geom in root.findall("c:library_geometries/c:geometry", COLLADA_NS):
        gid = geom.attrib.get("id", "")
        mesh_el = geom.find("c:mesh", COLLADA_NS)
        if mesh_el is None:
            continue

        sources: dict[str, np.ndarray] = {}
        for src in mesh_el.findall("c:source", COLLADA_NS):
            sid = src.attrib.get("id", "")
            fa = src.find("c:float_array", COLLADA_NS)
            if fa is not None and fa.text:
                arr = np.fromstring(fa.text, sep=" ", dtype=np.float64)
                if arr.size % 3 == 0:
                    sources[sid] = arr.reshape(-1, 3)

        verts_el = mesh_el.find("c:vertices", COLLADA_NS)
        if verts_el is None:
            continue
        verts_id = verts_el.attrib.get("id", "")
        pos_src_id = ""
        for inp in verts_el.findall("c:input", COLLADA_NS):
            if inp.attrib.get("semantic") == "POSITION":
                pos_src_id = inp.attrib.get("source", "").lstrip("#")
        if pos_src_id not in sources:
            continue
        base_positions = sources[pos_src_id]

        # Collect triangle index triples in local vertex coordinates.
        local_tris: list[tuple[int, int, int]] = []
        for prim_tag in ("c:triangles", "c:polylist", "c:polygons"):
            for prim in mesh_el.findall(prim_tag, COLLADA_NS):
                inputs = prim.findall("c:input", COLLADA_NS)
                stride = max((int(i.attrib.get("offset", "0")) for i in inputs), default=0) + 1
                v_offset = 0
                for i in inputs:
                    if i.attrib.get("semantic") == "VERTEX" or i.attrib.get("source", "").lstrip("#") == verts_id:
                        v_offset = int(i.attrib.get("offset", "0"))
                        break
                p_el = prim.find("c:p", COLLADA_NS)
                if p_el is None or not p_el.text:
                    continue
                indices = [int(x) for x in p_el.text.split()]
                if prim_tag == "c:triangles":
                    n_verts = len(indices) // stride
                    for k in range(0, n_verts - 2, 3):
                        i0 = indices[(k + 0) * stride + v_offset]
                        i1 = indices[(k + 1) * stride + v_offset]
                        i2 = indices[(k + 2) * stride + v_offset]
                        local_tris.append((i0, i1, i2))
                else:
                    vcount_el = prim.find("c:vcount", COLLADA_NS)
                    if vcount_el is None or not vcount_el.text:
                        continue
                    vcounts = [int(x) for x in vcount_el.text.split()]
                    cursor = 0
                    for vc in vcounts:
                        poly = [
                            indices[(cursor + j) * stride + v_offset] for j in range(vc)
                        ]
                        cursor += vc
                        for j in range(1, len(poly) - 1):
                            local_tris.append((poly[0], poly[j], poly[j + 1]))

        if not local_tris:
            continue

        mats = geom_transforms.get(gid, [np.eye(4, dtype=np.float64)])
        for mat in mats:
            hom = np.hstack([base_positions, np.ones((base_positions.shape[0], 1))])
            transformed = (hom @ mat.T)[:, :3] * unit_scale
            if up_axis == "Y_UP":
                # Rotate +90 deg around X: (x, y, z) -> (x, -z, y)
                transformed = np.column_stack(
                    [transformed[:, 0], -transformed[:, 2], transformed[:, 1]]
                )
            all_verts.append(transformed)
            for i0, i1, i2 in local_tris:
                all_faces.append(
                    (i0 + vert_offset + 1, i1 + vert_offset + 1, i2 + vert_offset + 1)
                )
            vert_offset += transformed.shape[0]

    if not all_verts:
        raise RuntimeError(f"No triangle geometry extracted from Collada file: {dae_path}")

    verts = np.vstack(all_verts)
    with obj_path.open("w", encoding="utf-8") as f:
        f.write(f"# Converted from {dae_path.name} by build_mjcf_from_urdf.py\n")
        for v in verts:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for i0, i1, i2 in all_faces:
            f.write(f"f {i0} {i1} {i2}\n")


def _prepare_meshes_and_urdf(tmp_dir: Path) -> tuple[Path, dict[str, str]]:
    """Copy/convert all URDF meshes into `assets/mjcf/g2_mujoco/assets/`."""
    MJCF_ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(URDF_PATH)
    root = tree.getroot()

    mesh_map: dict[str, str] = {}
    for mesh_el in root.findall(".//mesh"):
        rel = mesh_el.attrib.get("filename", "")
        if not rel:
            continue
        rel_clean = rel.replace("package://genie_robot_description/", "")
        flat_name = _flat_mesh_name(rel_clean)
        src_path = URDF_DIR / rel_clean
        if not src_path.is_file():
            raise FileNotFoundError(f"Missing URDF mesh: {src_path}")
        dst_path = MJCF_ASSETS_DIR / flat_name
        if rel_clean not in mesh_map:
            if src_path.suffix.lower() == ".dae":
                _parse_collada_to_obj(src_path, dst_path)
            else:
                shutil.copy2(src_path, dst_path)
            mesh_map[rel_clean] = flat_name
        mesh_el.attrib["filename"] = flat_name

    # Strip non-standard URDF tags and duplicate visual names that MuJoCo warns about.
    for link in root.findall("link"):
        for cc in list(link.findall("collision_checking")):
            link.remove(cc)
        for vis in link.findall("visual"):
            vis.attrib.pop("name", None)
    for lj in list(root.findall("loop_joint")):
        root.remove(lj)

    # Ensure visual + collision geoms both survive MuJoCo URDF compilation.
    mj_el = ET.Element("mujoco")
    ET.SubElement(
        mj_el,
        "compiler",
        {
            "meshdir": str(MJCF_ASSETS_DIR),
            "balanceinertia": "true",
            "discardvisual": "false",
            "strippath": "false",
        },
    )
    root.insert(0, mj_el)

    sanitized_urdf = tmp_dir / "g2_sanitized.urdf"
    tree.write(sanitized_urdf, encoding="utf-8", xml_declaration=True)
    return sanitized_urdf, mesh_map


def _material_for_mesh(mesh_name: str, body_name: str) -> str:
    low = f"{body_name}_{mesh_name}".lower()
    if "wheel" in low:
        return "wheel_rubber" if "link2" in low else "dark_metal"
    if "camera_link" in low:
        return "dark_metal"
    if "omnipicker" in low:
        if "base_link" in low:
            return "dark_metal"
        if "inner_link1" in low or "outer_link1" in low:
            return "accent_orange"
        if "inner_link2" in low or "outer_link2" in low:
            return "dark_metal"
        return "satin_silver"
    if any(k in body_name for k in ("base_link", "body_link2", "body_link4", "head_link3")):
        return "pearl_white"
    if "arm_" in body_name:
        return "pearl_white" if any(k in body_name for k in ("link1", "link3", "link5")) else "satin_silver"
    return "satin_silver"


def _actuator_params(joint_name: str) -> tuple[float, float, float]:
    """Return (kp, kv, forcerange_abs) tuned for G2's link inertias."""
    if joint_name in ("idx01_body_joint1", "idx02_body_joint2", "idx03_body_joint3"):
        # High-inertia waist pitch joints lifting torso + head + dual arms (~60 kg)
        return 5000.0, 450.0, 2000.0
    if joint_name.startswith("idx0"):  # Waist roll & yaw
        return 2500.0, 160.0, 1000.0
    if joint_name.startswith("idx1"):  # Head (head_link3 is 17.8 kg in URDF)
        return 400.0, 16.0, 150.0
    if any(joint_name.endswith(f"joint{k}") for k in (1, 2, 3, 4)) and "_arm_" in joint_name:
        return 650.0, 28.0, 180.0
    if "_arm_" in joint_name:  # Arm wrists j5-j7
        return 220.0, 7.0, 50.0
    # OmniPicker grippers (lightweight fingers + 7 mimic linkages each)
    return 100.0, 2.5, 20.0


def _load_srdf_excluded_body_pairs(
    urdf_path: Path,
    srdf_path: Path,
    valid_bodies: set[str],
) -> set[tuple[str, str]]:
    """Map SRDF `<disable_collisions>` link pairs onto enclosing MJCF body names."""
    if not srdf_path.is_file():
        return set()

    # Build child -> parent map for URDF fixed joints (which MuJoCo collapses into <frame>)
    urdf_root = ET.parse(urdf_path).getroot()
    fixed_parent: dict[str, str] = {}
    for j in urdf_root.findall("joint"):
        if j.attrib.get("type") == "fixed":
            p_el = j.find("parent")
            c_el = j.find("child")
            if p_el is not None and c_el is not None:
                fixed_parent[c_el.attrib["link"]] = p_el.attrib["link"]

    def _resolve_body(link: str) -> str:
        cur = link
        seen: set[str] = set()
        while cur not in valid_bodies and cur in fixed_parent and cur not in seen:
            seen.add(cur)
            cur = fixed_parent[cur]
        return cur

    srdf_root = ET.parse(srdf_path).getroot()
    pairs: set[tuple[str, str]] = set()
    for dc in srdf_root.findall("disable_collisions"):
        l1 = dc.attrib.get("link1", "")
        l2 = dc.attrib.get("link2", "")
        b1 = _resolve_body(l1)
        b2 = _resolve_body(l2)
        if b1 != b2 and b1 in valid_bodies and b2 in valid_bodies:
            a, b = (b1, b2) if b1 < b2 else (b2, b1)
            pairs.add((a, b))
    return pairs


def _postprocess_g2_xml(raw_xml_path: Path, out_xml_path: Path) -> None:
    tree = ET.parse(raw_xml_path)
    root = tree.getroot()
    root.attrib["model"] = "agibot_g2"

    # Compiler
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ET.Element("compiler")
        root.insert(0, compiler)
    compiler.attrib.clear()
    compiler.attrib.update({"angle": "radian", "meshdir": "assets", "autolimits": "true"})

    # Add option & defaults right after compiler
    for tag in ("option", "default", "contact", "equality", "actuator", "keyframe"):
        for existing in list(root.findall(tag)):
            root.remove(existing)

    option = ET.Element(
        "option",
        {"timestep": "0.002", "gravity": "0 0 -9.81", "integrator": "implicitfast"},
    )
    default_outer = ET.Element("default")
    default_g2 = ET.SubElement(default_outer, "default", {"class": "agibot_g2"})
    ET.SubElement(default_g2, "joint", {"damping": "0.5", "armature": "0.02", "frictionloss": "0.01"})
    ET.SubElement(default_g2, "position", {"inheritrange": "1"})
    vis_def = ET.SubElement(default_g2, "default", {"class": "visual"})
    ET.SubElement(vis_def, "geom", {"group": "2", "type": "mesh", "contype": "0", "conaffinity": "0", "density": "0"})
    col_def = ET.SubElement(default_g2, "default", {"class": "collision"})
    ET.SubElement(col_def, "geom", {"group": "3", "contype": "1", "conaffinity": "1"})

    root.insert(1, option)
    root.insert(2, default_outer)

    # Asset: normalize mesh paths + add clean materials
    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    for mat in list(asset.findall("material")):
        asset.remove(mat)

    materials = [
        ("pearl_white", "0.86 0.88 0.91 1", "0.28", "0.45"),
        ("satin_silver", "0.56 0.60 0.66 1", "0.35", "0.5"),
        ("dark_metal", "0.18 0.19 0.22 1", "0.30", "0.4"),
        ("wheel_rubber", "0.10 0.10 0.11 1", "0.05", "0.1"),
        ("accent_orange", "0.92 0.45 0.12 1", "0.20", "0.35"),
    ]
    for idx, (mname, rgba, spec, shin) in enumerate(materials):
        asset.insert(
            idx,
            ET.Element("material", {"name": mname, "rgba": rgba, "specular": spec, "shininess": shin}),
        )

    for mesh in asset.findall("mesh"):
        f = mesh.attrib.get("file", "")
        mesh.attrib["file"] = Path(f).name

    # Worldbody: wrap everything inside a single root `base_link` body so `<attach body="base_link">`
    # captures the whole robot cleanly (MuJoCo's URDF exporter puts base_link geoms directly on worldbody!).
    worldbody = root.find("worldbody")
    assert worldbody is not None
    base_children = list(worldbody)
    for child in base_children:
        worldbody.remove(child)

    base_body = ET.SubElement(
        worldbody,
        "body",
        {"name": "base_link", "pos": "0 0 0", "childclass": "agibot_g2", "gravcomp": "1"},
    )
    ET.SubElement(
        base_body,
        "inertial",
        {
            "pos": "-0.0034754 0.0061443 0.096655",
            "mass": "80",
            "fullinertia": "0.7115 0.82339 1.3573 -1.6509e-05 0.011945 -3.6042e-05",
        },
    )
    for child in base_children:
        base_body.append(child)

    # Walk all bodies and <frame> wrappers: set gravcomp="1", classify visual vs collision geoms,
    # mount all 3 onboard cameras, and collect adjacent body pairs.
    parent_child_pairs: list[tuple[str, str]] = []
    all_bodies: list[str] = []

    def _classify_geom(geom: ET.Element, bname: str) -> None:
        is_visual = geom.attrib.get("contype") == "0" and geom.attrib.get("conaffinity") == "0"
        gtype = geom.attrib.get("type", "")
        mesh_name = geom.attrib.get("mesh", "")
        if is_visual or (gtype == "mesh" and "convex" not in mesh_name and "swept_hull" not in mesh_name):
            geom.attrib["class"] = "visual"
            for attr in ("contype", "conaffinity", "group", "rgba"):
                geom.attrib.pop(attr, None)
            geom.attrib["material"] = _material_for_mesh(mesh_name, bname)
        else:
            geom.attrib["class"] = "collision"
            for attr in ("contype", "conaffinity", "group", "rgba"):
                geom.attrib.pop(attr, None)
            # Inherit real collision (group=3, contype=1, conaffinity=1) from class="collision".
            # Non-colliding / adjacent pairs are excluded via authoritative SRDF `<contact><exclude>`.

    def _process_container(elem: ET.Element, current_body: str, parent_body: str | None) -> None:
        if elem.tag == "body":
            bname = elem.attrib.get("name", "")
            if bname:
                all_bodies.append(bname)
                if parent_body:
                    parent_child_pairs.append((parent_body, bname))
            elem.attrib["gravcomp"] = "1"
            current_body = bname

            for j in elem.findall("joint"):
                jname = j.attrib.get("name", "")
                j.attrib.pop("actuatorfrcrange", None)
                if jname in AGIBOT_G2_JOINT_SPECS_BY_NAME:
                    spec = AGIBOT_G2_JOINT_SPECS_BY_NAME[jname]
                    j.attrib["range"] = f"{spec.min_position:.6f} {spec.max_position:.6f}"
                    j.attrib["limited"] = "true"
                if "_gripper_" in jname:
                    j.attrib["damping"] = "0.02"
                    j.attrib["armature"] = "0.001"
                    j.attrib["frictionloss"] = "0.001"
                elif jname.startswith("idx0"):
                    j.attrib["damping"] = "2.0"
                    j.attrib["armature"] = "0.10"
                    j.attrib["frictionloss"] = "0.02"
                elif jname in WHEEL_JOINTS:
                    j.attrib["damping"] = "10.0"

            if bname == "head_link3":
                # Converted from ROS optical frame (+Z forward, +Y down) to MuJoCo camera frame (-Z forward, +Y up)
                # via right-multiplication by q_rx180 = (0, 1, 0, 0).
                ET.SubElement(
                    elem,
                    "camera",
                    {
                        "name": "head_front_rgb",
                        "pos": "0.103 0.035 0.109",
                        "quat": "0.595 0.377 -0.385 -0.597",
                        "fovy": "62",
                    },
                )
            elif bname == "arm_l_link7":
                # Mounted on left end-effector frame (arm_l_end_link -> hand_left_rgbd, OpenGL camera convention)
                end_frames = elem.findall("frame")
                mount = end_frames[0] if end_frames else elem
                ET.SubElement(
                    mount,
                    "camera",
                    {
                        "name": "hand_left_rgb",
                        "pos": "-0.002 -0.101 0.063",
                        "quat": "0.364 0.931 -0.003 -0.006",
                        "fovy": "68",
                    },
                )
            elif bname == "arm_r_link7":
                # Mounted on right end-effector frame (arm_r_end_link -> hand_right_rgbd, OpenGL camera convention)
                end_frames = elem.findall("frame")
                mount = end_frames[0] if end_frames else elem
                ET.SubElement(
                    mount,
                    "camera",
                    {
                        "name": "hand_right_rgb",
                        "pos": "-0.001 0.095 0.066",
                        "quat": "0.001 0.003 -0.929 -0.371",
                        "fovy": "68",
                    },
                )

        for child in list(elem):
            if child.tag == "geom":
                _classify_geom(child, current_body)
            elif child.tag == "body":
                _process_container(child, current_body, current_body)
            elif child.tag == "frame":
                _process_container(child, current_body, parent_body)

    _process_container(base_body, "base_link", None)

    # Contact exclusions: adjacent kinematic pairs + authoritative G2 SRDF disable_collisions matrix
    exclude_pairs: set[tuple[str, str]] = set()
    for b1, b2 in parent_child_pairs:
        if b1 != b2:
            exclude_pairs.add((b1, b2) if b1 < b2 else (b2, b1))
    srdf_pairs = _load_srdf_excluded_body_pairs(URDF_PATH, SRDF_PATH, set(all_bodies))
    exclude_pairs.update(srdf_pairs)

    contact = ET.SubElement(root, "contact")
    for b1, b2 in sorted(exclude_pairs):
        ET.SubElement(contact, "exclude", {"body1": b1, "body2": b2})

    # Equality constraints for all 14 OmniPicker mimic joints
    equality = ET.SubElement(root, "equality")
    for slave_joint, master_joint, mult in OMNIPICKER_MIMICS:
        ET.SubElement(
            equality,
            "joint",
            {
                "joint1": slave_joint,
                "joint2": master_joint,
                "polycoef": f"0 {mult} 0 0 0",
                "solref": "0.005 1",
                "solimp": "0.95 0.99 0.001",
            },
        )

    # 24 position actuators in EXACT AGIBOT_G2_ACTUATOR_ORDER
    actuator = ET.SubElement(root, "actuator")
    for jname in AGIBOT_G2_ACTUATOR_ORDER:
        spec = AGIBOT_G2_JOINT_SPECS_BY_NAME[jname]
        kp, kv, fmax = _actuator_params(jname)
        ET.SubElement(
            actuator,
            "position",
            {
                "name": jname,
                "joint": jname,
                "class": "agibot_g2",
                "ctrlrange": f"{spec.min_position:.6f} {spec.max_position:.6f}",
                "kp": f"{kp:g}",
                "kv": f"{kv:g}",
                "forcerange": f"{-fmax:g} {fmax:g}",
            },
        )

    ET.indent(tree, space="  ")
    tree.write(out_xml_path, encoding="utf-8", xml_declaration=True)


def _write_scene_xml(scene_xml_path: Path) -> None:
    scene_xml = """<?xml version='1.0' encoding='utf-8'?>
<mujoco model="agibot_g2_scene">
  <compiler angle="radian" />
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" />
  <visual>
    <headlight ambient="0.45 0.45 0.48" diffuse="0.55 0.55 0.55" specular="0.15 0.15 0.15" active="1" />
    <map force="0.1" zfar="40" />
    <rgba haze="0.15 0.20 0.28 1" />
    <global offwidth="1920" offheight="1080" elevation="-18" azimuth="140" />
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.32 0.46 0.62" rgb2="0.08 0.10 0.14" width="512" height="3072" />
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.18 0.20 0.23" rgb2="0.24 0.27 0.31" markrgb="0.55 0.58 0.62" width="300" height="300" />
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="6 6" reflectance="0.15" />
    <model name="RobotModel" file="G2.xml" />
  </asset>
  <worldbody>
    <light castshadow="true" directional="true" diffuse="0.75 0.75 0.75" specular="0.3 0.3 0.3" pos="2.5 -2.5 3.5" dir="-0.6 0.6 -1" />
    <light castshadow="false" directional="true" diffuse="0.35 0.35 0.40" specular="0.1 0.1 0.1" pos="-2.0 2.0 2.5" dir="0.6 -0.6 -1" />
    <geom name="floor" size="14 14 0.05" pos="0 0 0" type="plane" material="groundplane" />

    <geom name="origin_marker" type="sphere" pos="0 0 0.005" size="0.015" rgba="1 0.2 0.2 1" contype="0" conaffinity="0" />
    <geom name="x_axis" type="cylinder" fromto="0 0 0.005 0.25 0 0.005" size="0.004" rgba="1 0.2 0.2 1" contype="0" conaffinity="0" />
    <geom name="y_axis" type="cylinder" fromto="0 0 0.005 0 0.25 0.005" size="0.004" rgba="0.2 1 0.2 1" contype="0" conaffinity="0" />
    <geom name="z_axis" type="cylinder" fromto="0 0 0.005 0 0 0.255" size="0.004" rgba="0.2 0.4 1 1" contype="0" conaffinity="0" />

    <camera name="front" pos="2.80 0.0 1.25" xyaxes="0 1 0 -0.108 0 0.994" fovy="46" />
    <camera name="angle" pos="2.20 -1.95 1.45" xyaxes="0.672 0.741 0 -0.133 0.121 0.984" fovy="46" />
    <camera name="side" pos="0.05 -2.80 1.20" xyaxes="1 0 0 0 0.089 0.996" fovy="46" />
    <camera name="top" pos="0.50 0.0 3.30" xyaxes="0 1 0 -0.980 0 0.199" fovy="50" />

    <!-- Wheel bottom sits at z = -0.04 m in base_link, so pos z = 0.04 places tires cleanly on floor -->
    <body name="item_1" pos="0.0 0.0 0.04" quat="1 0 0 0">
      <attach model="RobotModel" body="base_link" prefix="item_1/" />
    </body>
  </worldbody>
</mujoco>
"""
    scene_xml_path.write_text(scene_xml, encoding="utf-8")


def main() -> int:
    if not URDF_PATH.is_file():
        raise FileNotFoundError(f"Authoritative URDF not found: {URDF_PATH}")

    MJCF_DIR.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        sanitized_urdf, mesh_map = _prepare_meshes_and_urdf(tmp_dir)
        print(f"[mjcf] prepared {len(mesh_map)} meshes in {MJCF_ASSETS_DIR}")

        # Compile via MuJoCo URDF importer and save clean MJCF tree
        model = mujoco.MjModel.from_xml_path(str(sanitized_urdf))
        raw_xml = tmp_dir / "g2_raw.xml"
        mujoco.mj_saveLastXML(str(raw_xml), model)
        print(f"[mjcf] URDF compiled cleanly (nq={model.nq}, njnt={model.njnt}, nbody={model.nbody})")

        g2_xml = MJCF_DIR / "G2.xml"
        scene_xml = MJCF_DIR / "scene.xml"
        _postprocess_g2_xml(raw_xml, g2_xml)
        _write_scene_xml(scene_xml)

    # Validate final scene.xml loads cleanly and all 24 actuators match AGIBOT_G2_ACTUATOR_ORDER
    scene_model = mujoco.MjModel.from_xml_path(str(scene_xml))
    act_names = [
        mujoco.mj_id2name(scene_model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        for i in range(scene_model.nu)
    ]
    expected = [f"item_1/{n}" for n in AGIBOT_G2_ACTUATOR_ORDER]
    if act_names != expected:
        raise RuntimeError(f"Actuator order mismatch:\n  got:      {act_names}\n  expected: {expected}")
    print(
        f"[mjcf] verified {scene_xml} OK! "
        f"(nu={scene_model.nu}, njnt={scene_model.njnt}, ncam={scene_model.ncam}, neq={scene_model.neq})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

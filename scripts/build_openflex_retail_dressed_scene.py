"""Build an isolated "supermarket dressed" scene on top of the frozen v9 shelf scene.

Design (agreed with the user):
  * Keep the frozen v9 scene untouched; write only to a new directory.
  * Keep the single red pick target ``thesis_object`` exactly where it is.
  * Re-use the 3D meshes already declared in the v9 scene assets (11 YCB +
    8 Scanned Objects). No new asset meshes are imported.
  * Aisle-facing shelves are a drinks / grab-friendly display (bottled water,
    cans, cups, tea boxes); bowls and fruit are intentionally excluded.
  * Bottled water is generated procedurally (see ``BOTTLE_TYPES``) because the
    asset library contains no water/bottle-drink mesh. They are simple,
    deterministic upright cylinders that are easy to grasp.
  * Every mesh product is auto-oriented so its largest face (the "front") is
    turned toward the aisle; bottles are rotation-invariant.
  * The robot is authored on the green start circle between the two delivery
    tables (0, 3.6), facing the central aisle (-y). Its base joints keep
    ``ref`` equal to the authored pose so the runtime's *absolute* joint
    contract is unchanged.

Deterministic placement: no randomisation, no physics stepping. The only
simulation performed is a single ``mj_forward`` compile/contact check.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_SOURCE_SCENE = (
    ROOT / "local_dependencies/openflex_thesis"
    / "retail_fixture_single_red_runtime_20261116_left_v9/scene.xml"
)
# Fixtures that already contain product bodies; used only as a collision-box /
# visual-geom catalogue so we never need to measure meshes ourselves.
CATALOGUE_SCENES = (
    ROOT / "local_dependencies/openflex_thesis/retail_fixture_half_left_20261113_v5/scene.xml",
    ROOT / "local_dependencies/openflex_thesis/retail_fixture_full_20261112_v2/scene.xml",
)

# Shelf group world anchors in the v9 scene (unchanged from the source fixtures).
SHELF_GROUP_X = {"shelf_group_1": -1.1, "thesis_shelf": 1.1}
SHELF_GROUP_Y = 1.18
# Board centres relative to the shelf-group origin: (x offset, board top z).
BOARD_OFFSET = {
    0: (0.2025, 0.06),
    1: (0.1525, 0.46),
    2: (0.1525, 0.86),
    3: (0.1525, 1.26),
    4: (0.1525, 1.66),
}
BOARD_HALF_X = {0: 0.20, 1: 0.15, 2: 0.15, 3: 0.15, 4: 0.15}
BOARD_HALF_Y = 0.93
# Vertical clearance available on each level (board top -> next board top).
LEVEL_CLEARANCE = {0: 0.40, 1: 0.40, 2: 0.40, 3: 0.40, 4: 0.55}
SUPPORT_GAP_M = 0.002
MARGIN_M = 0.006

# Outward aisle direction of each (group, face): "pos" is +x of the group.
FACE_OUTWARD_X = {
    ("shelf_group_1", "pos"): +1.0,
    ("shelf_group_1", "neg"): -1.0,
    ("thesis_shelf", "pos"): +1.0,
    ("thesis_shelf", "neg"): -1.0,
}

# The red pick target sits at thesis_shelf/neg/L2, local y = -0.65; that level
# must leave it clear.
RED_ROW = ("thesis_shelf", "neg", 2)
RED_Y_LOCAL = -0.65
RED_HALF_Y = 0.035

# Robot start pose: on the green start circle, facing the central aisle (-y).
ROBOT_ROOT_BODY = "openflex_robot_yaw_root"
ROBOT_ROOT_POS = (0.0, 3.6, 0.17)
ROBOT_YAW_RAD = 4.71238898038469  # 270 deg, faces -y
ROBOT_BASE_JOINTS = {"base_x": 0.0, "base_y": 3.6, "base_yaw": ROBOT_YAW_RAD}

# ---------------------------------------------------------------------------
# Procedural bottled water.  r = body radius, body_h = clear body height.
# Total height = body_h + neck_h + cap_h.
# ---------------------------------------------------------------------------
BOTTLE_TYPES = {
    "water_1L": dict(
        r=0.042, body_h=0.245, neck_r=0.016, neck_h=0.022, cap_r=0.021, cap_h=0.016,
        label_h=0.070, label_z_frac=0.40, label_rgba=(0.95, 0.97, 1.0, 1.0),
        water_rgba=(0.60, 0.78, 0.95, 0.72), cap_rgba=(0.10, 0.30, 0.72, 1.0),
        mass=0.55,
    ),
    "water_500": dict(
        r=0.033, body_h=0.185, neck_r=0.013, neck_h=0.018, cap_r=0.017, cap_h=0.013,
        label_h=0.050, label_z_frac=0.40, label_rgba=(0.95, 0.97, 1.0, 1.0),
        water_rgba=(0.60, 0.80, 0.95, 0.72), cap_rgba=(0.10, 0.45, 0.80, 1.0),
        mass=0.40,
    ),
    "water_330": dict(
        r=0.029, body_h=0.125, neck_r=0.012, neck_h=0.016, cap_r=0.016, cap_h=0.012,
        label_h=0.036, label_z_frac=0.42, label_rgba=(0.95, 0.97, 1.0, 1.0),
        water_rgba=(0.62, 0.82, 0.96, 0.72), cap_rgba=(0.20, 0.55, 0.30, 1.0),
        mass=0.30,
    ),
}

# ---------------------------------------------------------------------------
# Display rows.  A row is (group, face, level, items); items are SKU strings
# (auto-spaced along the board) or (sku, y_local) tuples for explicit slots
# (used where the red object must stay clear).
# ---------------------------------------------------------------------------
ROWS = (
    # -------- left shelf, aisle-facing (+x) : drinks --------
    ("shelf_group_1", "pos", 0, ["water_1L", "water_500", "water_500", "tomato_soup_can"]),
    ("shelf_group_1", "pos", 1, ["water_500", "water_330", "brisk_tea", "water_500"]),
    ("shelf_group_1", "pos", 2, ["water_500", "water_330", "potted_meat_can", "brisk_tea"]),
    ("shelf_group_1", "pos", 3, ["pitcher_base", "mug", "water_330"]),
    ("shelf_group_1", "pos", 4, ["water_330", "coffee_mug", "water_500"]),
    # -------- right shelf, aisle-facing (-x) : drinks (red object on L2) --------
    ("thesis_shelf", "neg", 0, ["water_1L", "water_500", "water_330", "tomato_soup_can"]),
    ("thesis_shelf", "neg", 1, ["water_500", "water_330", "coffee_mug", "brisk_tea"]),
    ("thesis_shelf", "neg", 2, [("water_500", 0.10), ("tomato_soup_can", 0.45), ("water_330", 0.78)]),
    ("thesis_shelf", "neg", 3, ["mug", "water_330", "water_500"]),
    ("thesis_shelf", "neg", 4, ["water_330", "water_500", "elderberry_syrup"]),
    # -------- wall-facing accents (light dressing) --------
    ("shelf_group_1", "neg", 1, ["sugar_box", "tomato_soup_can", "large_marker"]),
    ("shelf_group_1", "neg", 2, ["potted_meat_can", "tuna_fish_can", "mustard_bottle"]),
    ("shelf_group_1", "neg", 3, ["bleach_cleanser", "milk_frother"]),
    ("thesis_shelf", "pos", 1, ["cracker_box", "elderberry_syrup", "mustard_bottle"]),
    ("thesis_shelf", "pos", 2, ["sugar_box", "bleach_cleanser", "tomato_soup_can"]),
    ("thesis_shelf", "pos", 3, ["large_marker", "tuna_fish_can", "potted_meat_can"]),
)

BOTTLE_MATERIALS = {
    "dressed_bottle_water_mat": dict(rgba="0.60 0.80 0.95 0.72", specular="0.5", shininess="0.5"),
    "dressed_bottle_cap_mat": dict(rgba="0.10 0.40 0.78 1", specular="0.3", shininess="0.3"),
    "dressed_bottle_cap_green_mat": dict(rgba="0.20 0.55 0.30 1", specular="0.3", shininess="0.3"),
    "dressed_bottle_label_mat": dict(rgba="0.96 0.98 1.0 1", specular="0.2", shininess="0.2"),
}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def vector(values) -> str:
    return " ".join(format(float(value), ".12g") for value in values)


def bottle_specs() -> dict:
    """Return pseudo-catalogue entries for the procedural water bottles."""
    specs = {}
    for key, spec in BOTTLE_TYPES.items():
        body_h = spec["body_h"]
        half_x = half_y = spec["r"]
        half_z = body_h / 2.0
        specs[key] = {
            "kind": "bottle",
            "collision": {"pos": vector([0, 0, half_z]), "size": vector([half_x, half_y, half_z])},
            "bottle": spec,
            "total_height_m": body_h + spec["neck_h"] + spec["cap_h"],
        }
    return specs


def load_catalogue() -> dict:
    """Return {key: spec} for mesh products (from fixtures) plus bottles."""
    catalogue: dict = {}
    for scene in CATALOGUE_SCENES:
        if not scene.is_file():
            continue
        world = ET.parse(scene).getroot().find("worldbody")
        for body in world.findall("body"):
            name = body.get("name", "")
            if not name.startswith("product_"):
                continue
            sku = name[len("product_"):].rsplit("_uid", 1)[0]
            if sku in catalogue:
                continue
            visual = body.find("geom[@contype='0']")
            collision = next(geom for geom in body.findall("geom") if geom is not visual)
            catalogue[sku] = {
                "kind": "mesh",
                "visual": dict(visual.attrib),
                "collision": dict(collision.attrib),
            }
    catalogue.update(bottle_specs())
    return catalogue


def _rotated_half(half, yaw_deg):
    if yaw_deg % 90 != 0:
        raise ValueError("yaw must be a multiple of 90 degrees")
    if yaw_deg % 180 == 0:
        return half[0], half[1]
    return half[1], half[0]


def auto_yaw(group, face, half) -> int:
    """Return yaw so the largest horizontal face looks at the aisle."""
    outward = FACE_OUTWARD_X[(group, face)]
    needs_rotation = half[1] < half[0]
    if outward > 0:
        yaw = 90 if needs_rotation else 0
    else:
        yaw = 270 if needs_rotation else 180
    return yaw % 360


def _rotate_xy(x, y, yaw_deg):
    theta = math.radians(yaw_deg)
    return (x * math.cos(theta) - y * math.sin(theta),
            x * math.sin(theta) + y * math.cos(theta))


def plan_row(group, face, level, items, catalogue):
    """Return placement dicts for one row, spacing products along the board."""
    board_x_offset, board_top = BOARD_OFFSET[level]
    board_center_x = SHELF_GROUP_X[group] + (board_x_offset
                                             if FACE_OUTWARD_X[(group, face)] > 0
                                             else -board_x_offset)
    board_center_y = SHELF_GROUP_Y

    entries = []
    explicit = all(isinstance(item, tuple) for item in items)
    for item in items:
        sku = item[0] if isinstance(item, tuple) else item
        spec = catalogue[sku]
        col_pos = [float(value) for value in spec["collision"]["pos"].split()]
        half = [float(value) for value in spec["collision"]["size"].split()]
        yaw = auto_yaw(group, face, half)
        rx, ry = _rotated_half(half, yaw)
        entries.append({"sku": sku, "spec": spec, "col_pos": col_pos, "half": half,
                        "yaw": yaw, "rx": rx, "ry": ry,
                        "explicit_y": item[1] if isinstance(item, tuple) else None})

    if explicit:
        ys = [entry["explicit_y"] for entry in entries]
    else:
        n = len(entries)
        span = 0.62
        ys = [0.0] if n == 1 else [-span + 2 * span * index / (n - 1) for index in range(n)]

    for entry, y_local in zip(entries, ys):
        if abs(y_local) + entry["ry"] > BOARD_HALF_Y - MARGIN_M:
            raise ValueError(f"{entry['sku']} overruns board along y at {y_local}")
        if entry["rx"] > BOARD_HALF_X[level] - MARGIN_M:
            raise ValueError(f"{entry['sku']} is too deep for level {level}")
        total_height = entry["spec"].get("total_height_m")
        if total_height is not None and total_height > LEVEL_CLEARANCE[level] - 0.01:
            raise ValueError(f"{entry['sku']} is too tall for level {level}")
        if (group, face, level) == RED_ROW:
            if not (y_local + entry["ry"] < RED_Y_LOCAL - RED_HALF_Y - MARGIN_M
                    or y_local - entry["ry"] > RED_Y_LOCAL + RED_HALF_Y + MARGIN_M):
                raise ValueError(f"{entry['sku']} overlaps the red object on {RED_ROW}")

        ox, oy = _rotate_xy(entry["col_pos"][0], entry["col_pos"][1], entry["yaw"])
        origin_x = board_center_x - ox
        origin_y = board_center_y + y_local - oy
        origin_z = board_top + SUPPORT_GAP_M - (entry["col_pos"][2] - entry["half"][2])
        entry.update({"group": group, "face": face, "level": level, "y_local": y_local,
                      "origin": [origin_x, origin_y, origin_z]})

    ordered = sorted(entries, key=lambda e: e["y_local"])
    for left, right in zip(ordered, ordered[1:]):
        if left["y_local"] + left["ry"] > right["y_local"] - right["ry"] + 1e-9:
            raise ValueError(f"row {group}/{face}/L{level}: {left['sku']} overlaps {right['sku']}")
    return entries


def build_mesh_body(index: int, item: dict) -> ET.Element:
    sku = item["sku"]
    body_name = f"product_{sku}_dressed{index:02d}"
    body = ET.Element("body", {"name": body_name, "pos": vector(item["origin"])})
    if item["yaw"] % 360 != 0:
        half = math.radians(item["yaw"]) / 2.0
        body.set("quat", vector([math.cos(half), 0.0, 0.0, math.sin(half)]))
    ET.SubElement(body, "freejoint", {"name": body_name + "_joint"})

    visual = dict(item["spec"]["visual"])
    visual["name"] = body_name + "_visual"
    ET.SubElement(body, "geom", visual)

    collision = dict(item["spec"]["collision"])
    collision["name"] = body_name + "_collision"
    ET.SubElement(body, "geom", collision)
    return body


def build_bottle_body(index: int, item: dict) -> ET.Element:
    sku = item["sku"]
    spec = item["spec"]["bottle"]
    body_name = f"product_{sku}_dressed{index:02d}"
    body = ET.Element("body", {"name": body_name, "pos": vector(item["origin"])})

    ET.SubElement(body, "freejoint", {"name": body_name + "_joint"})

    body_h, r = spec["body_h"], spec["r"]
    neck_h, neck_r = spec["neck_h"], spec["neck_r"]
    cap_h, cap_r = spec["cap_h"], spec["cap_r"]
    label_h = spec["label_h"]
    label_z = body_h * spec["label_z_frac"]
    # water body (transparent)
    ET.SubElement(body, "geom", {
        "name": body_name + "_water", "type": "cylinder", "group": "2",
        "pos": vector([0, 0, body_h / 2]),
        "size": vector([r, body_h / 2]), "material": "dressed_bottle_water_mat",
        "contype": "0", "conaffinity": "0",
    })
    # paper label
    ET.SubElement(body, "geom", {
        "name": body_name + "_label", "type": "cylinder", "group": "2",
        "pos": vector([0, 0, label_z]),
        "size": vector([r + 0.0016, label_h / 2]), "material": "dressed_bottle_label_mat",
        "contype": "0", "conaffinity": "0",
    })
    # neck
    ET.SubElement(body, "geom", {
        "name": body_name + "_neck", "type": "cylinder", "group": "2",
        "pos": vector([0, 0, body_h + neck_h / 2]),
        "size": vector([neck_r, neck_h / 2]), "material": "dressed_bottle_water_mat",
        "contype": "0", "conaffinity": "0",
    })
    # cap
    ET.SubElement(body, "geom", {
        "name": body_name + "_cap", "type": "cylinder", "group": "2",
        "pos": vector([0, 0, body_h + neck_h + cap_h / 2]),
        "size": vector([cap_r, cap_h / 2]), "material": "dressed_bottle_cap_mat",
        "contype": "0", "conaffinity": "0",
    })
    # collision proxy: the bottle body only (cheap, grasp-friendly)
    ET.SubElement(body, "geom", {
        "name": body_name + "_collision", "type": "cylinder", "group": "3",
        "pos": vector([0, 0, body_h / 2]), "size": vector([r, body_h / 2]),
        "rgba": "0 0 0 0", "contype": "1", "conaffinity": "1",
        "mass": vector([spec["mass"]]), "condim": "3", "friction": "0.5 0.1 0.1",
    })
    return body


def build_body(index: int, item: dict) -> ET.Element:
    if item["spec"]["kind"] == "bottle":
        return build_bottle_body(index, item)
    return build_mesh_body(index, item)


def _install_bottle_materials(root: ET.Element) -> None:
    asset = root.find("asset")
    if asset is None:
        raise ValueError("source scene has no asset section")
    for name, attrs in BOTTLE_MATERIALS.items():
        if asset.find(f"material[@name='{name}']") is None:
            ET.SubElement(asset, "material", {"name": name, **attrs})


def _place_robot(root: ET.Element) -> dict:
    """Author the robot on the start circle; keep the absolute-qpos contract."""
    world = root.find("worldbody")
    body = world.find(f"body[@name='{ROBOT_ROOT_BODY}']")
    if body is None:
        raise ValueError(f"robot root body {ROBOT_ROOT_BODY} not found")
    body.set("pos", vector(ROBOT_ROOT_POS))
    half = ROBOT_YAW_RAD / 2.0
    body.set("quat", vector([math.cos(half), 0.0, 0.0, math.sin(half)]))
    # ``ref`` == authored pose keeps qpos absolute (world = qpos), while making
    # the *default* (unloaded) state sit exactly on the start circle.
    for joint_name, value in ROBOT_BASE_JOINTS.items():
        joint = body.find(f"joint[@name='{joint_name}']")
        if joint is None:
            raise ValueError(f"robot base joint {joint_name} not found")
        joint.set("ref", repr(value))
    return {"body": ROBOT_ROOT_BODY, "pos": list(ROBOT_ROOT_POS), "yaw_rad": ROBOT_YAW_RAD,
            "base_joint_ref": dict(ROBOT_BASE_JOINTS)}


def build_scene(source_scene: Path, output_directory: Path, render: bool = False):
    output = Path(output_directory).expanduser().resolve()
    if output.exists():
        raise FileExistsError(f"Refusing to overwrite an existing directory: {output}")
    if not source_scene.is_file():
        raise FileNotFoundError(source_scene)

    catalogue = load_catalogue()
    root = ET.parse(source_scene).getroot()
    world = root.find("worldbody")
    if world is None:
        raise ValueError("source scene has no worldbody")
    if world.find("body[@name='thesis_object']") is None:
        raise ValueError("source scene is missing the frozen red pick target")
    for existing in world.findall("body"):
        if existing.get("name", "").startswith("product_"):
            raise ValueError("source scene already contains product bodies")

    _install_bottle_materials(root)
    robot_pose = _place_robot(root)

    placements = []
    for group, face, level, items in ROWS:
        placements.extend(plan_row(group, face, level, items, catalogue))

    bodies = [build_body(index, item) for index, item in enumerate(placements, start=1)]
    index_of_first_camera = next(
        (i for i, child in enumerate(list(world)) if child.tag == "camera"), len(list(world)))
    for offset, body in enumerate(bodies):
        world.insert(index_of_first_camera + offset, body)

    output.mkdir(parents=True, exist_ok=False)
    scene_output = output / "scene.xml"
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(scene_output, encoding="utf-8", xml_declaration=True)

    counts = {}
    for item in placements:
        counts[item["sku"]] = counts.get(item["sku"], 0) + 1
    manifest = {
        "schema_version": 1,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "asset": output.name,
        "scope": "isolated_visual_supermarket_dressing_on_frozen_v9_NOT_PHYSICAL",
        "source_scene": str(source_scene),
        "source_scene_sha256": sha256(source_scene),
        "scene_sha256": sha256(scene_output),
        "execution_enabled": False,
        "red_pick_target_preserved": True,
        "robot_pose": robot_pose,
        "product_count": len(placements),
        "products": placements,
        "product_counts_by_sku": counts,
        "identities": {
            "sku_correspondence": "mesh/bottle geometry only; not mapped to the web inventory Chinese SKUs",
            "red_target": "unchanged fixture object thesis_object",
            "water_bottles": "procedurally generated cylinders (no water mesh exists in the asset library)",
        },
        "excluded": {"bowls": ["porcelain_bowl", "plastic_bowl"], "fruit": ["banana", "fruit_snacks_grape", "fruit_snacks_juicy"]},
        "limitations": [
            "Visual dressing only; not a reachability, grasp or navigation claim",
            "Products are free bodies and will settle onto their boards if physics is stepped",
            "Water bottles are stylised cylinders, not the web inventory's branded product",
            "No ROS, MoveIt, controller or physics-stepping run was performed",
        ],
    }
    (output / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    import mujoco

    model = mujoco.MjModel.from_xml_path(str(scene_output))
    data = mujoco.MjData(model)
    for name, value in ROBOT_BASE_JOINTS.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_forward(model, data)

    contacts = []
    penetrations = []
    for contact in data.contact:
        record = {
            "geom1": model.geom(contact.geom1).name,
            "geom2": model.geom(contact.geom2).name,
            "body1": model.body(model.geom_bodyid[contact.geom1]).name,
            "body2": model.body(model.geom_bodyid[contact.geom2]).name,
            "distance_m": float(contact.dist),
        }
        contacts.append(record)
        if contact.dist < -1e-6:
            penetrations.append(record)

    base_link = model.body("base_link").id
    forward = data.xmat[base_link].reshape(3, 3)[:, 0]
    report = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "scene": str(scene_output),
        "scene_sha256": sha256(scene_output),
        "mujoco_version": mujoco.__version__,
        "compiled": True,
        "simulation_steps": 0,
        "ros_accessed": False,
        "live_runtime_modified": False,
        "nbody": model.nbody,
        "ngeom": model.ngeom,
        "product_count": len(placements),
        "robot_base_world_position_m": [float(v) for v in data.xpos[base_link]],
        "robot_forward_world": [round(float(v), 4) for v in forward],
        "robot_on_start_circle": bool(
            abs(float(data.xpos[base_link][0])) < 0.35
            and abs(float(data.xpos[base_link][1]) - 3.6) < 0.35),
        "red_object_world_position_m": [float(v) for v in data.xpos[model.body("thesis_object").id]],
        "initial_contacts": contacts,
        "penetrations_over_1um": penetrations,
        "execution_enabled": False,
    }
    (output / "static_audit.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    if render:
        _render_previews(model, data, output)
    return scene_output, manifest, report


def _render_previews(model, data, output: Path):
    import mujoco
    from PIL import Image

    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    shots = {
        "overview": dict(lookat=[0, 1.18, 0.80], az=270, d=4.7, el=-20),
        "robot_view": dict(lookat=[0, 0.95, 0.80], az=270, d=2.30, el=-10),
        "right_shelf": dict(lookat=[0.9475, 1.18, 0.95], az=0, d=1.90, el=-5),
        "left_shelf": dict(lookat=[-0.9475, 1.18, 0.95], az=180, d=1.90, el=-5),
        "top": dict(lookat=[0, 1.18, 0.40], az=90, d=7.0, el=-78),
    }
    with mujoco.Renderer(model, height=760, width=1080) as renderer:
        for name, spec in shots.items():
            cam = mujoco.MjvCamera()
            cam.lookat[:] = spec["lookat"]
            cam.distance = spec["d"]
            cam.azimuth = spec["az"]
            cam.elevation = spec["el"]
            renderer.update_scene(data, camera=cam, scene_option=option)
            Image.fromarray(renderer.render().copy()).save(output / f"preview_{name}.png")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-scene", type=Path, default=DEFAULT_SOURCE_SCENE)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--render", action="store_true", help="write static preview PNGs")
    args = parser.parse_args()
    scene, manifest, report = build_scene(args.source_scene, args.output, args.render)
    print(json.dumps({
        "output": str(scene.parent),
        "products": manifest["product_count"],
        "water_bottles": sum(v for k, v in manifest["product_counts_by_sku"].items()
                             if k.startswith("water_")),
        "robot_base_world_position_m": report["robot_base_world_position_m"],
        "robot_forward_world": report["robot_forward_world"],
        "red_object_world_position_m": report["red_object_world_position_m"],
        "initial_contacts": len(report["initial_contacts"]),
        "penetrations_over_1um": len(report["penetrations_over_1um"]),
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

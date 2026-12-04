#!/usr/bin/env python3
"""Derive auditable Stage-8 fault scenes from the frozen single-red fixture.

The frozen scene is **never** modified.  A derivation copies the frozen scene
directory to a new output directory and rewrites exactly one field: the
``thesis_object`` free body's ``pos`` (its world position).  The source slot is a
*registered* product slot from the frozen half fixture manifest (never an
ad-hoc offset), so a "random slot" sample is reproducible and named.

Every derivation writes ``derivation.json`` with:

* the frozen source directory and its ``scene.xml`` SHA-256;
* the derived ``scene.xml`` SHA-256;
* the old/new object position and the registered slot metadata;
* the support-band validation result.

This script does not run ROS and moves nothing.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import random
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from openflex_end_to_end_injection import (  # noqa: E402
    DEFAULT_DELIVERY_BLOCKER,
    DELIVERY_SURFACE_CENTER_TOP,
    DELIVERY_SURFACE_HALF_XY,
    object_center_for_product,
    selected_slots,
    validate_delivery_blocker,
    validate_object_position,
)

DEFAULT_FROZEN = (ROOT / "local_dependencies/openflex_thesis/"
                  "retail_fixture_single_red_runtime_20261116_left_v9")
DEFAULT_SOURCE = (ROOT / "local_dependencies/openflex_thesis/"
                  "retail_fixture_half_left_20261113_v5")
OBJECT_HALF_SIZE_M = (0.035, 0.03, 0.08)
SUPPORT_GAP_M = 0.003


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def vector(values):
    return " ".join(format(float(value), ".12g") for value in values)


def find_slot(products, slot_id):
    for product in products:
        if product.get("slot_id") == slot_id:
            return product
    raise KeyError(f"slot_id not found in source manifest: {slot_id}")


def _frozen_object_position(frozen):
    root = ET.parse(frozen / "scene.xml").getroot()
    world = root.find("worldbody")
    body = (world.find("body[@name='thesis_object']")
            if world is not None else None)
    if body is None:
        raise ValueError("frozen scene has no thesis_object body")
    return [float(value) for value in (body.get("pos") or "0 0 0").split()]


def _nearest_product(products, position):
    return min(
        products,
        key=lambda item: sum(
            (float(center) - float(reference)) ** 2
            for center, reference in zip(
                object_center_for_product(item, OBJECT_HALF_SIZE_M, SUPPORT_GAP_M),
                position)))


def derive(frozen_dir, source_manifest_path, output_dir, slot_id=None,
           random_slots=0, seed=20261203, case="random_slot", offset_y=None,
           blocker=None):
    frozen = Path(frozen_dir).expanduser().resolve(strict=True)
    output = Path(output_dir).expanduser().resolve()
    if output.exists():
        raise FileExistsError(f"Refusing to overwrite existing scene directory: {output}")
    source_manifest = json.loads(Path(source_manifest_path).read_text())
    products = selected_slots(source_manifest)

    if blocker is not None:
        # Blocked-delivery derivation: keep the single red object exactly where
        # the frozen scene has it (the grasp/carry legs stay on the audited
        # baseline), and add one static box on the frozen delivery surface.
        blocker = dict(blocker)
        target = _frozen_object_position(frozen)
        product = _nearest_product(products, target)
        slot_meta = {"kind": "frozen_baseline_with_blocker",
                     "base_slot_id": product.get("slot_id")}
    elif offset_y is not None:
        # A within-slot jitter applied to the frozen object position.  Only used
        # for the explicit "within-slot jitter" sample; registered slots are
        # preferred for random-slot samples.  The frozen runtime manifest has no
        # ``products`` list, so read the base pose from the frozen scene itself.
        frozen_root = ET.parse(frozen / "scene.xml").getroot()
        frozen_world = frozen_root.find("worldbody")
        frozen_body = (frozen_world.find("body[@name='thesis_object']")
                       if frozen_world is not None else None)
        if frozen_body is None:
            raise ValueError("frozen scene has no thesis_object body")
        base = [float(value) for value in (frozen_body.get("pos") or "0 0 0").split()]
        target = (float(base[0]), float(base[1]) + float(offset_y), float(base[2]))
        product = min(
            products,
            key=lambda item: sum(
                (float(center) - float(reference)) ** 2
                for center, reference in zip(
                    object_center_for_product(item, OBJECT_HALF_SIZE_M, SUPPORT_GAP_M),
                    base)))
        slot_meta = {"kind": "within_slot_jitter", "offset_y_m": float(offset_y),
                     "base_slot_id": product.get("slot_id")}
    else:
        if random_slots:
            rng = random.Random(seed)
            pool = products
            if random_slots > len(pool):
                raise ValueError("not enough registered slots for the request")
            product = rng.sample(pool, random_slots)[0]
            slot_meta = {"kind": "registered_slot_random_sample", "seed": int(seed),
                         "pool_size": len(pool), "slot_id": product["slot_id"]}
        elif slot_id:
            product = find_slot(products, slot_id)
            slot_meta = {"kind": "registered_slot", "slot_id": product["slot_id"]}
        else:
            raise ValueError("provide --slot-id, --random-slots or --offset-y")
        target = object_center_for_product(product, OBJECT_HALF_SIZE_M, SUPPORT_GAP_M)

    validation = validate_object_position(target, product, OBJECT_HALF_SIZE_M)
    if not validation["ok"]:
        raise ValueError(f"derived object position invalid: {validation['errors']}")
    blocker_validation = None
    if blocker is not None:
        blocker_validation = validate_delivery_blocker(blocker)
        if not blocker_validation["ok"]:
            raise ValueError(
                f"delivery blocker invalid: {blocker_validation['errors']}")

    output.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(frozen, output)

    scene_path = output / "scene.xml"
    tree = ET.parse(scene_path)
    root = tree.getroot()
    world = root.find("worldbody")
    body = world.find("body[@name='thesis_object']") if world is not None else None
    if body is None:
        raise ValueError("frozen scene has no thesis_object body")
    old_pos = [float(value) for value in (body.get("pos") or "0 0 0").split()]
    body.set("pos", vector(target))
    if blocker is not None:
        # One static collision body, appended after the frozen world bodies so the
        # frozen objects keep their indices; the derived scene alone contains it.
        blocker_body = ET.SubElement(world, "body")
        blocker_body.set("name", blocker["name"])
        blocker_body.set("pos", vector(blocker["center_world_m"]))
        geom = ET.SubElement(blocker_body, "geom")
        geom.set("name", blocker["name"] + "_geom")
        geom.set("type", "box")
        geom.set("size", vector(blocker["half_size_m"]))
        geom.set("condim", "3")
        geom.set("friction", "0.5 0.1 0.1")
        geom.set("contype", "1")
        geom.set("conaffinity", "1")
    ET.indent(root, space="  ")
    tree.write(scene_path, encoding="utf-8", xml_declaration=True)

    # Keep the derived manifest self-consistent (it is a derived asset, not the
    # frozen one); the runtime path never reads the manifest.
    manifest_path = output / "manifest.json"
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text())
        if manifest.get("products"):
            manifest["products"][0]["position_world_m"] = list(target)
            manifest["products"][0]["level"] = product.get("level")
            manifest["products"][0]["slot_id"] = product.get("slot_id")
            manifest["derived"] = True
            manifest["derivation_case"] = case
        manifest_path.write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")

    derivation = {
        "scope": "stage8_failure_injection_scene_derivation_NOT_FROZEN_ASSET",
        "case": case,
        "frozen_source_dir": str(frozen),
        "frozen_scene_sha256": sha256(frozen / "scene.xml"),
        "derived_scene_sha256": sha256(scene_path),
        "object_body": "thesis_object",
        "old_position_world_m": old_pos,
        "new_position_world_m": list(target),
        "slot": slot_meta,
        "source_product": {
            "slot_id": product.get("slot_id"),
            "shelf_id": product.get("shelf_id"),
            "face": product.get("face"),
            "level": product.get("level"),
            "support_bounds": product.get("support_bounds"),
            "world_mesh_bounds": product.get("world_mesh_bounds"),
        },
        "validation": validation,
        "blocker": blocker,
        "blocker_validation": blocker_validation,
        "edits": ([{"operation": "add_static_box",
                    "body": blocker["name"],
                    "center_world_m": list(blocker["center_world_m"]),
                    "half_size_m": list(blocker["half_size_m"])}]
                  if blocker is not None else []),
        "frozen_assets_modified": False,
        "physical_verification": False,
    }
    (output / "derivation.json").write_text(
        json.dumps(derivation, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps({"output": str(output), "case": case,
                      "slot": slot_meta, "position": list(target),
                      "validation": validation}, ensure_ascii=False))
    return derivation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frozen-scene-dir", type=Path, default=DEFAULT_FROZEN)
    parser.add_argument("--source-manifest", type=Path,
                        default=DEFAULT_SOURCE / "manifest.json")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--case", default="random_slot")
    parser.add_argument("--slot-id", default=None)
    parser.add_argument("--random-slots", type=int, default=0)
    parser.add_argument("--seed", type=int, default=20261203)
    parser.add_argument("--offset-y", type=float, default=None)
    parser.add_argument("--block-delivery", action="store_true",
                        help="keep the object at its frozen baseline and add the "
                             "registered delivery-surface blocker")
    args = parser.parse_args()
    blocker = DEFAULT_DELIVERY_BLOCKER if args.block_delivery else None
    derive(args.frozen_scene_dir, args.source_manifest, args.output_dir,
           slot_id=args.slot_id, random_slots=args.random_slots,
           seed=args.seed, case=args.case, offset_y=args.offset_y,
           blocker=blocker)
    return 0


if __name__ == "__main__":
    sys.exit(main())
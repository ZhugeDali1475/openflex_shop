"""Frozen known-map mission contract.

The thesis mission assumes that the static supermarket geometry is prepared
before the task starts.  This module records that boundary explicitly: a
profile may contain navigation and shelf geometry, but it must not contain a
target pose, a simulator object identity, or a slot prior.  It is ROS-free so
the same profile can be checked before a runtime launch and in offline tests.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from pathlib import Path
from typing import Mapping, Optional, Tuple, Union

from PIL import Image
import yaml


class KnownMapError(ValueError):
    """Raised when a known-map profile is unsafe or incomplete."""


def _text(value, name: str) -> str:
    result = str(value).strip()
    if not result:
        raise KnownMapError(f"{name} must be a non-empty string")
    return result


def _finite(value, name: str, *, positive: bool = False) -> float:
    result = float(value)
    if not math.isfinite(result) or (positive and result <= 0.0):
        qualifier = "positive and finite" if positive else "finite"
        raise KnownMapError(f"{name} must be {qualifier}")
    return result


def _path_value(value, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise KnownMapError(f"{name} must be a non-empty path")
    # Environment substitution is useful for generated runtime scene copies;
    # unresolved variables are rejected instead of silently becoming a bad path.
    expanded = os.path.expandvars(value.strip())
    if "$" in expanded:
        raise KnownMapError(f"{name} contains an unresolved environment variable")
    return expanded


def _optional_quad(value, name: str) -> Optional[Tuple[float, float, float, float]]:
    if value is None:
        return None
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise KnownMapError(f"{name} must be four finite numbers")
    numbers = tuple(_finite(item, name) for item in value)
    return numbers  # type: ignore[return-value]


def _optional_pair(value, name: str) -> Optional[Tuple[float, float]]:
    if value is None:
        return None
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise KnownMapError(f"{name} must be two finite numbers")
    numbers = tuple(_finite(item, name) for item in value)
    return numbers  # type: ignore[return-value]


def _string_tuple(value, name: str) -> Tuple[str, ...]:
    """Coerce an optional YAML list of viewpoint ids into a tuple of strings."""

    if value is None:
        return ()
    if isinstance(value, str) or not isinstance(value, (list, tuple)):
        raise KnownMapError(f"{name} must be a list of viewpoint id strings")
    ids = tuple(_text(item, name) for item in value)
    if len(set(ids)) != len(ids):
        raise KnownMapError(f"{name} must not repeat viewpoint ids")
    return ids


def _reject_target_priors(document: Mapping[str, object]) -> None:
    """Reject non-null target/object fields anywhere in the profile."""

    forbidden = {
        "object_id", "mujoco_object_id", "selected_object_id", "truth_object_id",
        "nominal_pose", "nominal_pose_xyzyaw", "target_pose", "target_position",
        "slot_coordinates", "slot_pose",
    }

    def walk(value, path: str = "profile") -> None:
        if isinstance(value, Mapping):
            for key, child in value.items():
                name = str(key)
                if name in forbidden and child not in (None, False, "", []):
                    raise KnownMapError(f"{path}.{name} would leak a target prior")
                walk(child, f"{path}.{name}")
        elif isinstance(value, (list, tuple)):
            for index, child in enumerate(value):
                walk(child, f"{path}[{index}]")

    walk(document)


@dataclass(frozen=True)
class KnownMapProfile:
    """A static map and mission boundary for L1 known-map experiments."""

    profile_id: str
    map_id: str
    map_version: int
    frame_id: str
    frozen: bool
    navigation_map_path: str
    pointcloud_map_path: Optional[str]
    static_scene_path: str
    localization_source: str
    require_localization_quality: bool
    delivery_destination_id: str
    target_semantics_only: bool
    target_pose_available: bool
    mujoco_object_id_available: bool
    viewpoint_standoff_m: float
    viewpoint_lateral_step_m: float
    viewpoint_horizontal_fov_rad: float
    viewpoint_clearance_m: float
    viewpoint_navigable_bounds_m: Optional[Tuple[float, float, float, float]] = None
    viewpoint_footprint_half_extent_m: Optional[Tuple[float, float]] = None
    viewpoint_footprint_padding_m: float = 0.02
    # Viewpoints that pass the complete-footprint gate but cannot be reached by
    # the planned robot, recorded as named route-unreachable failures (see
    # ``validate_navigation_reachability``).  Empty means every stand is
    # considered route-reachable.
    viewpoint_route_unreachable: Tuple[str, ...] = ()

    def validate(self) -> None:
        _text(self.profile_id, "profile_id")
        _text(self.map_id, "map_id")
        if int(self.map_version) < 1:
            raise KnownMapError("map_version must be at least 1")
        if self.frame_id != "map":
            raise KnownMapError("known-map missions must use the map frame")
        if self.frozen is not True:
            raise KnownMapError("known-map mission requires a frozen map profile")
        _path_value(self.navigation_map_path, "navigation_map_path")
        if self.pointcloud_map_path is not None:
            _path_value(self.pointcloud_map_path, "pointcloud_map_path")
        _path_value(self.static_scene_path, "static_scene_path")
        _text(self.localization_source, "localization_source")
        _text(self.delivery_destination_id, "delivery_destination_id")
        if self.target_semantics_only is not True:
            raise KnownMapError("runtime target input must be task semantics only")
        if self.target_pose_available is not False:
            raise KnownMapError("target pose must not be present in a known-map profile")
        if self.mujoco_object_id_available is not False:
            raise KnownMapError("MuJoCo object identity must not be present online")
        _finite(self.viewpoint_standoff_m, "viewpoint_standoff_m", positive=True)
        _finite(self.viewpoint_lateral_step_m, "viewpoint_lateral_step_m", positive=True)
        fov = _finite(self.viewpoint_horizontal_fov_rad, "viewpoint_horizontal_fov_rad", positive=True)
        if not 0.0 < fov < math.pi:
            raise KnownMapError("viewpoint_horizontal_fov_rad must be within (0, pi)")
        _finite(self.viewpoint_clearance_m, "viewpoint_clearance_m", positive=True)
        if self.viewpoint_navigable_bounds_m is not None:
            bounds = tuple(float(value) for value in self.viewpoint_navigable_bounds_m)
            if len(bounds) != 4 or not all(math.isfinite(value) for value in bounds):
                raise KnownMapError(
                    "viewpoint_navigable_bounds_m must be four finite values")
            if bounds[1] <= bounds[0] or bounds[3] <= bounds[2]:
                raise KnownMapError(
                    "viewpoint_navigable_bounds_m must have positive extent")
        if self.viewpoint_footprint_half_extent_m is not None:
            extent = tuple(float(value)
                           for value in self.viewpoint_footprint_half_extent_m)
            if len(extent) != 2 or not all(
                    math.isfinite(value) and value > 0.0 for value in extent):
                raise KnownMapError(
                    "viewpoint_footprint_half_extent_m must be two positive values")
        _finite(self.viewpoint_footprint_padding_m, "viewpoint_footprint_padding_m")
        if self.viewpoint_footprint_padding_m < 0.0:
            raise KnownMapError("viewpoint_footprint_padding_m must be non-negative")
        if not isinstance(self.viewpoint_route_unreachable, tuple) or not all(
                isinstance(value, str) and value.strip()
                for value in self.viewpoint_route_unreachable):
            raise KnownMapError(
                "viewpoint_route_unreachable must be viewpoint id strings")
        if len(set(self.viewpoint_route_unreachable)) != len(
                self.viewpoint_route_unreachable):
            raise KnownMapError("viewpoint_route_unreachable must not repeat ids")

    def resolve_path(self, value: str, *, root: Optional[Union[str, Path]] = None) -> Path:
        """Resolve a profile path without changing the profile's identity."""

        path = Path(_path_value(value, "profile path")).expanduser()
        if path.is_absolute():
            return path
        base = Path(root) if root is not None else Path.cwd()
        return (base / path).resolve()

    def validate_files(self, *, root: Optional[Union[str, Path]] = None) -> None:
        """Require all static map assets before a mission can start."""

        paths = [self.navigation_map_path, self.static_scene_path]
        if self.pointcloud_map_path is not None:
            paths.append(self.pointcloud_map_path)
        missing = [str(self.resolve_path(path, root=root)) for path in paths
                   if not self.resolve_path(path, root=root).is_file()]
        if missing:
            raise KnownMapError("known-map assets are missing: " + ", ".join(missing))

    def navigation_coverage(self, *, root: Optional[Union[str, Path]] = None,
                            half_length_m: Optional[float] = None,
                            half_width_m: Optional[float] = None,
                            footprint_padding_m: Optional[float] = None) -> Mapping[str, object]:
        """Classify every generated stand using Nav2 trinary map semantics.

        A stand is ``free`` only when every cell touched by the complete padded
        rectangular footprint is free. Unknown and outside-map cells are kept
        conservative because the planner is configured with ``allow_unknown``
        disabled.
        """

        self.validate_files(root=root)
        map_yaml = self.resolve_path(self.navigation_map_path, root=root)
        try:
            metadata = yaml.safe_load(map_yaml.read_text(encoding="utf-8")) or {}
            image_path = map_yaml.parent / str(metadata["image"])
            image = Image.open(image_path).convert("L")
        except (KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
            raise KnownMapError(f"unable to read navigation map metadata: {error}") from error

        width, height = image.size
        resolution = float(metadata.get("resolution", 0.0))
        origin = metadata.get("origin")
        if resolution <= 0.0 or not isinstance(origin, (list, tuple)) or len(origin) != 3:
            raise KnownMapError("navigation map requires positive resolution and 3-value origin")
        origin_x, origin_y, origin_yaw = (float(value) for value in origin)
        if abs(origin_yaw) > 1.0e-9:
            raise KnownMapError("navigation coverage requires an axis-aligned map origin")
        occupied_thresh = float(metadata.get("occupied_thresh", 0.65))
        free_thresh = float(metadata.get("free_thresh", 0.196))
        negate = int(metadata.get("negate", 0))
        profile_extent = self.viewpoint_footprint_half_extent_m
        if half_length_m is None:
            half_length_m = float(profile_extent[0]) if profile_extent is not None else 0.46
        if half_width_m is None:
            half_width_m = float(profile_extent[1]) if profile_extent is not None else 0.45
        if footprint_padding_m is None:
            footprint_padding_m = float(self.viewpoint_footprint_padding_m)
        half_length = float(half_length_m) + float(footprint_padding_m)
        half_width = float(half_width_m) + float(footprint_padding_m)
        if not all(math.isfinite(value) and value > 0.0
                   for value in (half_length, half_width, resolution)):
            raise KnownMapError("navigation footprint dimensions must be finite and positive")

        def cell_state(cell_x: int, cell_y: int) -> str:
            if not (0 <= cell_x < width and 0 <= cell_y < height):
                return "outside"
            gray = int(image.getpixel((cell_x, height - 1 - cell_y)))
            value = float(gray) / 255.0
            occupancy = value if negate else 1.0 - value
            if occupancy > occupied_thresh:
                return "occupied"
            if occupancy < free_thresh:
                return "free"
            return "unknown"

        viewpoints = []
        radius = int(math.ceil(math.hypot(half_length, half_width) / resolution)) + 1
        for viewpoint in self.build_viewpoints(root=root):
            x, y = viewpoint.position_xy
            yaw = float(viewpoint.yaw_rad)
            cosine, sine = math.cos(yaw), math.sin(yaw)
            center_x = math.floor((x - origin_x) / resolution)
            center_y = math.floor((y - origin_y) / resolution)
            counts = {name: 0 for name in ("occupied", "unknown", "free", "outside")}
            for cell_y in range(center_y - radius, center_y + radius + 1):
                for cell_x in range(center_x - radius, center_x + radius + 1):
                    world_x = origin_x + (cell_x + 0.5) * resolution
                    world_y = origin_y + (cell_y + 0.5) * resolution
                    dx, dy = world_x - x, world_y - y
                    local_x = cosine * dx + sine * dy
                    local_y = -sine * dx + cosine * dy
                    if abs(local_x) <= half_length and abs(local_y) <= half_width:
                        counts[cell_state(cell_x, cell_y)] += 1
            state = ("occupied" if counts["occupied"] else
                     "unknown" if counts["unknown"] or counts["outside"] else "free")
            viewpoints.append({
                "viewpoint_id": viewpoint.viewpoint_id,
                "goal_map": [float(x), float(y), yaw],
                "center_cell": [center_x, center_y],
                "center_state": cell_state(center_x, center_y),
                "footprint_state": state,
                "footprint_cell_counts": counts,
            })
        return {
            "map_yaml": str(map_yaml),
            "footprint": {
                "half_length_m": float(half_length_m),
                "half_width_m": float(half_width_m),
                "padding_m": float(footprint_padding_m),
            },
            "viewpoints": viewpoints,
            "summary": {
                state: sum(item["footprint_state"] == state for item in viewpoints)
                for state in ("free", "unknown", "occupied")
            },
        }

    def validate_navigation_coverage(self, *, root: Optional[Union[str, Path]] = None,
                                     **kwargs) -> Mapping[str, object]:
        """Reject a known-map mission whose generated stands are not fully free."""

        report = self.navigation_coverage(root=root, **kwargs)
        blocked = [item["viewpoint_id"] for item in report["viewpoints"]
                   if item["footprint_state"] != "free"]
        if blocked:
            raise KnownMapError(
                "navigation map does not provide free space for complete viewpoints: "
                + ", ".join(blocked))
        return report

    def validate_navigation_reachability(self, *, root: Optional[Union[str, Path]] = None,
                                         **kwargs) -> Mapping[str, object]:
        """Fail-closed route-reachability gate for a known-map mission.

        The complete-footprint gate proves every stand has free space under the
        padded rectangular footprint, but that is necessary and **not**
        sufficient: a stand can be footprint-free yet only reachable through a
        passage the robot can translate through but cannot manoeuvre in (the v9
        ``shelf_group_1`` back-pocket pinch between the shelf top ``y=2.11`` and
        the delivery-table bottom ``y=3.22``).  Route reachability there is a
        dynamic property of the executed stack, not a static-map property, so
        any such stand must be named in ``viewpoint_route_unreachable``; the gate
        then hands the mission only the attested-reachable stands and records the
        rest as named route-unreachable failures.
        """

        report = dict(self.validate_navigation_coverage(root=root, **kwargs))
        generated = [item["viewpoint_id"] for item in report["viewpoints"]]
        unknown = [viewpoint_id for viewpoint_id in self.viewpoint_route_unreachable
                   if viewpoint_id not in generated]
        if unknown:
            raise KnownMapError(
                "viewpoint_route_unreachable names viewpoints the profile does not "
                "generate: " + ", ".join(unknown))
        unreachable = set(self.viewpoint_route_unreachable)
        report["route_reachability"] = {
            "reachable_viewpoints": [vid for vid in generated if vid not in unreachable],
            "route_unreachable_viewpoints": list(self.viewpoint_route_unreachable),
        }
        return report

    def reachable_viewpoints(self, *, root: Optional[Union[str, Path]] = None):
        """Return only the route-reachable stands (the mission navigation set)."""

        unreachable = set(self.viewpoint_route_unreachable)
        return tuple(viewpoint for viewpoint in self.build_viewpoints(root=root)
                     if viewpoint.viewpoint_id not in unreachable)

    def build_viewpoints(self, *, root: Optional[Union[str, Path]] = None):
        """Build legal shelf observation stands from the frozen shelf scene."""

        from .shelf_viewpoints import generate_shelf_viewpoints
        from .visual_grasp_scene import load_shelf_scene

        scene = load_shelf_scene(self.resolve_path(self.static_scene_path, root=root))
        if scene.frame_id != self.frame_id:
            raise KnownMapError(
                f"static scene frame {scene.frame_id!r} does not match {self.frame_id!r}")
        groups = scene.obstacle_groups or (("default", scene.obstacles),)
        footprint = None
        if self.viewpoint_footprint_half_extent_m is not None:
            padding = float(self.viewpoint_footprint_padding_m)
            footprint = (float(self.viewpoint_footprint_half_extent_m[0]) + padding,
                         float(self.viewpoint_footprint_half_extent_m[1]) + padding)
        viewpoints = []
        for group_id, obstacles in groups:
            prefix = f"shelf_view_{group_id}" if group_id != "default" else "shelf_view"
            viewpoints.extend(generate_shelf_viewpoints(
                obstacles,
                standoff_m=self.viewpoint_standoff_m,
                lateral_step_m=self.viewpoint_lateral_step_m,
                horizontal_fov_rad=self.viewpoint_horizontal_fov_rad,
                clearance_m=self.viewpoint_clearance_m,
                id_prefix=prefix,
                navigable_bounds=self.viewpoint_navigable_bounds_m,
                footprint_half_extent_m=footprint,
            ))
        return tuple(viewpoints)

    def validate_localization(self, quality: Mapping[str, object]) -> None:
        """Fail closed when the map pose is absent or explicitly unhealthy."""

        if not isinstance(quality, Mapping):
            raise KnownMapError("localization quality must be a mapping")
        if quality.get("converged") is not True:
            raise KnownMapError("known-map mission requires converged localization")
        if quality.get("localization_healthy") is False:
            raise KnownMapError("known-map mission localization is unhealthy")
        for key in ("position_rmse_m", "yaw_rmse_rad"):
            if key in quality and not math.isfinite(float(quality[key])):
                raise KnownMapError(f"localization quality {key} must be finite")

    def to_dict(self) -> Mapping[str, object]:
        return {
            "profile_id": self.profile_id,
            "map_id": self.map_id,
            "map_version": int(self.map_version),
            "frame_id": self.frame_id,
            "frozen": bool(self.frozen),
            "navigation_map_path": self.navigation_map_path,
            "pointcloud_map_path": self.pointcloud_map_path,
            "static_scene_path": self.static_scene_path,
            "localization_source": self.localization_source,
            "require_localization_quality": bool(self.require_localization_quality),
            "delivery_destination_id": self.delivery_destination_id,
            "target_semantics_only": bool(self.target_semantics_only),
            "target_pose_available": False,
            "mujoco_object_id_available": False,
            "viewpoint": {
                "source": "static_shelf_geometry",
                "standoff_m": float(self.viewpoint_standoff_m),
                "lateral_step_m": float(self.viewpoint_lateral_step_m),
                "horizontal_fov_rad": float(self.viewpoint_horizontal_fov_rad),
                "clearance_m": float(self.viewpoint_clearance_m),
                "navigable_bounds_m": (None if self.viewpoint_navigable_bounds_m is None
                                       else [float(value)
                                             for value in self.viewpoint_navigable_bounds_m]),
                "footprint_half_extent_m": (
                    None if self.viewpoint_footprint_half_extent_m is None
                    else [float(value) for value in self.viewpoint_footprint_half_extent_m]),
                "footprint_padding_m": float(self.viewpoint_footprint_padding_m),
                "route_unreachable_viewpoints": list(self.viewpoint_route_unreachable),
            },
        }


def load_known_map_profile(path: Union[str, Path], *, root: Optional[Union[str, Path]] = None,
                           require_files: bool = False) -> KnownMapProfile:
    """Load and validate a frozen known-map YAML profile."""

    profile_path = Path(path).expanduser()
    if not profile_path.is_file():
        raise KnownMapError(f"known-map profile not found: {profile_path}")
    try:
        document = yaml.safe_load(profile_path.read_text(encoding="utf-8")) or {}
    except yaml.YAMLError as error:
        raise KnownMapError(f"invalid known-map profile YAML: {error}") from error
    if not isinstance(document, Mapping):
        raise KnownMapError("known-map profile must be a mapping")
    _reject_target_priors(document)
    map_data = document.get("map")
    mission = document.get("mission")
    viewpoint = document.get("viewpoint")
    localization = document.get("localization")
    if not all(isinstance(value, Mapping) for value in (map_data, mission, viewpoint, localization)):
        raise KnownMapError("map, mission, viewpoint and localization sections are required")
    profile = KnownMapProfile(
        profile_id=_text(document.get("profile_id"), "profile_id"),
        map_id=_text(map_data.get("map_id"), "map.map_id"),
        map_version=int(map_data.get("map_version", 0)),
        frame_id=_text(map_data.get("frame_id"), "map.frame_id"),
        frozen=bool(map_data.get("frozen", False)),
        navigation_map_path=_path_value(map_data.get("navigation_map"), "map.navigation_map"),
        pointcloud_map_path=(None if map_data.get("pointcloud_map") in (None, "")
                             else _path_value(map_data.get("pointcloud_map"), "map.pointcloud_map")),
        static_scene_path=_path_value(map_data.get("static_scene"), "map.static_scene"),
        localization_source=_text(localization.get("source"), "localization.source"),
        require_localization_quality=bool(localization.get("require_quality", True)),
        delivery_destination_id=_text(mission.get("delivery_destination"),
                                      "mission.delivery_destination"),
        target_semantics_only=bool(mission.get("target_semantics_only", False)),
        target_pose_available=bool(mission.get("target_pose_available", False)),
        mujoco_object_id_available=bool(mission.get("mujoco_object_id_available", False)),
        viewpoint_standoff_m=_finite(viewpoint.get("standoff_m"), "viewpoint.standoff_m", positive=True),
        viewpoint_lateral_step_m=_finite(viewpoint.get("lateral_step_m"),
                                         "viewpoint.lateral_step_m", positive=True),
        viewpoint_horizontal_fov_rad=_finite(viewpoint.get("horizontal_fov_rad"),
                                             "viewpoint.horizontal_fov_rad", positive=True),
        viewpoint_clearance_m=_finite(viewpoint.get("clearance_m"),
                                      "viewpoint.clearance_m", positive=True),
        viewpoint_navigable_bounds_m=_optional_quad(
            viewpoint.get("navigable_bounds_m"), "viewpoint.navigable_bounds_m"),
        viewpoint_footprint_half_extent_m=_optional_pair(
            viewpoint.get("footprint_half_extent_m"), "viewpoint.footprint_half_extent_m"),
        viewpoint_footprint_padding_m=_finite(viewpoint.get("footprint_padding_m", 0.02),
                                              "viewpoint.footprint_padding_m"),
        viewpoint_route_unreachable=_string_tuple(
            viewpoint.get("route_unreachable_viewpoints"),
            "viewpoint.route_unreachable_viewpoints"),
    )
    profile.validate()
    if require_files:
        profile.validate_files(root=root if root is not None else profile_path.parent)
    return profile


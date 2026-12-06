"""D3 adapter contract: pure-vision ``search_and_pick`` result composition.

Stage 8.6 D3 wires the natural-language skill call ``search_and_pick(query,
color)`` onto the v9 pure-vision chain:

    v9 ActiveSearch (route-reachable viewpoints only)
        -> TargetObservation (pure vision, ``selected_object_id=null``)
        -> Stage-6 online visual grasp backend
        -> optional Stage-7 carry/deliver.

This module is deliberately ROS-free and MuJoCo-free.  It performs three jobs
that a reviewer can replay offline:

* **Named failures.**  Every fail-closed terminal of the search (absent /
  wrong-class / occluded / ambiguous / invalid-depth / stale / not-settled /
  cancelled / timeout / navigation failure) is folded onto exactly one named
  reason, so a failure is never silently dropped from the denominator.
* **Composite result.**  It builds the ``search`` object the delivery contract
  requires -- ``search.outcome == "authorized"`` with ``attachment_verified``
  and ``grasp.{grasp_verified, transport_safe}`` all true only when the visual
  observation was genuinely authorised *and* the separate Stage-6 grasp backend
  independently verified attachment.  A found image alone never becomes success.
* **Identity gate.**  A model-facing skill call may only carry the registered
  arguments; free coordinates, poses, velocities, paths, debug handles and the
  simulator ``object_id`` are rejected before any motion.

Nothing here reads a simulator pose or the MuJoCo object id; every result stays
``physical_verification=false``.
"""

from __future__ import annotations

import math
from typing import Mapping, Optional

from .tool_surface import (
    FORBIDDEN_ARGUMENT_NAMES,
    MODEL_FACING_ARGUMENTS,
    MODEL_FACING_TOOLS,
    REGISTERED_VALUES,
    TEXT_BOUNDS,
    check_argument_names,
)

# --- named, fail-closed terminals -------------------------------------------

# The plan's D3 failure vocabulary plus the ActiveSearch terminals it extends.
NAMED_SEARCH_FAILURES = (
    "target_absent",
    "wrong_class",
    "target_occluded",
    "ambiguous_candidates",
    "invalid_depth",
    "stale_frame",
    "not_settled",
    "empty_slot",
    "below_confidence",
    "not_authorizable",
    "localization_failure",
    "no_route_reachable_viewpoint",
    "navigation_failure",
    "safety_stop",
    "cancelled",
    "timeout",
)

# ``target_search_contract.resolve_search_target`` reasons that already carry
# the exact named vocabulary.
_TARGET_SEARCH_REASONS = frozenset({
    "ambiguous_candidates",
    "wrong_class",
    "target_occluded",
    "empty_slot",
    "below_confidence",
    "target_absent",
    "not_authorizable",
})

# ``active_search`` terminal outcomes -> named search failure.
_ACTIVE_SEARCH_OUTCOMES = {
    "not_found": "target_absent",
    "ambiguous": "ambiguous_candidates",
    "invalid_depth": "invalid_depth",
    "stale_frame": "stale_frame",
    "not_settled": "not_settled",
    "cancelled": "cancelled",
    "timeout": "timeout",
}


class SearchAndPickContractError(ValueError):
    """Raised when a result or skill call violates the D3 adapter contract."""


def classify_search_report(report: Mapping[str, object] | None) -> Optional[str]:
    """Return the single named failure for a non-``found`` search, else ``None``.

    A ``found`` report authorizes nothing on its own (the grasp backend still has
    to verify attachment); ``classify_search_report`` therefore only classifies
    the *search* stage, never success.
    """

    if not report:
        return "target_absent"
    outcome = report.get("outcome")
    if outcome == "found":
        return None
    # A probe may have aborted before the state machine finished (navigation
    # failure, safety stop, localization failure).  That abort reason is a
    # first-class named terminal and must not be masked by a generic absence.
    abort = report.get("failure")
    if abort in NAMED_SEARCH_FAILURES:
        return abort
    history = report.get("history") or []
    specific = None
    for entry in reversed(list(history)):
        if isinstance(entry, Mapping):
            reason = entry.get("resolution_reason")
            if reason in _TARGET_SEARCH_REASONS:
                specific = reason
                break
    if outcome in _ACTIVE_SEARCH_OUTCOMES:
        # ``not_found`` prefers the last explicit per-viewpoint reason (e.g.
        # ``wrong_class`` / ``target_occluded``) over the generic absence.
        if outcome == "not_found" and specific is not None:
            return specific
        return _ACTIVE_SEARCH_OUTCOMES[outcome]
    if specific is not None:
        return specific
    return "target_absent"


def identity_gate(observation: Mapping[str, object] | None) -> dict:
    """Reject any observation that is not a pure-vision visual identity.

    The online identity is a frame-derived ``track_...`` token with a null
    ``selected_object_id`` / ``mujoco_object_id``.  A simulator identity is a
    hard contract violation, not a recoverable state.
    """

    if not observation:
        raise SearchAndPickContractError("search_and_pick requires a visual observation")
    track = observation.get("perception_track_id")
    if not isinstance(track, str) or not track.startswith("track_"):
        raise SearchAndPickContractError(
            "search_and_pick identity must be a frame-derived perception_track_id")
    for key in ("selected_object_id", "mujoco_object_id", "object_id", "oracle_object_id"):
        if observation.get(key) is not None:
            raise SearchAndPickContractError(
                f"search_and_pick observation leaked a simulator identity ({key})")
    source = str(observation.get("source") or "")
    if "oracle" in source.lower() or "mujoco" in source.lower():
        raise SearchAndPickContractError(
            "search_and_pick observation source is a simulator/oracle observation")
    return {
        "perception_track_id": track,
        "selected_object_id": None,
        "mujoco_object_id": None,
        "identity_source": "visual_frame_candidate",
        "source": source,
    }


def compose_search_and_pick_result(*, request_id: str, observation: Mapping[str, object],
                                   search_report: Mapping[str, object],
                                   grasp: Mapping[str, object] | None,
                                   stopped_confirmed: bool,
                                   backend: str) -> dict:
    """Build the composite ``search_and_pick`` result for the skill store.

    Only an authorised pure-vision observation *and* an independently verified
    Stage-6 grasp/transport may produce ``outcome == "authorized"`` with
    ``attachment_verified`` and ``grasp.{grasp_verified, transport_safe}`` true.
    Anything else is fail-closed and named.
    """

    failure = classify_search_report(search_report)
    # ``grasp`` is a *normalised verification summary* owned by the probe, not the
    # raw Stage-6 evaluation object.  Only booleans, an arm name and an opaque
    # reference cross this boundary, so no MuJoCo object id can leak into the
    # perception ``search`` object (the raw evaluation stays in the probe's
    # separate evaluation section).
    grasp_report = dict(grasp or {})
    grasp_verified = bool(grasp_report.get("grasp_verified"))
    transport_safe = bool(grasp_report.get("transport_safe"))
    attachment_evidence_valid = bool(grasp_report.get("attachment_evidence_valid"))
    attached_arm = grasp_report.get("attached_arm")
    attachment_verified = bool(
        grasp_verified and transport_safe
        and (attachment_evidence_valid or attached_arm is not None)
        and not grasp_report.get("fail_closed"))
    reasons = []
    if failure is not None:
        reasons.append(failure)
    elif grasp and not attachment_verified:
        reasons.append("grasp_backend:attachment_not_verified")
    if stopped_confirmed is not True:
        reasons.append("stopped_not_confirmed")

    identity = None
    if observation:
        identity = identity_gate(observation)

    authorized = bool(
        failure is None and attachment_verified and stopped_confirmed is True)
    search = {
        "tool": "search_and_pick",
        "outcome": "authorized" if authorized else (failure or "grasp_backend_failed"),
        "requested_color": search_report.get("color") if search_report else None,
        "viewpoints_total": (search_report or {}).get("viewpoints_total"),
        "viewpoints_observed": (search_report or {}).get("viewpoints_observed"),
        "history": list((search_report or {}).get("history") or []),
        "map_profile": (search_report or {}).get("map_profile"),
        "perception_track_id": (identity or {}).get("perception_track_id"),
        "selected_object_id": None,
        "target_observation": dict(observation) if observation else None,
        "identity": identity,
        "attachment_verified": attachment_verified,
        "grasp": {
            "grasp_verified": grasp_verified,
            "transport_safe": transport_safe,
            "attachment_evidence_valid": attachment_evidence_valid,
            "backend": backend,
            "attached_arm": attached_arm,
            "evaluation_ref": grasp_report.get("evaluation_ref"),
            "physical_verification": False,
        },
        "physical_verification": False,
    }
    return {
        "tool": "search_and_pick",
        "request_id": request_id,
        "scope": "d3_nl_v9_pure_vision_search_and_pick_NOT_PHYSICAL",
        "physical_verification": False,
        "success": authorized,
        "stopped_confirmed": bool(stopped_confirmed),
        "search": search,
        "failure_reasons": reasons,
    }


def compose_search_and_pick_failure(*, request_id: str, search_report: Mapping[str, object] | None,
                                    detail: str = "", stopped_confirmed: bool = False) -> dict:
    """Fail-closed composite when no grasp backend ran (search did not authorize)."""

    failure = classify_search_report(search_report)
    reasons = [failure or "search_not_authorized"]
    if detail:
        reasons.append(detail)
    return {
        "tool": "search_and_pick",
        "request_id": request_id,
        "scope": "d3_nl_v9_pure_vision_search_and_pick_NOT_PHYSICAL",
        "physical_verification": False,
        "success": False,
        "stopped_confirmed": bool(stopped_confirmed),
        "search": {
            "tool": "search_and_pick",
            "outcome": failure or "not_authorized",
            "perception_track_id": None,
            "selected_object_id": None,
            "target_observation": None,
            "attachment_verified": False,
            "grasp": {"grasp_verified": False, "transport_safe": False,
                      "backend": None, "physical_verification": False},
            "physical_verification": False,
        },
        "failure_reasons": reasons,
    }


# --- natural-language skill-call gate ---------------------------------------

def validate_skill_call(name: str, arguments: Mapping[str, object]) -> None:
    """Reject a decomposed skill call that leaks coordinates, paths or identity.

    Mirrors the model-facing surface exactly: only the registered arguments are
    allowed, enum-like arguments are narrowed to the runtime-validated values,
    free text is length-bounded, and ``grasp_object`` can never carry the
    simulator ``object_id``.  RoboBrain2.5 may only decompose an instruction
    into such calls -- never a pose, a velocity or a slot coordinate.
    """

    if name not in MODEL_FACING_TOOLS:
        raise SearchAndPickContractError(f"{name!r} is not a model-facing skill")
    if not isinstance(arguments, Mapping):
        raise SearchAndPickContractError("skill arguments must be an object")
    check_argument_names(name, arguments)
    expected = set(MODEL_FACING_ARGUMENTS[name])
    if set(arguments) != expected:
        raise SearchAndPickContractError(
            f"{name}: model may not inject request_id/timeout/coordinates; "
            f"expected {sorted(expected)}, got {sorted(arguments)}")
    if name == "grasp_object" and "object_id" in arguments:
        raise SearchAndPickContractError(
            "grasp_object must accept a visual perception_track_id, never object_id")
    for key, value in arguments.items():
        if key in FORBIDDEN_ARGUMENT_NAMES:
            raise SearchAndPickContractError(f"{name}.{key} leaks a free coordinate/debug handle")
        if key in REGISTERED_VALUES:
            if value not in REGISTERED_VALUES[key]:
                raise SearchAndPickContractError(
                    f"{name}.{key}={value!r} is not a registered value "
                    f"{sorted(REGISTERED_VALUES[key])}")
        elif key in TEXT_BOUNDS:
            low, high = TEXT_BOUNDS[key]
            if not isinstance(value, str) or not low <= len(value) <= high:
                raise SearchAndPickContractError(
                    f"{name}.{key} must be a string of length {low}-{high}")
        elif not (isinstance(value, (str, int, float)) and not isinstance(value, bool)):
            raise SearchAndPickContractError(f"{name}.{key} has an unsupported value type")
    if name == "search_and_pick":
        query = arguments.get("query")
        if not isinstance(query, str) or not query.strip():
            raise SearchAndPickContractError("search_and_pick.query must be non-empty natural language")
    # Defence in depth: a non-finite number is never a legal skill argument.
    for key, value in arguments.items():
        if isinstance(value, float) and not math.isfinite(value):
            raise SearchAndPickContractError(f"{name}.{key} must be finite")


def model_facing_tool_schemas() -> dict:
    """JSON schemas for the model-facing tools, derived from the canonical surface.

    Used to advertise the *exact* allow-list to the RoboBrain2.5 front-end so the
    model can only express registered skill calls -- never request IDs, timeouts,
    coordinates, poses or the simulator object id.
    """

    schemas = {}
    for name in MODEL_FACING_TOOLS:
        properties = {}
        for key in MODEL_FACING_ARGUMENTS[name]:
            spec = {"type": "string"}
            if key in REGISTERED_VALUES:
                spec["enum"] = list(REGISTERED_VALUES[key])
            elif key in TEXT_BOUNDS:
                low, high = TEXT_BOUNDS[key]
                spec["minLength"], spec["maxLength"] = low, high
            properties[key] = spec
        schemas[name] = {
            "type": "object", "properties": properties,
            "required": list(MODEL_FACING_ARGUMENTS[name]),
            "additionalProperties": False,
        }
    return schemas

#!/usr/bin/env python3
"""Drive the online known-map ``search_and_pick`` skill on the formal v9 Nav2 chain.

Simulation-only evidence collector.  It talks to the isolated
``openflex_roboos_bridge`` HTTP gateway (default ``127.0.0.1:18553``) that hosts
``SearchSkill``; when the known-map profile is configured the skill navigates to
each route-reachable frozen shelf viewpoint with the formal Nav2
``NavigateToPose`` action and captures one synchronized head-camera RGB-D frame
per stop.  The candidate is resolved from the live image (never the oracle
object id), and the search outcome plus every per-stop resolution is written as
stdout/JSON evidence.

It never starts grasping, never commands MoveIt and never reads the target pose
or the MuJoCo object id.  Failures stay in the denominator and are recorded with
their named reason.  The server-side per-attempt evidence is written by the
bridge under ``local_dependencies/openflex_roboos/runs/search_<request_id>/``.

Launch the v9 Nav2 chain (``scripts/run_openflex_v9_nav2.sh``) and the bridge
node first, then run:

    python3 scripts/run_openflex_v9_known_map_search.py \
        --query '红色的快递盒' --color red --timeout 300 \
        --output artifacts/v9_known_map_search.json
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
import urllib.request

ROOT = Path(__file__).resolve().parents[1]


def _post(gateway: str, route: str, arguments: dict, timeout: float = 10.0) -> dict:
    body = json.dumps(arguments).encode()
    request = urllib.request.Request(
        f"http://{gateway}{route}", data=body, method="POST",
        headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return json.loads(response.read().decode())


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gateway", default="127.0.0.1:18553")
    parser.add_argument("--query", default="红色的快递盒")
    parser.add_argument("--color", default="red")
    parser.add_argument("--request-id", default=None)
    parser.add_argument("--timeout", type=float, default=300.0,
                        help="skill budget in seconds (passed to the skill)")
    parser.add_argument("--poll-timeout", type=float, default=None,
                        help="wall-clock wait for the skill to finish "
                             "(default: skill timeout + 120 s)")
    parser.add_argument("--output", type=Path, required=True)
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    request_id = args.request_id or f"v9_known_map_search_{int(time.time())}"
    poll_timeout = args.poll_timeout or (args.timeout + 120.0)

    payload = {"query": args.query, "request_id": request_id,
               "timeout_sec": float(args.timeout), "color": args.color}

    report = {
        "scope": "v9_known_map_online_search_MuJoCo_NOT_PHYSICAL",
        "physical_verification": False,
        "object_detection": True,
        "grasp_executed": False,
        "gateway": args.gateway,
        "request_id": request_id,
        "query": args.query,
        "color": args.color,
        "accepted": None,
        "terminal": None,
        "evidence_dir": str((ROOT / "local_dependencies/openflex_roboos/runs"
                             / f"search_{request_id}").relative_to(ROOT)),
        "attempt_summaries": [],
    }

    try:
        accepted = _post(args.gateway, "/search_and_pick", payload)
    except Exception as error:  # noqa: BLE001 - gateway may not be up yet
        report["error"] = f"submit failed: {type(error).__name__}: {error}"
        _write(args.output, report)
        print(json.dumps({"result": "SUBMIT_FAILED", "output": str(args.output)}))
        return 2
    report["accepted"] = accepted

    deadline = time.monotonic() + poll_timeout
    terminal = accepted
    while isinstance(terminal, dict) and terminal.get("status") == "running":
        if time.monotonic() > deadline:
            report["error"] = f"{request_id} still running after {poll_timeout:.0f}s"
            break
        time.sleep(0.5)
        try:
            terminal = _post(args.gateway, "/status", {"request_id": request_id})
        except Exception as error:  # noqa: BLE001 - transient
            report["error"] = f"status poll failed: {type(error).__name__}: {error}"
            continue
    report["terminal"] = terminal

    # Collect the per-attempt resolutions the bridge wrote for this request.
    directory = ROOT / report["evidence_dir"]
    if directory.is_dir():
        for path in sorted(directory.glob("attempt*_resolution.json")):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
            except ValueError:
                continue
            report["attempt_summaries"].append({
                "attempt": data.get("attempt"),
                "frame_ref": data.get("frame_ref"),
                "outcome": data.get("outcome"),
                "reason": data.get("reason"),
                "selection_reason": data.get("selection_reason"),
                "known_map_viewpoint": (data.get("known_map_viewpoint") or {}).get("viewpoint_id"),
                "has_target_observation": data.get("target_observation") is not None,
            })

    _write(args.output, report)
    search = (terminal or {}).get("known_map_search") or {}
    print(json.dumps({"result": "DONE",
                      "status": (terminal or {}).get("status"),
                      "search_outcome": search.get("outcome"),
                      "viewpoints_observed": search.get("viewpoints_observed"),
                      "attempts": len(report["attempt_summaries"]),
                      "output": str(args.output)}, ensure_ascii=False))
    return 0


def _write(path: Path, value: dict) -> None:
    path = path.resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                    encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())

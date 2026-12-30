#!/usr/bin/env python3
"""Reusable paired generalization benchmark harness for AetherSwarm (Phase 6E).

Compares two git checkouts / source trees (e.g., Phase 6C vs Phase 6D) across
identical, deterministic, fixed-seed 2700-tick missions covering:
  - Spatial profiles: near_gcs, full_arena, corner_biased, clustered
  - Fleet sizes: 5, 8, 10, 13
  - Visibility profiles: known (10 known), hidden (5 known + 5..7 hidden/emerging)
  - Disjoint splits: eval (3 seeds/cell = 96), inspected_holdout (legacy 20000..20310,
    1 seed/cell = 32), and optional reserved final_test (30000..30310, untouched).
  - Corridor configs reported separately: orig_400_600 (N=5,8,10) vs widened_360_640 (N=13).

Use --manifest <path> to compare versions on an exact frozen manifest (verified by SHA-256).
For comparing future handoff policies, point --tree-a and --tree-b at the same corrected
safety core so safety-core changes are never confounded with handoff-policy changes.

Each worker runs in a clean child Python process with PYTHONPATH pinned to the
target tree's src directory so trees never cross-contaminate imports. Raw traces
and full per-run artifacts stay outside the repository unless explicitly routed.

Usage:
  python scripts/benchmark_generalization.py \
    --tree-a ../src6c --label-a 6C --sha-a c663ec28c8c22ac1ec6fe472775f9a5ee0f88af0 \
    --tree-b ../src6d --label-b 6D --sha-b 9fc5123b2ec245be65d0002700ee90d87a568c51 \
    --output-dir ../bench6e --workers 10
"""
from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from hashlib import sha256
from itertools import combinations
import json
import math
import os
from pathlib import Path
import random
import statistics
import subprocess
import sys
import time
import traceback
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from generate_scenario import (
    generate_scenario_dict,
    sample_random_hidden_pois,
    sample_random_pois,
)

GCS_POS = (-75.0, 500.0)
ARENA_SIZE = 1000.0
COMM_RANGE_M = 100.0
EFF_RANGE_M = 95.0
FOV_RADIUS_M = 40.0
SPEED_LIMIT_MPS = 5.0
MAX_SORTIE_S = 1200.0
MIN_SEP_M = 20.0
MISSION_DURATION_S = 2700.0

SPATIAL_PROFILES = ("near_gcs", "full_arena", "corner_biased", "clustered")
FLEET_SIZES = (5, 8, 10, 13)
VISIBILITY_PROFILES = ("known", "hidden")

CORNER_BOXES = (
    ((5.0, 250.0), (5.0, 250.0)),
    ((5.0, 250.0), (750.0, 995.0)),
    ((750.0, 995.0), (5.0, 250.0)),
    ((750.0, 995.0), (750.0, 995.0)),
)


def _corridor_path_len(gcs: tuple[float, float], target: tuple[float, float], cor_y: tuple[float, float]) -> float:
    """Mirror compute_corridor_path length without importing a specific tree."""
    x0, y0 = gcs
    x1, y1 = target
    pts = [gcs, target]
    if (x0 < 0.0 and x1 >= 0.0) or (x0 >= 0.0 and x1 < 0.0):
        denom = x1 - x0
        if abs(denom) > 1e-9:
            yc = y0 + ((0.0 - x0) / denom) * (y1 - y0)
            if yc < cor_y[0] + 1.0 or yc > cor_y[1] - 1.0:
                pts = [gcs, (0.0, 500.0), target]
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def sample_corner_pois(
    seed: int,
    count: int,
    *,
    hidden: bool = False,
    window: tuple[float, float] = (0.0, 300.0),
) -> list[dict[str, Any]]:
    """Deterministically sample POIs uniformly across the four arena corner quadrants."""
    rng = random.Random(seed + (50000 if hidden else 0))
    priorities = _sample_priorities(rng, count, hidden=hidden)
    items: list[dict[str, Any]] = []
    used_times: set[float] = set()
    for i in range(count):
        (x0, x1), (y0, y1) = CORNER_BOXES[rng.randrange(len(CORNER_BOXES))]
        px = round(rng.uniform(x0, x1), 2)
        py = round(rng.uniform(y0, y1), 2)
        t_val = _sample_time(rng, window, used_times if hidden else None, i)
        if hidden:
            items.append({
                "id": f"hidden_poi_{i + 1:02d}",
                "position": [px, py],
                "priority": priorities[i],
                "emergence_time": t_val,
                "service_duration": 2.0,
                "hidden": True,
            })
        else:
            items.append({
                "id": f"poi_{i + 1:02d}",
                "position": [px, py],
                "priority": priorities[i],
                "spawn_time": t_val,
                "service_duration": 2.0,
            })
    key_t = "emergence_time" if hidden else "spawn_time"
    items.sort(key=lambda item: (item[key_t], item["id"]))
    return items


def sample_clustered_pois(
    seed: int,
    count: int,
    *,
    hidden: bool = False,
    window: tuple[float, float] = (0.0, 300.0),
    cluster_radius_m: float = 90.0,
) -> tuple[list[dict[str, Any]], list[list[float]]]:
    """Deterministically sample POIs around two seeded cluster centers inside [80, 720]x[150, 850]."""
    center_rng = random.Random(seed + 90000)
    centers: list[tuple[float, float]] = []
    while len(centers) < 2:
        cx = round(center_rng.uniform(80.0, 720.0), 2)
        cy = round(center_rng.uniform(150.0, 850.0), 2)
        if math.dist((cx, cy), GCS_POS) <= 800.0:
            centers.append((cx, cy))

    rng = random.Random(seed + (50000 if hidden else 0))
    priorities = _sample_priorities(rng, count, hidden=hidden)
    items: list[dict[str, Any]] = []
    used_times: set[float] = set()
    for i in range(count):
        cx, cy = centers[i % len(centers)]
        angle = rng.uniform(0.0, 2.0 * math.pi)
        radius = cluster_radius_m * math.sqrt(rng.random())
        px = round(max(5.0, min(ARENA_SIZE - 5.0, cx + radius * math.cos(angle))), 2)
        py = round(max(5.0, min(ARENA_SIZE - 5.0, cy + radius * math.sin(angle))), 2)
        t_val = _sample_time(rng, window, used_times if hidden else None, i)
        if hidden:
            items.append({
                "id": f"hidden_poi_{i + 1:02d}",
                "position": [px, py],
                "priority": priorities[i],
                "emergence_time": t_val,
                "service_duration": 2.0,
                "hidden": True,
            })
        else:
            items.append({
                "id": f"poi_{i + 1:02d}",
                "position": [px, py],
                "priority": priorities[i],
                "spawn_time": t_val,
                "service_duration": 2.0,
            })
    key_t = "emergence_time" if hidden else "spawn_time"
    items.sort(key=lambda item: (item[key_t], item["id"]))
    return items, [list(c) for c in centers]


def _sample_priorities(rng: random.Random, count: int, *, hidden: bool) -> list[int]:
    if not hidden:
        return [rng.choice([1, 2, 3]) for _ in range(count)]
    if count <= 0:
        return []
    hi = rng.randint(1, min(4, count))
    prios = [3] * hi + [rng.choice([1, 2]) for _ in range(count - hi)]
    rng.shuffle(prios)
    return prios


def _sample_time(
    rng: random.Random,
    window: tuple[float, float],
    used: set[float] | None,
    idx: int,
) -> float:
    if used is None:
        return round(rng.uniform(window[0], window[1]), 1)
    for _ in range(10000):
        t_val = round(rng.uniform(window[0], window[1]), 1)
        if t_val not in used:
            used.add(t_val)
            return t_val
    t_val = round(window[0] + idx * 0.1, 1)
    used.add(t_val)
    return t_val


def analyze_geometry(scenario_dict: dict[str, Any]) -> dict[str, Any]:
    """Compute simplified necessary reachability and sortie bounds.

    These bounds are NOT sufficient proofs of complete dynamic feasibility:
    they ignore separation detours, concurrent contention, relay handoffs,
    and recharge scheduling.
    """
    gcs = tuple(scenario_dict["gcs_position"])
    cor_y = tuple(scenario_dict["challenge_profile"]["airspace"]["corridor_bounds_y"])
    n_uavs = len(scenario_dict["uavs"])
    all_pois = list(scenario_dict.get("tasks", [])) + list(scenario_dict.get("hidden_pois", []))

    poi_stats = []
    for p in all_pois:
        pos = tuple(p["position"])
        d_gcs = math.dist(gcs, pos)
        d_path = _corridor_path_len(gcs, pos, cor_y)
        # Hard lower bound (100 m hop, 40 m sensor FOV, straight line to GCS)
        eff_dist_hard = max(0.0, d_gcs - FOV_RADIUS_M)
        min_hops_hard = max(1, math.ceil(eff_dist_hard / COMM_RANGE_M)) if eff_dist_hard > 0 else 1
        # Conservative planner bound (95 m hop, 40 m FOV, corridor path)
        eff_dist_plan = max(0.0, d_path - FOV_RADIUS_M)
        min_hops_plan = max(1, math.ceil(eff_dist_plan / EFF_RANGE_M)) if eff_dist_plan > 0 else 1
        rt_s = (2.0 * d_path) / SPEED_LIMIT_MPS + float(p.get("service_duration", 2.0)) + 20.0
        poi_stats.append({
            "id": p["id"],
            "hidden": bool(p.get("hidden", False)),
            "d_gcs_m": round(d_gcs, 2),
            "d_path_m": round(d_path, 2),
            "min_uavs_hard100_fov40": min_hops_hard,
            "min_uavs_eff95_fov40": min_hops_plan,
            "single_sortie_rt_s": round(rt_s, 2),
            "reachable_hard100_fov40": min_hops_hard <= n_uavs,
            "reachable_eff95_fov40": min_hops_plan <= n_uavs,
            "sortie1200_ok": rt_s <= MAX_SORTIE_S,
        })

    n_hard = sum(s["reachable_hard100_fov40"] for s in poi_stats)
    n_plan = sum(s["reachable_eff95_fov40"] for s in poi_stats)
    n_sortie = sum(s["sortie1200_ok"] for s in poi_stats)
    n_total = len(poi_stats)
    return {
        "assumptions": (
            "Static necessary bounds only (comm_range=100m, planner_eff=95m, fov=40m, "
            "speed=5m/s, sortie=1200s, single-chain ignoring separation/handoffs/contention). "
            "Not proof of complete dynamic feasibility."
        ),
        "total_configured_pois": n_total,
        "max_d_gcs_m": max((s["d_gcs_m"] for s in poi_stats), default=0.0),
        "mean_d_gcs_m": round(sum(s["d_gcs_m"] for s in poi_stats) / n_total, 2) if n_total else 0.0,
        "max_min_uavs_hard100_fov40": max((s["min_uavs_hard100_fov40"] for s in poi_stats), default=0),
        "max_min_uavs_eff95_fov40": max((s["min_uavs_eff95_fov40"] for s in poi_stats), default=0),
        "reachable_count_hard100_fov40": n_hard,
        "reachable_count_eff95_fov40": n_plan,
        "sortie1200_ok_count": n_sortie,
        "all_pois_reachable_hard100_fov40": n_hard == n_total,
        "all_pois_reachable_eff95_fov40": n_plan == n_total,
        "any_poi_exceeds_fleet_hard100_fov40": n_hard < n_total,
        "any_poi_exceeds_fleet_eff95_fov40": n_plan < n_total,
        "all_pois_exceed_fleet_hard100_fov40": n_hard == 0,
        "any_poi_exceeds_sortie1200_roundtrip": n_sortie < n_total,
    }


def build_scenario(
    spatial: str,
    fleet_size: int,
    visibility: str,
    seed: int,
    split: str,
) -> dict[str, Any]:
    """Build one deterministic scenario dict plus metadata and SHA-256."""
    num_known = 10 if visibility == "known" else 5
    hidden_count = 0 if visibility == "known" else random.Random(seed + 50000).randint(5, 7)
    gen_params: dict[str, Any] = {
        "spatial": spatial,
        "fleet_size": fleet_size,
        "visibility": visibility,
        "num_known": num_known,
        "num_hidden": hidden_count,
        "spawn_window_s": [0.0, 300.0],
        "emergence_window_s": [0.0, 300.0],
        "gcs_position": list(GCS_POS),
        "comm_range_m": COMM_RANGE_M,
        "min_separation_m": MIN_SEP_M,
        "speed_limit_mps": SPEED_LIMIT_MPS,
        "mission_duration_s": MISSION_DURATION_S,
        "battery_capacity_wh": 7560.0,
    }

    if spatial == "near_gcs":
        x_range, y_range, max_r = (5.0, 320.0), (280.0, 720.0), 350.0
        gen_params.update(x_range=list(x_range), y_range=list(y_range), max_radius_m=max_r)
        tasks = sample_random_pois(seed=seed, num_pois=num_known, x_range=x_range, y_range=y_range, max_radius=max_r)
        hidden = sample_random_hidden_pois(seed=seed, num_hidden_pois=hidden_count, x_range=x_range, y_range=y_range, max_radius=max_r)
    elif spatial == "full_arena":
        x_range, y_range, max_r = (5.0, 995.0), (5.0, 995.0), None
        gen_params.update(x_range=list(x_range), y_range=list(y_range), max_radius_m=None)
        tasks = sample_random_pois(seed=seed, num_pois=num_known, x_range=x_range, y_range=y_range, max_radius=max_r)
        hidden = sample_random_hidden_pois(seed=seed, num_hidden_pois=hidden_count, x_range=x_range, y_range=y_range, max_radius=max_r)
    elif spatial == "corner_biased":
        gen_params.update(corner_boxes=CORNER_BOXES, max_radius_m=None)
        tasks = sample_corner_pois(seed=seed, count=num_known, hidden=False)
        hidden = sample_corner_pois(seed=seed, count=hidden_count, hidden=True) if hidden_count else []
    elif spatial == "clustered":
        gen_params.update(cluster_radius_m=90.0, num_clusters=2, center_bounds=[[80.0, 720.0], [150.0, 850.0]], max_center_radius_m=800.0)
        tasks, centers = sample_clustered_pois(seed=seed, count=num_known, hidden=False)
        hidden, _ = sample_clustered_pois(seed=seed, count=hidden_count, hidden=True) if hidden_count else ([], centers)
        gen_params["cluster_centers"] = centers
    else:
        raise ValueError(f"Unknown spatial profile: {spatial}")

    scenario_dict = generate_scenario_dict(
        seed=seed,
        tasks=tasks,
        hidden_pois=hidden or None,
        num_uavs=fleet_size,
        arena_size=ARENA_SIZE,
        gcs_pos=GCS_POS,
        mission_duration=MISSION_DURATION_S,
        speed_limit=SPEED_LIMIT_MPS,
        comm_range=COMM_RANGE_M,
        min_separation=MIN_SEP_M,
    )
    # 13 UAVs spaced at 20 m span y in [380, 620]; widen corridor bounds so
    # staging pads and RTH lanes remain distinct without clamping collisions.
    corridor_y = [360.0, 640.0] if fleet_size == 13 else [400.0, 600.0]
    scenario_dict["challenge_profile"]["airspace"]["corridor_bounds_y"] = corridor_y
    gen_params["corridor_bounds_y"] = corridor_y
    gen_params["staging_pad_radius_m"] = scenario_dict["challenge_profile"]["airspace"]["staging_pad_radius_m"]

    canonical = json.dumps(scenario_dict, sort_keys=True, separators=(",", ":")).encode("utf-8")
    scen_sha = sha256(canonical).hexdigest()
    return {
        "scenario_id": f"{spatial}_N{fleet_size:02d}_{visibility}_s{seed}_{split}",
        "spatial": spatial,
        "fleet_size": fleet_size,
        "visibility": visibility,
        "seed": seed,
        "split": split,
        "scenario_sha256": scen_sha,
        "generator_params": gen_params,
        "geometry": analyze_geometry(scenario_dict),
        "scenario_dict": scenario_dict,
    }


def build_manifest(
    eval_reps: int = 3,
    holdout_reps: int = 1,
    holdout_split: str = "inspected_holdout",
) -> list[dict[str, Any]]:
    """Build deterministic benchmark matrix (default: 4x4x2x4 = 128 scenarios)."""
    entries: list[dict[str, Any]] = []
    cell_idx = 0
    for spatial in SPATIAL_PROFILES:
        for fleet_size in FLEET_SIZES:
            for visibility in VISIBILITY_PROFILES:
                for rep in range(eval_reps):
                    seed = 10000 + cell_idx * 10 + rep
                    entries.append(build_scenario(spatial, fleet_size, visibility, seed, "eval"))
                for rep in range(holdout_reps):
                    seed = 20000 + cell_idx * 10 + rep
                    entries.append(build_scenario(spatial, fleet_size, visibility, seed, holdout_split))
                cell_idx += 1
    return entries


def build_reserved_final_test_manifest(reps: int = 1) -> list[dict[str, Any]]:
    """Generate untouched final-test seed metadata (seeds 30000..30310, 1/cell = 32).

    Do NOT execute, inspect outcomes of, or tune policies on these seeds during development.
    """
    entries: list[dict[str, Any]] = []
    cell_idx = 0
    for spatial in SPATIAL_PROFILES:
        for fleet_size in FLEET_SIZES:
            for visibility in VISIBILITY_PROFILES:
                for rep in range(reps):
                    seed = 30000 + cell_idx * 10 + rep
                    entries.append(build_scenario(spatial, fleet_size, visibility, seed, "final_test_reserved"))
                cell_idx += 1
    return entries


def load_frozen_manifest(manifest_path: Path) -> list[dict[str, Any]]:
    """Load a saved manifest JSON and verify each scenario's SHA-256."""
    raw = json.loads(manifest_path.read_text(encoding="utf-8"))
    if not isinstance(raw, list) or not raw:
        raise ValueError(f"Expected non-empty manifest list in {manifest_path}")
    entries: list[dict[str, Any]] = []
    for item in raw:
        if "scenario_dict" in item:
            sd = item["scenario_dict"]
            canonical = json.dumps(sd, sort_keys=True, separators=(",", ":")).encode("utf-8")
            recomputed_sha = sha256(canonical).hexdigest()
            expected_sha = item.get("scenario_sha256")
            if expected_sha and recomputed_sha != expected_sha:
                raise ValueError(f"SHA mismatch for {item.get('scenario_id')}: {recomputed_sha} != {expected_sha}")
            entries.append(item)
        else:
            rebuilt = build_scenario(
                item["spatial"],
                int(item["fleet_size"]),
                item["visibility"],
                int(item["seed"]),
                item["split"],
            )
            if item.get("scenario_sha256") and rebuilt["scenario_sha256"] != item["scenario_sha256"]:
                raise ValueError(
                    f"SHA mismatch for {item.get('scenario_id')}: "
                    f"{rebuilt['scenario_sha256']} != {item['scenario_sha256']}"
                )
            entries.append(rebuilt)
    return entries


def _corridor_key(entry: dict[str, Any]) -> str:
    cor_y = entry.get("generator_params", {}).get("corridor_bounds_y")
    if cor_y == [400.0, 600.0]:
        return "orig_400_600"
    if cor_y == [360.0, 640.0]:
        return "widened_360_640"
    return f"other_{cor_y}"


# Executed inside a fresh child Python process with PYTHONPATH pinned to one tree's src/.
_CHILD_RUNNER_CODE = r"""
from collections import Counter
from itertools import combinations
import json
from math import dist
import sys
import time
import traceback

from ares_swarm.core.commands import HandoffRelayCommand, StepPhysicsCommand
from ares_swarm.safety.separation import min_continuous_separation
from ares_swarm.simulation.runner import MissionRunner

payload = json.loads(sys.stdin.read())
sd = payload["scenario_dict"]
t0 = time.perf_counter()
try:
    runner_kwargs = {}
    if payload.get("preserve_idle_bridges") is not None:
        runner_kwargs["preserve_idle_bridges"] = bool(payload["preserve_idle_bridges"])
    runner = MissionRunner(sd, **runner_kwargs)
    manager = runner.relay_manager
    previous = runner.initial_snapshot
    connected = outage = longest = empty = outage_uav_ticks = 0
    outage_intervals = []
    rs_uav_ticks = 0
    rs_active_prev = {}
    rs_episodes = []
    speed_errors = physics_errors = swaps = 0
    peak_speed = physics_peak = landing_peak = landing_snap = 0.0
    swept = air_swept = float("inf")
    attempts = set()
    saw_air = {uid: False for uid in previous.uavs}
    pad_only_landings = 0
    comm_replans_before = 0

    for _ in range(runner.scenario.max_ticks):
        step = runner.step()
        snap = step.snapshot
        net = runner.comm_analyzer.analyze(snap)
        records = runner.safety_assessor.report.uav_flight_records
        eligible = {k for k, rec in records.items() if rec.is_airborne and snap.uavs[k].active}
        missing = eligible.difference(net.connected_uav_ids)
        empty += not eligible
        connected += bool(eligible) and not missing
        outage_uav_ticks += len(missing)
        if missing:
            outage += 1
            longest = max(longest, outage)
            pt = snap.simulation_tick
            if outage_intervals and pt == outage_intervals[-1][1] + 1:
                outage_intervals[-1][1] = pt
            else:
                outage_intervals.append([pt, pt])
        else:
            outage = 0

        # Track return_support activations and durations
        cur_rs = set(getattr(manager, "return_support", {}).keys()) if manager is not None else set()
        rs_uav_ticks += len(cur_rs)
        for rid in cur_rs - set(rs_active_prev.keys()):
            rs_active_prev[rid] = step.tick
        for rid in set(rs_active_prev.keys()) - cur_rs:
            rs_episodes.append({"relay_id": rid, "start_tick": rs_active_prev.pop(rid), "duration_s": step.tick - rs_active_prev.get(rid, step.tick)})
        # Fix duration computation cleanly
        landings = {e.entity_id for e in step.events if e.event_type.name == "UAV_LANDED"}
        for uid in eligible:
            saw_air[uid] = True
        for e in step.events:
            if e.event_type.name == "UAV_RECHARGED":
                saw_air[e.entity_id] = False
            elif e.event_type.name == "UAV_LANDED" and not saw_air.get(e.entity_id, False):
                pad_only_landings += 1

        ends = {}
        for cmd in step.applied_commands:
            if isinstance(cmd, StepPhysicsCommand):
                ends[cmd.uav_id] = cmd.new_position_xy
                vel = dist((0, 0), cmd.new_velocity_xy)
                physics_peak = max(physics_peak, vel)
                physics_errors += vel > runner.scenario.speed_limit + 1e-6

        starts = {k: u.position_xy for k, u in previous.uavs.items()}
        post_xy = {k: u.position_xy for k, u in snap.uavs.items()}
        phys_xy = dict(starts)
        phys_xy.update(ends)
        delta = {k: (phys_xy[k][0] - starts[k][0], phys_xy[k][1] - starts[k][1]) for k in starts}
        flying = {k for k, rec in records.items() if rec.is_airborne}
        flying.update(landings)
        for a, b in combinations(starts, 2):
            val = min_continuous_separation(starts[a], delta[a], starts[b], delta[b], 1)
            if any(delta[a]) or any(delta[b]):
                swept = min(swept, val)
            if a in flying and b in flying:
                air_swept = min(air_swept, val)

        for uid, uav in snap.uavs.items():
            start = starts[uid]
            disp = dist(start, post_xy[uid])
            if uid in landings:
                landing_peak = max(landing_peak, disp)
                landing_snap = max(landing_snap, dist(ends.get(uid, start), post_xy[uid]))
            spd = disp / runner.scenario.dt
            speed_errors += spd > runner.scenario.speed_limit + 1e-6
            peak_speed = max(peak_speed, spd)

        swaps += sum(isinstance(cmd, HandoffRelayCommand) for cmd in step.applied_commands)
        if manager is not None:
            for chain in manager.chains.values():
                for slot, h in chain.pending_handoffs.items():
                    attempts.add((chain.chain_id, slot, h["start_tick"], h["replacement_id"]))
            for uid, h in manager._pending_single_handoffs.items():
                attempts.add((uid, h["start_time"], h["replacement_id"]))
        previous = snap

    # Close any still-open rs episodes at horizon
    for rid, st in list(rs_active_prev.items()):
        rs_episodes.append({"relay_id": rid, "start_tick": st, "duration_s": snap.simulation_tick - st})

    runtime_s = time.perf_counter() - t0
    metrics = runner.run(max_ticks=0).metrics_report
    safety = runner.safety_assessor.report
    v_counts = Counter(v.violation_type for v in safety.violations)
    disc_count = runner.discovery_manager.total_discoveries if runner.discovery_manager is not None else 0
    hidden_total = runner.discovery_manager.total_hidden_pois if runner.discovery_manager is not None else 0
    known_total = len(sd.get("tasks", []))
    tasks_completed = metrics.tasks_completed
    air_ticks = snap.simulation_tick - empty
    result = {
        "status": "ok",
        "runtime_s": round(runtime_s, 3),
        "ticks": snap.simulation_tick,
        "known_total": known_total,
        "hidden_total": hidden_total,
        "tasks_configured": known_total + hidden_total,
        "tasks_discovered": disc_count,
        "tasks_materialized": len(snap.tasks),
        "tasks_completed": tasks_completed,
        "detections": metrics.total_detections,
        "reports_delivered": metrics.reports_delivered,
        "reports_missed": metrics.reports_deadline_exceeded,
        "air_ticks": air_ticks,
        "connected_ticks": connected,
        "empty_ticks": empty,
        "disconnected_ticks": air_ticks - connected,
        "outage_uav_ticks": outage_uav_ticks,
        "longest_outage_s": longest,
        "outage_intervals": outage_intervals,
        "return_support_uav_ticks": rs_uav_ticks,
        "return_support_activations": len(rs_episodes),
        "return_support_max_s": max((ep["duration_s"] for ep in rs_episodes), default=0),
        "min_swept_all_m": None if swept == float("inf") else swept,
        "min_swept_airborne_m": None if air_swept == float("inf") else air_swept,
        "min_assessor_sep_m": None if safety.min_observed_separation_m == float("inf") else safety.min_observed_separation_m,
        "violations_by_type": dict(v_counts),
        "geofence_violations": safety.geofence_violations_count,
        "separation_violations": safety.separation_violations_count,
        "battery_exhaustions": safety.battery_exhaustions_count,
        "endurance_violations": safety.flight_duration_violations_count,
        "takeoff_violations": safety.takeoff_violations_count,
        "landing_violations": safety.landing_violations_count,
        "relaunch_violations": safety.relaunch_violations_count,
        "speed_violations": speed_errors,
        "physics_speed_violations": physics_errors,
        "peak_speed_mps": peak_speed,
        "physics_peak_mps": physics_peak,
        "landing_peak_m": landing_peak,
        "landing_snap_m": landing_snap,
        "max_sortie_s": safety.max_observed_sortie_duration_s,
        "grounded_at_base": sum(
            runner.airspace.is_in_staging_area(u.position_xy) and not safety.uav_flight_records[k].is_airborne
            for k, u in snap.uavs.items()
        ),
        "final_sortie_states": dict(Counter(u.sortie_state.name for u in snap.uavs.values())),
        "pad_only_landings": pad_only_landings,
        "recharges": metrics.recharge_count,
        "handoff_attempts": len(attempts),
        "handoff_swaps": swaps,
        "handoff_eligible_events": getattr(manager, "handoff_eligible_events", 0) if manager is not None else 0,
        "handoff_rejections": getattr(manager, "handoff_rejections", 0) if manager is not None else 0,
        "handoff_rejection_reasons": dict(getattr(manager, "handoff_rejection_reasons", {})) if manager is not None else {},
        "handoff_dispatches": getattr(manager, "handoff_dispatches", 0) if manager is not None else 0,
        "handoff_completions": getattr(manager, "handoff_completions", 0) if manager is not None else 0,
        "handoff_aborts": getattr(manager, "handoff_aborts", 0) if manager is not None else 0,
        "handoff_abort_reasons": dict(getattr(manager, "handoff_abort_reasons", {})) if manager is not None else {},
        "rejected_swaps": sum(
            isinstance(rej.command, HandoffRelayCommand)
            for step in runner.history for rej in step.rejected_commands
        ),
        "chain_failures": manager.relay_chain_failures if manager is not None else 0,
        "relay_losses": manager.relay_losses if manager is not None else 0,
        "relay_recoveries": manager.relay_recovery_successes if manager is not None else 0,
        "chain_recoveries": manager.relay_chain_recoveries if manager is not None else 0,
        "comm_replans": runner.connectivity_planner.communication_induced_replans if runner.connectivity_planner else 0,
        "bridge_recycle_deferrals": getattr(runner, "bridge_recycle_deferrals", 0),
        "infeasible_rth_events": len(getattr(safety, "infeasible_rth_events", ())),
        "infeasible_rth_by_reason": dict(Counter(e["reason"] for e in getattr(safety, "infeasible_rth_events", ()))),
    }
except Exception as exc:
    result = {
        "status": "error",
        "runtime_s": round(time.perf_counter() - t0, 3),
        "error": repr(exc),
        "traceback": traceback.format_exc(),
    }
sys.stdout.write(json.dumps(result))
"""

# Fix duration computation cleanly in _CHILD_RUNNER_CODE before running:
_CHILD_RUNNER_CODE = _CHILD_RUNNER_CODE.replace(
    'rs_episodes.append({"relay_id": rid, "start_tick": rs_active_prev.pop(rid), "duration_s": step.tick - rs_active_prev.get(rid, step.tick)})',
    'st = rs_active_prev.pop(rid); rs_episodes.append({"relay_id": rid, "start_tick": st, "duration_s": step.tick - st})',
)


def _run_one_child(args: tuple[Any, ...]) -> dict[str, Any]:
    scenario_id, label, src_dir, scenario_dict, python_exe, bridge_opt = args
    env = dict(os.environ)
    env["PYTHONPATH"] = src_dir
    child_payload: dict[str, Any] = {"scenario_dict": scenario_dict}
    if bridge_opt is not None:
        child_payload["preserve_idle_bridges"] = bridge_opt
    proc = subprocess.run(
        [python_exe, "-c", _CHILD_RUNNER_CODE],
        input=json.dumps(child_payload),
        capture_output=True,
        text=True,
        env=env,
        timeout=600,
    )
    if proc.returncode != 0:
        return {
            "scenario_id": scenario_id,
            "version": label,
            "status": "error",
            "error": f"returncode={proc.returncode}",
            "stderr": proc.stderr[-2000:],
        }
    data = json.loads(proc.stdout.strip().splitlines()[-1])
    data["scenario_id"] = scenario_id
    data["version"] = label
    return data


def _percentile(vals: list[float], q: float) -> float:
    if not vals:
        return float("nan")
    s = sorted(vals)
    pos = (len(s) - 1) * q
    lo = int(math.floor(pos))
    hi = min(len(s) - 1, lo + 1)
    frac = pos - lo
    return s[lo] * (1.0 - frac) + s[hi] * frac


def _distribution(vals: list[float]) -> dict[str, Any]:
    if not vals:
        return {"n": 0}
    return {
        "n": len(vals),
        "min": round(min(vals), 4),
        "p10": round(_percentile(vals, 0.10), 4),
        "p25": round(_percentile(vals, 0.25), 4),
        "median": round(_percentile(vals, 0.50), 4),
        "p75": round(_percentile(vals, 0.75), 4),
        "p90": round(_percentile(vals, 0.90), 4),
        "max": round(max(vals), 4),
        "mean": round(statistics.fmean(vals), 4),
        "std": round(statistics.stdev(vals), 4) if len(vals) > 1 else 0.0,
    }


def _bootstrap_ci_mean(diffs: list[float], n_boot: int = 5000, seed: int = 0) -> list[float] | None:
    if not diffs:
        return None
    if len(diffs) == 1:
        return [round(diffs[0], 4), round(diffs[0], 4)]
    rng = random.Random(seed)
    n = len(diffs)
    means = [statistics.fmean(diffs[rng.randrange(n)] for _ in range(n)) for _ in range(n_boot)]
    means.sort()
    return [round(_percentile(means, 0.025), 4), round(_percentile(means, 0.975), 4)]


def _paired_summary(
    pairs: list[tuple[dict[str, Any], dict[str, Any], dict[str, Any]]],
    label_a: str,
    label_b: str,
) -> dict[str, Any]:
    """Compute distributions and paired B-A differences with 95% bootstrap CIs."""
    valid = [(m, a, b) for m, a, b in pairs if a.get("status") == "ok" and b.get("status") == "ok"]
    out: dict[str, Any] = {
        "total_pairs": len(pairs),
        "valid_pairs": len(valid),
        "failed_pairs": len(pairs) - len(valid),
    }
    if not valid:
        return out

    def _conn_ratio(r: dict[str, Any]) -> float:
        return r["connected_ticks"] / r["air_ticks"] if r["air_ticks"] > 0 else 1.0

    def _comp_ratio(r: dict[str, Any]) -> float:
        return r["tasks_completed"] / r["tasks_configured"] if r["tasks_configured"] > 0 else 0.0

    metrics_fn = {
        "tasks_completed": lambda r: float(r["tasks_completed"]),
        "completion_ratio": _comp_ratio,
        "tasks_discovered": lambda r: float(r["tasks_discovered"]),
        "reports_delivered": lambda r: float(r["reports_delivered"]),
        "reports_missed": lambda r: float(r["reports_missed"]),
        "connected_ratio": _conn_ratio,
        "disconnected_ticks": lambda r: float(r["disconnected_ticks"]),
        "outage_uav_ticks": lambda r: float(r["outage_uav_ticks"]),
        "longest_outage_s": lambda r: float(r["longest_outage_s"]),
        "empty_ticks": lambda r: float(r["empty_ticks"]),
        "return_support_activations": lambda r: float(r["return_support_activations"]),
        "return_support_uav_ticks": lambda r: float(r["return_support_uav_ticks"]),
        "min_swept_airborne_m": lambda r: float(r["min_swept_airborne_m"]) if r["min_swept_airborne_m"] is not None else float("nan"),
        "max_sortie_s": lambda r: float(r["max_sortie_s"]),
        "pad_only_landings": lambda r: float(r["pad_only_landings"]),
        "recharges": lambda r: float(r["recharges"]),
        "chain_failures": lambda r: float(r["chain_failures"]),
        "runtime_s": lambda r: float(r["runtime_s"]),
    }

    summary_metrics: dict[str, Any] = {}
    for name, fn in metrics_fn.items():
        va = [fn(a) for _, a, _ in valid]
        vb = [fn(b) for _, _, b in valid]
        pairs_clean = [(x, y) for x, y in zip(va, vb) if not (math.isnan(x) or math.isnan(y))]
        diffs = [y - x for x, y in pairs_clean]
        summary_metrics[name] = {
            label_a: _distribution([x for x, _ in pairs_clean]),
            label_b: _distribution([y for _, y in pairs_clean]),
            "diff_b_minus_a": {
                **_distribution(diffs),
                "ci95_mean": _bootstrap_ci_mean(diffs),
                "gt_zero": sum(d > 1e-12 for d in diffs),
                "eq_zero": sum(abs(d) <= 1e-12 for d in diffs),
                "lt_zero": sum(d < -1e-12 for d in diffs),
            },
        }

    # Aggregate counts/denominators
    for lbl, idx in ((label_a, 1), (label_b, 2)):
        rs = [p[idx] for p in valid]
        out[f"totals_{lbl}"] = {
            "air_ticks": sum(r["air_ticks"] for r in rs),
            "connected_ticks": sum(r["connected_ticks"] for r in rs),
            "disconnected_ticks": sum(r["disconnected_ticks"] for r in rs),
            "outage_uav_ticks": sum(r["outage_uav_ticks"] for r in rs),
            "empty_ticks": sum(r["empty_ticks"] for r in rs),
            "scenarios_with_outage": sum(r["disconnected_ticks"] > 0 for r in rs),
            "tasks_configured": sum(r["tasks_configured"] for r in rs),
            "tasks_completed": sum(r["tasks_completed"] for r in rs),
            "tasks_discovered": sum(r["tasks_discovered"] for r in rs),
            "hidden_total": sum(r["hidden_total"] for r in rs),
            "detections": sum(r["detections"] for r in rs),
            "reports_delivered": sum(r["reports_delivered"] for r in rs),
            "reports_missed": sum(r["reports_missed"] for r in rs),
            "geofence_violations": sum(r["geofence_violations"] for r in rs),
            "separation_violations": sum(r["separation_violations"] for r in rs),
            "battery_exhaustions": sum(r["battery_exhaustions"] for r in rs),
            "endurance_violations": sum(r["endurance_violations"] for r in rs),
            "landing_violations": sum(r["landing_violations"] for r in rs),
            "speed_violations": sum(r["speed_violations"] for r in rs),
            "physics_speed_violations": sum(r["physics_speed_violations"] for r in rs),
            "scenarios_all_grounded": sum(r["grounded_at_base"] == p[0]["fleet_size"] for p, r in zip(valid, rs)),
            "scenarios_with_grounded_active": sum(r["final_sortie_states"].get("ACTIVE", 0) > 0 for r in rs),
            "grounded_active_uavs": sum(r["final_sortie_states"].get("ACTIVE", 0) for r in rs),
            "pad_only_landings": sum(r["pad_only_landings"] for r in rs),
            "recharges": sum(r["recharges"] for r in rs),
            "bridge_recycle_deferrals": sum(r.get("bridge_recycle_deferrals", 0) for r in rs),
            "return_support_activations": sum(r["return_support_activations"] for r in rs),
            "return_support_uav_ticks": sum(r["return_support_uav_ticks"] for r in rs),
            "handoff_attempts": sum(r["handoff_attempts"] for r in rs),
            "handoff_swaps": sum(r["handoff_swaps"] for r in rs),
            "handoff_eligible_events": sum(r.get("handoff_eligible_events", 0) for r in rs),
            "handoff_rejections": sum(r.get("handoff_rejections", 0) for r in rs),
            "handoff_rejection_reasons": dict(sum((Counter(r.get("handoff_rejection_reasons", {})) for r in rs), Counter())),
            "handoff_dispatches": sum(r.get("handoff_dispatches", 0) for r in rs),
            "handoff_completions": sum(r.get("handoff_completions", 0) for r in rs),
            "handoff_aborts": sum(r.get("handoff_aborts", 0) for r in rs),
            "handoff_abort_reasons": dict(sum((Counter(r.get("handoff_abort_reasons", {})) for r in rs), Counter())),
            "rejected_swaps": sum(r["rejected_swaps"] for r in rs),
            "chain_failures": sum(r["chain_failures"] for r in rs),
            "relay_losses": sum(r["relay_losses"] for r in rs),
            "relay_recoveries": sum(r["relay_recoveries"] for r in rs),
            "chain_recoveries": sum(r["chain_recoveries"] for r in rs),
            "swept_airborne_lt_20": sum(r["min_swept_airborne_m"] is not None and r["min_swept_airborne_m"] < 20.0 - 1e-9 for r in rs),
            "swept_all_lt_20": sum(r["min_swept_all_m"] is not None and r["min_swept_all_m"] < 20.0 - 1e-9 for r in rs),
            "infeasible_rth_events": sum(r.get("infeasible_rth_events", 0) for r in rs),
            "total_runtime_s": round(sum(r["runtime_s"] for r in rs), 2),
        }
    out["metrics"] = summary_metrics
    return out


def summarize(
    manifest: list[dict[str, Any]],
    results: dict[tuple[str, str], dict[str, Any]],
    label_a: str,
    label_b: str,
    sha_a: str,
    sha_b: str,
) -> dict[str, Any]:
    pairs = [
        (m, results[(m["scenario_id"], label_a)], results[(m["scenario_id"], label_b)])
        for m in manifest
    ]
    splits_present = tuple(dict.fromkeys(m["split"] for m in manifest))
    by_split = {
        sp: _paired_summary([p for p in pairs if p[0]["split"] == sp], label_a, label_b)
        for sp in splits_present
    }
    corridors_present = tuple(dict.fromkeys(_corridor_key(m) for m in manifest))
    by_corridor = {
        ck: _paired_summary([p for p in pairs if _corridor_key(p[0]) == ck], label_a, label_b)
        for ck in corridors_present
    }
    by_spatial = {
        sp: _paired_summary([p for p in pairs if p[0]["spatial"] == sp], label_a, label_b)
        for sp in SPATIAL_PROFILES
    }
    by_fleet = {
        f"N{n:02d}": _paired_summary([p for p in pairs if p[0]["fleet_size"] == n], label_a, label_b)
        for n in FLEET_SIZES
    }
    by_vis = {
        vis: _paired_summary([p for p in pairs if p[0]["visibility"] == vis], label_a, label_b)
        for vis in VISIBILITY_PROFILES
    }
    by_geom = {
        "all_pois_reachable_eff95_fov40": _paired_summary(
            [p for p in pairs if p[0]["geometry"]["all_pois_reachable_eff95_fov40"]], label_a, label_b
        ),
        "any_poi_exceeds_eff95_fov40": _paired_summary(
            [p for p in pairs if p[0]["geometry"]["any_poi_exceeds_fleet_eff95_fov40"]], label_a, label_b
        ),
        "any_poi_exceeds_hard100_fov40": _paired_summary(
            [p for p in pairs if p[0]["geometry"]["any_poi_exceeds_fleet_hard100_fov40"]], label_a, label_b
        ),
        "all_pois_exceed_hard100_fov40": _paired_summary(
            [p for p in pairs if p[0]["geometry"]["all_pois_exceed_fleet_hard100_fov40"]], label_a, label_b
        ),
    }

    # Regressions & worst cases (B worse than A)
    def _case_row(m, a, b):
        return {
            "scenario_id": m["scenario_id"],
            "split": m["split"],
            "spatial": m["spatial"],
            "fleet_size": m["fleet_size"],
            "visibility": m["visibility"],
            "seed": m["seed"],
            "d_disc_ticks": b["disconnected_ticks"] - a["disconnected_ticks"],
            "d_longest_outage": b["longest_outage_s"] - a["longest_outage_s"],
            "d_tasks": b["tasks_completed"] - a["tasks_completed"],
            "disc_a": a["disconnected_ticks"],
            "disc_b": b["disconnected_ticks"],
            "gap_a": a["longest_outage_s"],
            "gap_b": b["longest_outage_s"],
            "tasks_a": a["tasks_completed"],
            "tasks_b": b["tasks_completed"],
            "tasks_cfg": m["geometry"]["total_configured_pois"],
            "rs_a": a["return_support_uav_ticks"],
            "rs_b": b["return_support_uav_ticks"],
            "min_air_sep_b": b["min_swept_airborne_m"],
            "viols_b": b["violations_by_type"],
            "outage_intervals_b": b["outage_intervals"],
        }

    ok_pairs = [(m, a, b) for m, a, b in pairs if a.get("status") == "ok" and b.get("status") == "ok"]
    conn_regressions = sorted(
        [_case_row(m, a, b) for m, a, b in ok_pairs if b["disconnected_ticks"] > a["disconnected_ticks"]],
        key=lambda r: (-r["d_disc_ticks"], -r["d_longest_outage"], r["scenario_id"]),
    )
    task_regressions = sorted(
        [_case_row(m, a, b) for m, a, b in ok_pairs if b["tasks_completed"] < a["tasks_completed"]],
        key=lambda r: (r["d_tasks"], -r["d_disc_ticks"], r["scenario_id"]),
    )
    worst_outage_b = sorted(
        [_case_row(m, a, b) for m, a, b in ok_pairs if b["disconnected_ticks"] > 0],
        key=lambda r: (-r["disc_b"], -r["gap_b"], r["scenario_id"]),
    )
    conn_improvements = sorted(
        [_case_row(m, a, b) for m, a, b in ok_pairs if b["disconnected_ticks"] < a["disconnected_ticks"]],
        key=lambda r: (r["d_disc_ticks"], r["d_longest_outage"], r["scenario_id"]),
    )
    task_improvements = sorted(
        [_case_row(m, a, b) for m, a, b in ok_pairs if b["tasks_completed"] > a["tasks_completed"]],
        key=lambda r: (-r["d_tasks"], r["scenario_id"]),
    )
    failed_runs = [
        {"scenario_id": k[0], "version": k[1], "error": v.get("error")}
        for k, v in sorted(results.items()) if v.get("status") != "ok"
    ]
    return {
        "labels": {"a": label_a, "b": label_b},
        "commits": {label_a: sha_a, label_b: sha_b},
        "scenario_count": len(manifest),
        "failed_runs": failed_runs,
        "overall": _paired_summary(pairs, label_a, label_b),
        "by_split": by_split,
        "by_split_note": (
            "Legacy seeds 20000..20310 ('holdout' / 'inspected_holdout') have been inspected "
            "during Phase 6E/6F analysis and are no longer a blind holdout. "
            "Use seeds 30000..30310 ('final_test_reserved') only once at final evaluation."
        ),
        "by_corridor": by_corridor,
        "by_spatial": by_spatial,
        "by_fleet": by_fleet,
        "by_visibility": by_vis,
        "by_geometry": by_geom,
        "conn_regressions": conn_regressions[:20],
        "conn_regressions_count": len(conn_regressions),
        "conn_improvements": conn_improvements[:20],
        "conn_improvements_count": len(conn_improvements),
        "task_regressions": task_regressions[:20],
        "task_regressions_count": len(task_regressions),
        "task_improvements": task_improvements[:20],
        "task_improvements_count": len(task_improvements),
        "worst_outage_b": worst_outage_b[:20],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tree-a", type=Path, help="Baseline checkout root (contains src/)")
    parser.add_argument("--label-a", type=str, default="6C")
    parser.add_argument("--sha-a", type=str, help="Git SHA label for tree-a")
    parser.add_argument("--tree-b", type=Path, help="Candidate checkout root (contains src/)")
    parser.add_argument("--label-b", type=str, default="6D")
    parser.add_argument("--sha-b", type=str, help="Git SHA label for tree-b")
    parser.add_argument("--output-dir", type=Path, help="Directory outside the repo for artifacts")
    parser.add_argument("--manifest", type=Path, default=None, help="Frozen manifest JSON to replay (SHA-256 verified)")
    parser.add_argument("--reserve-final-test", type=Path, default=None, help="Write untouched final_test_reserved seed manifest (30000..30310) without executing scenarios")
    parser.add_argument("--eval-reps", type=int, default=3)
    parser.add_argument("--holdout-reps", type=int, default=1)
    parser.add_argument("--workers", type=int, default=min(os.cpu_count() or 4, 10))
    parser.add_argument("--python", type=str, default=sys.executable)
    parser.add_argument("--bridge-a", choices=("default", "on", "off"), default="default", help="Override preserve_idle_bridges for tree-a")
    parser.add_argument("--bridge-b", choices=("default", "on", "off"), default="default", help="Override preserve_idle_bridges for tree-b")
    args = parser.parse_args()

    if args.reserve_final_test is not None:
        reserve_path = args.reserve_final_test.resolve()
        reserved_entries = build_reserved_final_test_manifest(reps=1)
        reserved_meta = [{k: v for k, v in m.items() if k != "scenario_dict"} for m in reserved_entries]
        reserve_path.parent.mkdir(parents=True, exist_ok=True)
        reserve_path.write_text(json.dumps(reserved_meta, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {len(reserved_meta)} reserved final_test metadata entries (not executed) to {reserve_path}")
        return 0

    for req_name in ("tree_a", "sha_a", "tree_b", "sha_b", "output_dir"):
        if getattr(args, req_name) is None:
            parser.error(f"--{req_name.replace('_', '-')} is required unless --reserve-final-test is set")

    out_dir = args.output_dir.resolve()
    if out_dir.is_relative_to(REPO_ROOT):
        parser.error("Choose an output directory outside the repository")
    out_dir.mkdir(parents=True, exist_ok=True)

    src_a = str((args.tree_a.resolve() / "src"))
    src_b = str((args.tree_b.resolve() / "src"))
    if args.manifest is not None:
        manifest = load_frozen_manifest(args.manifest.resolve())
        manifest_source = str(args.manifest.resolve())
    else:
        manifest = build_manifest(eval_reps=args.eval_reps, holdout_reps=args.holdout_reps)
        manifest_source = "generated"

    manifest_meta = [
        {k: v for k, v in m.items() if k != "scenario_dict"}
        for m in manifest
    ]
    (out_dir / "manifest.json").write_text(json.dumps(manifest_meta, indent=2) + "\n", encoding="utf-8")

    bridge_map = {"default": None, "on": True, "off": False}
    jobs = []
    for m in manifest:
        jobs.append((m["scenario_id"], args.label_a, src_a, m["scenario_dict"], args.python, bridge_map[args.bridge_a]))
        jobs.append((m["scenario_id"], args.label_b, src_b, m["scenario_dict"], args.python, bridge_map[args.bridge_b]))

    print(f"Running {len(manifest)} paired scenarios ({len(jobs)} total runs) across {args.workers} workers...", flush=True)
    t_start = time.perf_counter()
    results: dict[tuple[str, str], dict[str, Any]] = {}
    results_path = out_dir / "results.jsonl"
    done = 0
    with results_path.open("w", encoding="utf-8") as fout, ProcessPoolExecutor(max_workers=args.workers) as pool:
        futs = [pool.submit(_run_one_child, job) for job in jobs]
        for fut in as_completed(futs):
            res = fut.result()
            results[(res["scenario_id"], res["version"])] = res
            fout.write(json.dumps(res) + "\n")
            fout.flush()
            done += 1
            if done % 32 == 0 or done == len(jobs):
                elapsed = time.perf_counter() - t_start
                print(f"  Completed {done}/{len(jobs)} ({elapsed:.1f}s)", flush=True)

    wall_s = round(time.perf_counter() - t_start, 2)
    summary = summarize(manifest_meta, results, args.label_a, args.label_b, args.sha_a, args.sha_b)
    summary["manifest_source"] = manifest_source
    summary["wall_clock_s"] = wall_s
    summary["workers"] = args.workers
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"Done in {wall_s}s. Summary written to {out_dir / 'summary.json'}", flush=True)
    print(json.dumps({
        "failed_runs": len(summary["failed_runs"]),
        f"totals_{args.label_a}": summary["overall"].get(f"totals_{args.label_a}"),
        f"totals_{args.label_b}": summary["overall"].get(f"totals_{args.label_b}"),
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Phase 6K paired DEVELOPMENT pilot: predictive ON vs reactive handoff on frozen 6J core.

Uses disjoint development seeds 41001..41020 (never 10000..20310 and never reserved
final_test_reserved seeds 30000..30310). Runs identical configs, bridge setting
(preserve_idle_bridges=True), and frozen 6J safety core for both policies.

Distinguishes actual active-surveyor/chain connectivity from standby/idle UAV
connectivity, and writes raw JSONL + summary JSON to an external output directory.
"""
from __future__ import annotations

import argparse
from collections import Counter
from itertools import combinations
import json
import math
from pathlib import Path
import random
import statistics
import sys
from typing import Any

from ares_swarm.core.commands import (
    AssignRelayRoleCommand,
    AssignTaskCommand,
    FailUAVCommand,
    ReleaseRelayRoleCommand,
    SetTargetPositionCommand,
    StepPhysicsCommand,
)
from ares_swarm.core.enums import Role, TaskStatus
from ares_swarm.safety.separation import min_continuous_separation
from ares_swarm.simulation.runner import MissionRunner

REPO_ROOT = Path(__file__).resolve().parents[1]
UPSTREAM, STATION, SURVEY, STANDBY = (15.0, 500.0), (105.0, 500.0), (195.0, 500.0), (105.0, 540.0)


def _swept_step_min(runner: MissionRunner, previous, step) -> tuple[float | None, float | None]:
    starts = {k: u.position_xy for k, u in previous.uavs.items()}
    ends = dict(starts)
    for cmd in step.applied_commands:
        if isinstance(cmd, StepPhysicsCommand):
            ends[cmd.uav_id] = cmd.new_position_xy
    delta = {k: (ends[k][0] - starts[k][0], ends[k][1] - starts[k][1]) for k in starts}
    flying = {k for k, rec in runner.safety_assessor.report.uav_flight_records.items() if rec.is_airborne}
    flying.update(e.entity_id for e in step.events if e.event_type.name == "UAV_LANDED")
    moving, airborne = [], []
    for a, b in combinations(starts, 2):
        val = min_continuous_separation(starts[a], delta[a], starts[b], delta[b], 1.0)
        if any(delta[a]) or any(delta[b]):
            moving.append(val)
        if a in flying and b in flying:
            airborne.append(val)
    return min(moving, default=None), min(airborne, default=None)


def _std_uavs(ids_y: tuple[tuple[str, float], ...], bat_override: dict[str, float] | None = None) -> list[dict[str, Any]]:
    bat_override = bat_override or {}
    return [
        {"id": uid, "position": [-75.0, y], "battery_capacity": bat_override.get(uid, 7560.0)}
        for uid, y in ids_y
    ]


def _make_cfg(
    name: str,
    seed: int,
    duration: int,
    uavs: list[dict[str, Any]],
    tasks: list[dict[str, Any]],
    *,
    corridor_y: tuple[float, float] = (400.0, 600.0),
) -> dict[str, Any]:
    return {
        "name": name,
        "seed": seed,
        "duration": duration,
        "dt": 1,
        "speed_limit": 5,
        "min_separation_m": 20,
        "communication": {"max_range": 100},
        "enable_auto_rth": True,
        "return_by_mission_end": True,
        "preserve_idle_bridges": True,
        "arena": {"bounds_x": [0, 1000], "bounds_y": [0, 1000]},
        "challenge_profile": {
            "enabled": True,
            "enforce_sortie_limit": True,
            "max_sortie_duration_s": 1200,
            "enforce_separation": True,
            "enforce_geofence": True,
            "enable_relay_manager": True,
            "enable_connectivity_aware_planning": True,
            "detection_pipeline": {
                "enabled": True,
                "sensor_fov_radius_m": 40.0,
                "reporting_deadline_s": 10.0,
            },
            "airspace": {
                "enabled": True,
                "staging_pad_radius_m": 75.0,
                "corridor_bounds_y": list(corridor_y),
            },
        },
        "uavs": uavs,
        "tasks": tasks,
    }


def _bootstrap_ci_mean(diffs: list[float], n_boot: int = 5000, seed: int = 0) -> list[float] | None:
    if len(diffs) < 2:
        return None
    rng = random.Random(seed)
    n = len(diffs)
    means = sorted(statistics.fmean(diffs[rng.randrange(n)] for _ in range(n)) for _ in range(n_boot))
    lo = means[int(0.025 * (n_boot - 1))]
    hi = means[int(0.975 * (n_boot - 1))]
    return [round(lo, 4), round(hi, 4)]


def build_pilot_specs() -> list[dict[str, Any]]:
    """Predefined 20-scenario development pilot (seeds 41001..41020)."""
    specs: list[dict[str, Any]] = [
        # --- Group A: Planner-driven un-aged missions (negative controls + multi-wave/varied/congestion) ---
        {
            "id": "neg_ctrl_short_s41001",
            "group": "PLANNER_NEG_CONTROL",
            "cfg": _make_cfg(
                "neg_ctrl_short_s41001", 41001, 1500,
                _std_uavs((("uav_1", 460), ("uav_2", 480), ("uav_3", 500), ("uav_4", 520), ("uav_5", 540), ("uav_6", 560))),
                [{"id": "t1", "position": [220.0, 500.0], "spawn_time": 0.0, "service_duration": 600.0}],
            ),
            "monitor_from": 0,
        },
        {
            "id": "neg_ctrl_1050_s41002",
            "group": "PLANNER_NEG_CONTROL",
            "cfg": _make_cfg(
                "neg_ctrl_1050_s41002", 41002, 2000,
                _std_uavs((("uav_1", 460), ("uav_2", 480), ("uav_3", 500), ("uav_4", 520), ("uav_5", 540), ("uav_6", 560))),
                [{"id": "t1", "position": [220.0, 500.0], "spawn_time": 0.0, "service_duration": 1050.0}],
            ),
            "monitor_from": 0,
        },
        {
            "id": "planner_d220_y520_s41003",
            "group": "PLANNER_UNAGED_PERSISTENT",
            "cfg": _make_cfg(
                "planner_d220_y520_s41003", 41003, 2200,
                _std_uavs((("uav_1", 440), ("uav_2", 460), ("uav_3", 480), ("uav_4", 500), ("uav_5", 520), ("uav_6", 540), ("uav_7", 560))),
                [{"id": "t1", "position": [220.0, 520.0], "spawn_time": 0.0, "service_duration": 1050.0}],
            ),
            "monitor_from": 0,
        },
        {
            "id": "planner_d260_s41004",
            "group": "PLANNER_UNAGED_PERSISTENT",
            "cfg": _make_cfg(
                "planner_d260_s41004", 41004, 2200,
                _std_uavs((("uav_1", 440), ("uav_2", 460), ("uav_3", 480), ("uav_4", 500), ("uav_5", 520), ("uav_6", 540), ("uav_7", 560))),
                [{"id": "t1", "position": [260.0, 500.0], "spawn_time": 0.0, "service_duration": 1020.0}],
            ),
            "monitor_from": 0,
        },
        {
            "id": "planner_diag_y580_s41005",
            "group": "PLANNER_UNAGED_PERSISTENT",
            "cfg": _make_cfg(
                "planner_diag_y580_s41005", 41005, 2200,
                _std_uavs((("uav_1", 440), ("uav_2", 460), ("uav_3", 480), ("uav_4", 500), ("uav_5", 520), ("uav_6", 540), ("uav_7", 560))),
                [{"id": "t1", "position": [210.0, 580.0], "spawn_time": 0.0, "service_duration": 1040.0}],
            ),
            "monitor_from": 0,
        },
        {
            "id": "planner_seq_2wave_s41006",
            "group": "PLANNER_UNAGED_PERSISTENT",
            "cfg": _make_cfg(
                "planner_seq_2wave_s41006", 41006, 2600,
                _std_uavs((("uav_1", 440), ("uav_2", 460), ("uav_3", 480), ("uav_4", 500), ("uav_5", 520), ("uav_6", 540), ("uav_7", 560), ("uav_8", 580))),
                [
                    {"id": "t1", "position": [220.0, 500.0], "spawn_time": 0.0, "service_duration": 650.0},
                    {"id": "t2", "position": [220.0, 500.0], "spawn_time": 680.0, "service_duration": 600.0},
                ],
            ),
            "monitor_from": 0,
        },
        {
            "id": "planner_congestion_dual_s41007",
            "group": "PLANNER_UNAGED_PERSISTENT",
            "cfg": _make_cfg(
                "planner_congestion_dual_s41007", 41007, 2500,
                _std_uavs((("uav_1", 420), ("uav_2", 440), ("uav_3", 460), ("uav_4", 480), ("uav_5", 500), ("uav_6", 520), ("uav_7", 540), ("uav_8", 560), ("uav_9", 580))),
                [
                    {"id": "t1", "position": [220.0, 470.0], "spawn_time": 0.0, "service_duration": 1020.0},
                    {"id": "t2", "position": [180.0, 560.0], "spawn_time": 0.0, "service_duration": 950.0},
                ],
            ),
            "monitor_from": 0,
        },
        {
            "id": "planner_n5_nospare_s41008",
            "group": "PLANNER_UNAGED_PERSISTENT",
            "cfg": _make_cfg(
                "planner_n5_nospare_s41008", 41008, 2200,
                _std_uavs((("uav_1", 460), ("uav_2", 480), ("uav_3", 500), ("uav_4", 520), ("uav_5", 540))),
                [{"id": "t1", "position": [220.0, 500.0], "spawn_time": 0.0, "service_duration": 1050.0}],
            ),
            "monitor_from": 0,
        },
    ]

    # --- Group B: Controlled un-aged persistent mechanics ---
    std4 = _std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540)))
    std3 = _std_uavs((("I", 500), ("U", 520), ("D", 460)))
    std5_3hop = _std_uavs((("M", 480), ("I", 500), ("U", 520), ("D", 460), ("P", 540)))
    std6_cong = _std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540), ("C1", 420), ("C2", 580)))
    std4_ins = _std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540)), bat_override={"P": 120.0})
    std6_blk = _std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540))) + [
        {"id": "B_N", "position": [-20.0, 521.0], "battery_capacity": 7560.0},
        {"id": "B_S", "position": [-20.0, 479.0], "battery_capacity": 7560.0},
    ]

    def _reg2(t: int, tid: str = "survey_persist") -> tuple[int, dict[str, Any]]:
        return (t, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id=tid, created_tick=t, created_time=float(t)))

    specs.extend([
        {
            "id": "ctrl_cold_pad_settled_s41009",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_cold_pad_settled_s41009", 41009, 1800, std4, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1000.0, "service_duration": 1300.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 1000: [AssignTaskCommand(1000, "D", "survey_persist")]},
            "register_at": _reg2(1000),
            "monitor_from": 1000,
        },
        {
            "id": "ctrl_cold_pad_moving_s41010",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_cold_pad_moving_s41010", 41010, 1800, std4, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1050.0, "service_duration": 1300.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 1050: [AssignTaskCommand(1050, "D", "survey_persist")]},
            "register_at": _reg2(1050),
            "monitor_from": 1050,
        },
        {
            "id": "ctrl_cold_pad_3hop_s41011",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_cold_pad_3hop_s41011", 41011, 1800, std5_3hop, [{"id": "survey_persist", "position": [285.0, 500.0], "spawn_time": 980.0, "service_duration": 1300.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", (195.0, 500.0), "D")], 8: [AssignRelayRoleCommand(8, "M", (105.0, 500.0), "D")], 16: [AssignRelayRoleCommand(16, "U", (15.0, 500.0), "D")], 980: [AssignTaskCommand(980, "D", "survey_persist")]},
            "register_at": (980, dict(chain_id="persist_chain", relay_ids=["U", "M", "I"], station_positions=[(15.0, 500.0), (105.0, 500.0), (195.0, 500.0)], surveyor_id="D", task_id="survey_persist", created_tick=980, created_time=980.0)),
            "monitor_from": 980,
        },
        {
            "id": "ctrl_warm_spare_s41012",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_warm_spare_s41012", 41012, 1800, std4, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1050.0, "service_duration": 1300.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 950: [AssignRelayRoleCommand(950, "P", STANDBY)], 1000: [ReleaseRelayRoleCommand(1000, "P", Role.IDLE)], 1050: [AssignTaskCommand(1050, "D", "survey_persist")]},
            "register_at": _reg2(1050),
            "monitor_from": 1050,
        },
        {
            "id": "ctrl_congestion_returners_s41013",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_congestion_returners_s41013", 41013, 1800, std6_cong, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1000.0, "service_duration": 1300.0}]),
            "cmds": {
                0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
                8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
                1000: [AssignTaskCommand(1000, "D", "survey_persist"), SetTargetPositionCommand(1000, "C1", (60.0, 440.0)), SetTargetPositionCommand(1000, "C2", (60.0, 560.0))],
                1075: [SetTargetPositionCommand(1075, "C1", (-75.0, 420.0)), SetTargetPositionCommand(1075, "C2", (-75.0, 580.0))],
            },
            "register_at": _reg2(1000),
            "monitor_from": 1000,
        },
        {
            "id": "ctrl_no_spare_s41014",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_no_spare_s41014", 41014, 1800, std3, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1050.0, "service_duration": 1300.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 1050: [AssignTaskCommand(1050, "D", "survey_persist")]},
            "register_at": _reg2(1050),
            "monitor_from": 1050,
        },
        {
            "id": "ctrl_insufficient_reserve_s41015",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_insufficient_reserve_s41015", 41015, 1800, std4_ins, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1000.0, "service_duration": 1300.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 1000: [AssignTaskCommand(1000, "D", "survey_persist")]},
            "register_at": _reg2(1000),
            "monitor_from": 1000,
        },
        {
            "id": "ctrl_blocked_route_s41016",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_blocked_route_s41016", 41016, 1800, std6_blk, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1000.0, "service_duration": 1300.0}]),
            "cmds": {0: [FailUAVCommand(0, "B_N"), FailUAVCommand(0, "B_S"), AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 1000: [AssignTaskCommand(1000, "D", "survey_persist")]},
            "register_at": _reg2(1000),
            "monitor_from": 1000,
        },
        {
            "id": "ctrl_relay_failure_s41017",
            "group": "SYNTHETIC_PERSISTENT_TASK",
            "cfg": _make_cfg("ctrl_relay_failure_s41017", 41017, 1800, std4, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 1050.0, "service_duration": 1300.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 1050: [AssignTaskCommand(1050, "D", "survey_persist")], 1110: [FailUAVCommand(1110, "I")]},
            "register_at": _reg2(1050),
            "monitor_from": 1050,
        },
    ])

    # --- Group C: Explicitly labeled SYNTHETIC_PRE_AGED ---
    for sid, seed, mode in (
        ("pre_aged_complete_s41018", 41018, "complete"),
        ("pre_aged_abort_s41019", 41019, "abort"),
        ("pre_aged_shared_station_s41020", 41020, "shared_station_reject"),
    ):
        specs.append({
            "id": sid,
            "group": "SYNTHETIC_PRE_AGED",
            "cfg": _make_cfg(sid, seed, 500, std4, [{"id": "survey_persist", "position": list(SURVEY), "spawn_time": 100.0, "service_duration": 400.0}]),
            "cmds": {0: [AssignRelayRoleCommand(0, "I", STATION, "D")], 8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")], 20: [AssignRelayRoleCommand(20, "P", STANDBY)], 80: [ReleaseRelayRoleCommand(80, "P", Role.IDLE)], 100: [AssignTaskCommand(100, "D", "survey_persist")]},
            "register_at": (100, dict(chain_id="aged_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=100, created_time=100.0)),
            "monitor_from": 100,
            "pre_age": mode,
            "abort_after_dispatch": "P" if mode == "abort" else None,
        })
    return specs


def run_one(spec: dict[str, Any], predictive: bool) -> dict[str, Any]:
    runner = MissionRunner(spec["cfg"], enable_predictive_handoff=predictive)
    mgr = runner.relay_manager
    cmds = spec.get("cmds", {})
    reg = spec.get("register_at")
    monitor_from = spec.get("monitor_from", 0)
    pre_age = spec.get("pre_age")
    abort_target = spec.get("abort_after_dispatch")
    task_ids = [t["id"] for t in spec["cfg"]["tasks"]]

    swept_all = swept_air = float("inf")
    all_elig = all_conn = all_run = all_longest = 0
    surv_elig = surv_conn = surv_run = surv_longest = 0
    standby_only_ticks = 0
    swap_ticks: list[int] = []
    inc_landings: list[tuple[str, int]] = []
    swapped_inc: set[str] = set()
    pre_swap_prog: float | None = None
    aged = False
    fail_tick: int | None = None
    completion_ticks: dict[str, int] = {}

    for t in range(runner.scenario.max_ticks):
        if t in cmds:
            res = runner.state_store.apply(cmds[t])
            if res.rejected_commands:
                raise RuntimeError(res.rejected_commands)
        if reg is not None and t == reg[0]:
            mgr.register_chain(**reg[1])
            if pre_age == "shared_station_reject":
                mgr.relay_dependent_surveyors["I"].add("D_PEER")
        if pre_age is not None and not aged and t >= monitor_from:
            sn = runner.state_store.snapshot()
            if (
                sn.tasks[task_ids[0]].service_progress >= 2.0
                and math.dist(sn.uavs["I"].position_xy, STATION) <= 1.0
                and math.dist(sn.uavs["U"].position_xy, UPSTREAM) <= 1.0
                and math.dist(sn.uavs["P"].position_xy, STANDBY) <= 1.0
            ):
                rec = runner.safety_assessor.report.uav_flight_records["I"]
                rec.current_sortie_duration_s = 1124.0
                rec.takeoff_time = float(t) - 1124.0
                aged = True
        if abort_target and fail_tick is not None and t == fail_tick:
            res = runner.state_store.apply([FailUAVCommand(t, abort_target)])
            if res.rejected_commands:
                raise RuntimeError(res.rejected_commands)

        prev = runner.state_store.snapshot()
        step = runner.step()
        snap = step.snapshot
        if t >= monitor_from:
            recs = runner.safety_assessor.report.uav_flight_records
            net = runner.comm_analyzer.analyze(snap)
            airborne_uavs = {k for k, rc in recs.items() if rc.is_airborne and snap.uavs[k].active}
            active_surveyors = {
                k for k in airborne_uavs
                if snap.uavs[k].assigned_task_id is not None or k in mgr.surveyor_to_chain
            }
            if airborne_uavs:
                all_elig += 1
                missing_all = airborne_uavs.difference(net.connected_uav_ids)
                if not missing_all:
                    all_conn += 1
                    all_run = 0
                else:
                    all_run += 1
                    all_longest = max(all_longest, all_run)
            if active_surveyors:
                surv_elig += 1
                missing_surv = active_surveyors.difference(net.connected_uav_ids)
                if not missing_surv:
                    surv_conn += 1
                    surv_run = 0
                else:
                    surv_run += 1
                    surv_longest = max(surv_longest, surv_run)
            if airborne_uavs and airborne_uavs.difference(net.connected_uav_ids):
                miss_set = airborne_uavs.difference(net.connected_uav_ids)
                if all(k not in active_surveyors and snap.uavs[k].role != Role.RELAY for k in miss_set):
                    standby_only_ticks += 1

        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            swept_all = min(swept_all, m_all)
        if m_air is not None:
            swept_air = min(swept_air, m_air)
        for cmd in step.applied_commands:
            if cmd.__class__.__name__ == "HandoffRelayCommand":
                if pre_swap_prog is None:
                    pre_swap_prog = sum(snap.tasks[tid].service_progress for tid in task_ids if tid in snap.tasks)
                swap_ticks.append(step.tick)
                swapped_inc.add(cmd.uav_id)
        for ev in step.events:
            if ev.event_type.name == "UAV_LANDED" and ev.entity_id in swapped_inc:
                inc_landings.append((ev.entity_id, step.tick))
            elif ev.event_type.name == "TASK_COMPLETED" and ev.entity_id not in completion_ticks:
                completion_ticks[ev.entity_id] = step.tick
        if abort_target and fail_tick is None and mgr.handoff_dispatches >= 1:
            fail_tick = t + 2

    if pre_age is not None and not aged:
        raise RuntimeError(f"Pre-aging condition never reached in {spec['id']}")

    res_obj = runner.run(max_ticks=0)
    metrics = res_obj.metrics_report
    rep = runner.safety_assessor.report
    snap = runner.state_store.snapshot()
    total_prog = round(sum(snap.tasks[tid].service_progress for tid in task_ids if tid in snap.tasks), 2)
    pre_prog = round(pre_swap_prog, 2) if pre_swap_prog is not None else total_prog
    post_prog = round(max(0.0, total_prog - pre_prog), 2) if pre_swap_prog is not None else 0.0
    tasks_done = sum(1 for tid in task_ids if tid in snap.tasks and snap.tasks[tid].status == TaskStatus.COMPLETE)
    grounded = sum(
        runner.airspace.is_in_staging_area(u.position_xy) and not rep.uav_flight_records[k].is_airborne
        for k, u in snap.uavs.items()
    )
    v_counts = Counter(v.violation_type for v in rep.violations)
    return {
        "scenario_id": spec["id"],
        "group": spec["group"],
        "seed": spec["cfg"]["seed"],
        "policy": "predictive" if predictive else "reactive",
        "tasks_completed": tasks_done,
        "tasks_total": len(task_ids),
        "completion_ticks": completion_ticks,
        "total_progress_s": total_prog,
        "pre_handoff_progress_s": pre_prog,
        "post_handoff_progress_s": post_prog,
        "detections": metrics.total_detections,
        "reports_delivered": metrics.reports_delivered,
        "reports_missed": metrics.reports_deadline_exceeded,
        "energy_consumed": round(metrics.total_energy_consumed_wh, 2),
        "max_sortie_s": round(rep.max_observed_sortie_duration_s, 2),
        "surveyor_eligible_ticks": surv_elig,
        "surveyor_connected_ticks": surv_conn,
        "surveyor_outage_ticks": surv_elig - surv_conn,
        "surveyor_longest_outage_s": surv_longest,
        "all_airborne_eligible_ticks": all_elig,
        "all_airborne_connected_ticks": all_conn,
        "all_airborne_outage_ticks": all_elig - all_conn,
        "all_airborne_longest_outage_s": all_longest,
        "standby_only_outage_ticks": standby_only_ticks,
        "handoff_eligible_events": mgr.handoff_eligible_events,
        "handoff_rejections": mgr.handoff_rejections,
        "handoff_rejection_reasons": dict(sorted(mgr.handoff_rejection_reasons.items())),
        "handoff_dispatches": mgr.handoff_dispatches,
        "handoff_completions": mgr.handoff_completions,
        "handoff_aborts": mgr.handoff_aborts,
        "handoff_abort_reasons": dict(sorted(mgr.handoff_abort_reasons.items())),
        "swap_ticks": swap_ticks,
        "incumbent_landings": inc_landings,
        "handoff_trace": list(mgr.handoff_trace),
        "min_swept_all_m": None if swept_all == float("inf") else round(swept_all, 6),
        "min_swept_airborne_m": None if swept_air == float("inf") else round(swept_air, 6),
        "geofence_violations": rep.geofence_violations_count,
        "separation_violations": rep.separation_violations_count,
        "landing_violations": rep.landing_violations_count,
        "endurance_violations": rep.flight_duration_violations_count,
        "infeasible_rth_events": len(getattr(rep, "infeasible_rth_events", ())),
        "grounded_at_base": f"{grounded}/{len(snap.uavs)}",
        "all_grounded": grounded == len(snap.uavs),
        "violations_by_type": dict(sorted(v_counts.items())),
    }


def _classify_pair(rx: dict[str, Any], pr: dict[str, Any]) -> str:
    if (pr["tasks_completed"], pr["total_progress_s"]) > (rx["tasks_completed"], rx["total_progress_s"]):
        return "MISSION_BETTER"
    if (pr["tasks_completed"], pr["total_progress_s"]) < (rx["tasks_completed"], rx["total_progress_s"]):
        return "MISSION_WORSE"
    if pr["surveyor_outage_ticks"] < rx["surveyor_outage_ticks"]:
        return "CONN_BETTER"
    if pr["surveyor_outage_ticks"] > rx["surveyor_outage_ticks"]:
        return "CONN_WORSE"
    if pr["handoff_completions"] > rx["handoff_completions"]:
        return "SWAP_ONLY_EQUAL_MISSION"
    if pr["handoff_aborts"] > rx["handoff_aborts"]:
        return "ABORT_OVERHEAD_EQUAL_MISSION"
    return "EQUAL"


def summarize(rows: list[dict[str, Any]]) -> dict[str, Any]:
    by_id: dict[str, dict[str, dict[str, Any]]] = {}
    for r in rows:
        by_id.setdefault(r["scenario_id"], {})[r["policy"]] = r
    pairs = []
    for sid, d in sorted(by_id.items()):
        rx, pr = d["reactive"], d["predictive"]
        pairs.append((sid, rx["group"], rx, pr, _classify_pair(rx, pr)))

    def _stats(subset):
        d_prog = [pr["total_progress_s"] - rx["total_progress_s"] for _, _, rx, pr, _ in subset]
        d_tasks = [float(pr["tasks_completed"] - rx["tasks_completed"]) for _, _, rx, pr, _ in subset]
        d_sout = [float(pr["surveyor_outage_ticks"] - rx["surveyor_outage_ticks"]) for _, _, rx, pr, _ in subset]
        d_aout = [float(pr["all_airborne_outage_ticks"] - rx["all_airborne_outage_ticks"]) for _, _, rx, pr, _ in subset]
        d_energy = [pr["energy_consumed"] - rx["energy_consumed"] for _, _, rx, pr, _ in subset]
        d_swaps = [float(pr["handoff_completions"] - rx["handoff_completions"]) for _, _, rx, pr, _ in subset]
        d_aborts = [float(pr["handoff_aborts"] - rx["handoff_aborts"]) for _, _, rx, pr, _ in subset]
        return {
            "n": len(subset),
            "outcomes": dict(Counter(c for *_, c in subset)),
            "delta_tasks": {"mean": round(statistics.fmean(d_tasks), 4), "ci95": _bootstrap_ci_mean(d_tasks)},
            "delta_progress_s": {"mean": round(statistics.fmean(d_prog), 4), "ci95": _bootstrap_ci_mean(d_prog)},
            "delta_surveyor_outage_ticks": {"mean": round(statistics.fmean(d_sout), 4), "ci95": _bootstrap_ci_mean(d_sout)},
            "delta_all_outage_ticks": {"mean": round(statistics.fmean(d_aout), 4), "ci95": _bootstrap_ci_mean(d_aout)},
            "delta_energy": {"mean": round(statistics.fmean(d_energy), 4), "ci95": _bootstrap_ci_mean(d_energy)},
            "delta_swaps": {"sum": int(sum(d_swaps)), "mean": round(statistics.fmean(d_swaps), 4), "ci95": _bootstrap_ci_mean(d_swaps)},
            "delta_aborts": {"sum": int(sum(d_aborts)), "mean": round(statistics.fmean(d_aborts), 4), "ci95": _bootstrap_ci_mean(d_aborts)},
            "total_violations_rx": sum(sum(rx["violations_by_type"].values()) for _, _, rx, _, _ in subset),
            "total_violations_pr": sum(sum(pr["violations_by_type"].values()) for _, _, _, pr, _ in subset),
            "total_reports_rx": sum(rx["reports_delivered"] for _, _, rx, _, _ in subset),
            "total_reports_pr": sum(pr["reports_delivered"] for _, _, _, pr, _ in subset),
            "total_missed_rx": sum(rx["reports_missed"] for _, _, rx, _, _ in subset),
            "total_missed_pr": sum(pr["reports_missed"] for _, _, _, pr, _ in subset),
        }

    groups = sorted({g for _, g, *_ in pairs})
    return {
        "overall": _stats(pairs),
        "by_group": {g: _stats([p for p in pairs if p[1] == g]) for g in groups},
        "classifications": {sid: cls for sid, _, _, _, cls in pairs},
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=None, help="Optional directory outside repo for raw JSONL + summary")
    args = parser.parse_args()

    specs = build_pilot_specs()
    rows: list[dict[str, Any]] = []
    for spec in specs:
        for predictive in (False, True):
            rows.append(run_one(spec, predictive))
    summary = summarize(rows)
    if args.output_dir is not None:
        out_dir = args.output_dir.resolve()
        if out_dir.is_relative_to(REPO_ROOT):
            parser.error("Output directory must be outside repository")
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "results.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

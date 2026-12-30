#!/usr/bin/env python3
"""Paired reactive vs predictive relay-replacement evaluation harness (Phase 6J).

Runs identical scenarios, seeds, bridge-rule configuration (preserve_idle_bridges=True),
and Phase 6I safety core under enable_predictive_handoff=False (reactive) and True
(predictive ground-to-chain replacement).

Synthetic/pre-aged scenarios are explicitly labeled SYNTHETIC_PERSISTENT_TASK or
SYNTHETIC_PRE_AGED so they are never conflated with unmodified random-seed benchmarks.
"""
from __future__ import annotations

from collections import Counter
from itertools import combinations
import json
from math import dist
from typing import Any

from ares_swarm.core.commands import (
    AssignRelayRoleCommand,
    AssignTaskCommand,
    FailUAVCommand,
    ReleaseRelayRoleCommand,
    StepPhysicsCommand,
)
from ares_swarm.core.enums import Role
from ares_swarm.safety.separation import min_continuous_separation
from ares_swarm.simulation.runner import MissionRunner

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


def _base_config(
    duration: int,
    spawn_time: int,
    service_duration: float,
    *,
    uavs: list[dict[str, Any]],
    task_id: str = "survey_persist",
    task_xy: tuple[float, float] = SURVEY,
) -> dict[str, Any]:
    return {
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
            "airspace": {
                "enabled": True,
                "staging_pad_radius_m": 75,
                "corridor_bounds_y": [400, 600],
            },
        },
        "uavs": uavs,
        "tasks": [
            {
                "id": task_id,
                "position": list(task_xy),
                "spawn_time": spawn_time,
                "service_duration": service_duration,
            }
        ],
    }


def _execute(
    name: str,
    kind: str,
    predictive: bool,
    cfg: dict[str, Any],
    task_id: str,
    *,
    cmds: dict[int, list[Any]] | None = None,
    register_at: tuple[int, dict[str, Any]] | None = None,
    monitor_from: int = 0,
    pre_age: str | None = None,
    abort_after_dispatch: str | None = None,
) -> dict[str, Any]:
    runner = MissionRunner(cfg, enable_predictive_handoff=predictive)
    mgr = runner.relay_manager
    cmds = cmds or {}
    swept_all = swept_air = float("inf")
    e2e_elig = e2e_conn = 0
    swap_ticks: list[int] = []
    inc_landing_ticks: list[tuple[str, int]] = []
    swapped_incumbents: set[str] = set()
    progress_at_swap: float | None = None
    aged = False
    fail_tick: int | None = None

    for t in range(runner.scenario.max_ticks):
        if t in cmds:
            res = runner.state_store.apply(cmds[t])
            if res.rejected_commands:
                raise RuntimeError(res.rejected_commands)
        if register_at is not None and t == register_at[0]:
            mgr.register_chain(**register_at[1])
            if pre_age == "shared_station_reject":
                mgr.relay_dependent_surveyors["I"].add("D_PEER")
        if pre_age is not None and not aged and t >= monitor_from:
            snap_now = runner.state_store.snapshot()
            if (
                snap_now.tasks[task_id].service_progress >= 2.0
                and dist(snap_now.uavs["I"].position_xy, STATION) <= 1.0
                and dist(snap_now.uavs["U"].position_xy, UPSTREAM) <= 1.0
                and dist(snap_now.uavs["P"].position_xy, STANDBY) <= 1.0
            ):
                rec = runner.safety_assessor.report.uav_flight_records["I"]
                rec.current_sortie_duration_s = 1124.0
                rec.takeoff_time = float(t) - 1124.0
                aged = True
        if abort_after_dispatch and fail_tick is not None and t == fail_tick:
            res = runner.state_store.apply([FailUAVCommand(t, abort_after_dispatch)])
            if res.rejected_commands:
                raise RuntimeError(res.rejected_commands)

        prev = runner.state_store.snapshot()
        step = runner.step()
        if t >= monitor_from:
            recs = runner.safety_assessor.report.uav_flight_records
            net = runner.comm_analyzer.analyze(step.snapshot)
            elig = {k for k, rc in recs.items() if rc.is_airborne and step.snapshot.uavs[k].active}
            if elig:
                e2e_elig += 1
                if elig.issubset(net.connected_uav_ids):
                    e2e_conn += 1
        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            swept_all = min(swept_all, m_all)
        if m_air is not None:
            swept_air = min(swept_air, m_air)
        for cmd in step.applied_commands:
            if cmd.__class__.__name__ == "HandoffRelayCommand":
                if progress_at_swap is None:
                    progress_at_swap = step.snapshot.tasks[task_id].service_progress
                swap_ticks.append(step.tick)
                swapped_incumbents.add(cmd.uav_id)
        for ev in step.events:
            if ev.event_type.name == "UAV_LANDED" and ev.entity_id in swapped_incumbents:
                inc_landing_ticks.append((ev.entity_id, step.tick))
        if abort_after_dispatch and fail_tick is None and mgr.handoff_dispatches >= 1:
            fail_tick = t + 2

    if pre_age is not None and not aged:
        raise RuntimeError(f"Pre-aging condition never reached in {name}")

    snap = runner.state_store.snapshot()
    rep = runner.safety_assessor.report
    task = snap.tasks[task_id]
    v_counts = Counter(v.violation_type for v in rep.violations)
    grounded = sum(
        runner.airspace.is_in_staging_area(u.position_xy) and not rep.uav_flight_records[k].is_airborne
        for k, u in snap.uavs.items()
    )
    post_prog = (
        round(max(0.0, task.service_progress - progress_at_swap), 2)
        if progress_at_swap is not None
        else 0.0
    )
    return {
        "scenario": name,
        "scenario_kind": kind,
        "policy": "predictive" if predictive else "reactive",
        "task_status": task.status.name,
        "task_progress_s": round(task.service_progress, 2),
        "post_handoff_progress_s": post_prog,
        "e2e_eligible_ticks": e2e_elig,
        "e2e_connected_ticks": e2e_conn,
        "e2e_outage_ticks": e2e_elig - e2e_conn,
        "handoff_eligible_events": mgr.handoff_eligible_events,
        "handoff_rejections": mgr.handoff_rejections,
        "handoff_rejection_reasons": dict(sorted(mgr.handoff_rejection_reasons.items())),
        "handoff_dispatches": mgr.handoff_dispatches,
        "handoff_completions": mgr.handoff_completions,
        "handoff_aborts": mgr.handoff_aborts,
        "handoff_abort_reasons": dict(sorted(mgr.handoff_abort_reasons.items())),
        "swap_ticks": swap_ticks,
        "incumbent_landings": inc_landing_ticks,
        "handoff_trace": list(mgr.handoff_trace),
        "min_swept_all_m": None if swept_all == float("inf") else round(swept_all, 6),
        "min_swept_airborne_m": None if swept_air == float("inf") else round(swept_air, 6),
        "geofence_violations": rep.geofence_violations_count,
        "max_sortie_s": round(rep.max_observed_sortie_duration_s, 2),
        "grounded_at_base": f"{grounded}/{len(snap.uavs)}",
        "violations_by_type": dict(sorted(v_counts.items())),
    }


def _std_uavs(ids_y: tuple[tuple[str, float], ...], bat_override: dict[str, float] | None = None) -> list[dict[str, Any]]:
    bat_override = bat_override or {}
    return [
        {"id": uid, "position": [-75, y], "battery_capacity": bat_override.get(uid, 7560)}
        for uid, y in ids_y
    ]


def run_case(name: str, predictive: bool) -> dict[str, Any]:
    if name == "planner_ground_spare":
        cfg = _base_config(
            2000, 0, 1050.0,
            uavs=_std_uavs((("uav_1", 460), ("uav_2", 480), ("uav_3", 500), ("uav_4", 520), ("uav_5", 540), ("uav_6", 560))),
            task_id="far_persist", task_xy=(220.0, 500.0),
        )
        return _execute(name, "PLANNER_UNAGED_PERSISTENT", predictive, cfg, "far_persist", monitor_from=0)

    if name == "persistent_warm":
        cfg = _base_config(1800, 1050, 1300.0, uavs=_std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540))))
        cmds = {
            0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            950: [AssignRelayRoleCommand(950, "P", STANDBY)],
            1000: [ReleaseRelayRoleCommand(1000, "P", Role.IDLE)],
            1050: [AssignTaskCommand(1050, "D", "survey_persist")],
        }
        reg = (1050, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=1050, created_time=1050.0))
        return _execute(name, "SYNTHETIC_PERSISTENT_TASK", predictive, cfg, "survey_persist", cmds=cmds, register_at=reg, monitor_from=1050)

    if name == "persistent_cold_pad":
        cfg = _base_config(1800, 1050, 1300.0, uavs=_std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540))))
        cmds = {
            0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            1050: [AssignTaskCommand(1050, "D", "survey_persist")],
        }
        reg = (1050, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=1050, created_time=1050.0))
        return _execute(name, "SYNTHETIC_PERSISTENT_TASK", predictive, cfg, "survey_persist", cmds=cmds, register_at=reg, monitor_from=1050)

    if name == "persistent_cold_pad_settled":
        cfg = _base_config(1800, 1000, 1300.0, uavs=_std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540))))
        cmds = {
            0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            1000: [AssignTaskCommand(1000, "D", "survey_persist")],
        }
        reg = (1000, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=1000, created_time=1000.0))
        return _execute(name, "SYNTHETIC_PERSISTENT_TASK", predictive, cfg, "survey_persist", cmds=cmds, register_at=reg, monitor_from=1000)

    if name == "persistent_no_spare":
        cfg = _base_config(1800, 1050, 1300.0, uavs=_std_uavs((("I", 500), ("U", 520), ("D", 460))))
        cmds = {
            0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            1050: [AssignTaskCommand(1050, "D", "survey_persist")],
        }
        reg = (1050, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=1050, created_time=1050.0))
        return _execute(name, "SYNTHETIC_PERSISTENT_TASK", predictive, cfg, "survey_persist", cmds=cmds, register_at=reg, monitor_from=1050)

    if name == "persistent_insufficient_reserve":
        cfg = _base_config(1800, 1000, 1300.0, uavs=_std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540)), bat_override={"P": 120.0}))
        cmds = {
            0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            1000: [AssignTaskCommand(1000, "D", "survey_persist")],
        }
        reg = (1000, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=1000, created_time=1000.0))
        return _execute(name, "SYNTHETIC_PERSISTENT_TASK", predictive, cfg, "survey_persist", cmds=cmds, register_at=reg, monitor_from=1000)

    if name == "persistent_relay_failure":
        cfg = _base_config(1800, 1050, 1300.0, uavs=_std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540))))
        cmds = {
            0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            1050: [AssignTaskCommand(1050, "D", "survey_persist")],
            1110: [FailUAVCommand(1110, "I")],
        }
        reg = (1050, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=1050, created_time=1050.0))
        return _execute(name, "SYNTHETIC_PERSISTENT_TASK", predictive, cfg, "survey_persist", cmds=cmds, register_at=reg, monitor_from=1050)

    if name == "persistent_blocked_route":
        # Park two failed blockers at both portal entries (0, 521) and (0, 479) outside U(15, 500) separation.
        cfg = _base_config(
            1800, 1000, 1300.0,
            uavs=[
                *_std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540))),
                {"id": "B_N", "position": [-20.0, 521.0], "battery_capacity": 7560},
                {"id": "B_S", "position": [-20.0, 479.0], "battery_capacity": 7560},
            ],
        )
        cmds = {
            0: [
                FailUAVCommand(0, "B_N"),
                FailUAVCommand(0, "B_S"),
                AssignRelayRoleCommand(0, "I", STATION, "D"),
            ],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            1000: [AssignTaskCommand(1000, "D", "survey_persist")],
        }
        reg = (1000, dict(chain_id="persist_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=1000, created_time=1000.0))
        return _execute(name, "SYNTHETIC_PERSISTENT_TASK", predictive, cfg, "survey_persist", cmds=cmds, register_at=reg, monitor_from=1000)

    if name in ("pre_aged_complete", "pre_aged_abort", "pre_aged_shared_station_reject"):
        mode = name.removeprefix("pre_aged_")
        cfg = _base_config(500, 100, 400.0, uavs=_std_uavs((("I", 500), ("U", 520), ("D", 460), ("P", 540))))
        cmds = {
            0: [AssignRelayRoleCommand(0, "I", STATION, "D")],
            8: [AssignRelayRoleCommand(8, "U", UPSTREAM, "D")],
            20: [AssignRelayRoleCommand(20, "P", STANDBY)],
            80: [ReleaseRelayRoleCommand(80, "P", Role.IDLE)],
            100: [AssignTaskCommand(100, "D", "survey_persist")],
        }
        reg = (100, dict(chain_id="aged_chain", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION], surveyor_id="D", task_id="survey_persist", created_tick=100, created_time=100.0))
        return _execute(
            name, "SYNTHETIC_PRE_AGED", predictive, cfg, "survey_persist",
            cmds=cmds, register_at=reg, monitor_from=100, pre_age=mode,
            abort_after_dispatch="P" if mode == "abort" else None,
        )

    raise ValueError(f"Unknown case: {name}")


ALL_CASES = (
    "planner_ground_spare",
    "persistent_warm",
    "persistent_cold_pad",
    "persistent_cold_pad_settled",
    "persistent_no_spare",
    "persistent_insufficient_reserve",
    "persistent_relay_failure",
    "persistent_blocked_route",
    "pre_aged_complete",
    "pre_aged_abort",
    "pre_aged_shared_station_reject",
)


def main() -> int:
    for case in ALL_CASES:
        for predictive in (False, True):
            print(json.dumps(run_case(case, predictive)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

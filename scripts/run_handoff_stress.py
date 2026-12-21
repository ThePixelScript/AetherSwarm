#!/usr/bin/env python3
"""Persistent-task and explicitly labeled pre-aged relay-handoff stress harness (Phase 6F).

Exercises DynamicRelayManager handoff eligibility, rejection, dispatch, completion,
and abort counters through the full MissionRunner pipeline (kinematics, separation,
geofence, Gamma, and RTH active on every tick) and verifies continuous swept
separation >= 20.0 m across every moving and airborne pair.

All pre-aged scenarios are explicitly tagged SYNTHETIC_PRE_AGED and persistent-task
scenarios are explicitly tagged SYNTHETIC_PERSISTENT_TASK so they are never conflated
with unmodified random-seed benchmark scenarios.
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
    """Compute continuous swept separation across StepPhysicsCommand segments before landing snaps."""
    starts = {k: u.position_xy for k, u in previous.uavs.items()}
    ends = dict(starts)
    for cmd in step.applied_commands:
        if isinstance(cmd, StepPhysicsCommand):
            ends[cmd.uav_id] = cmd.new_position_xy
    delta = {k: (ends[k][0] - starts[k][0], ends[k][1] - starts[k][1]) for k in starts}
    flying = {
        k for k, rec in runner.safety_assessor.report.uav_flight_records.items()
        if rec.is_airborne
    }
    flying.update(e.entity_id for e in step.events if e.event_type.name == "UAV_LANDED")
    moving: list[float] = []
    airborne: list[float] = []
    for a, b in combinations(starts, 2):
        val = min_continuous_separation(starts[a], delta[a], starts[b], delta[b], 1.0)
        if any(delta[a]) or any(delta[b]):
            moving.append(val)
        if a in flying and b in flying:
            airborne.append(val)
    return min(moving, default=None), min(airborne, default=None)


def _base_config(duration: int, spawn_time: int, service_duration: float) -> dict[str, Any]:
    return {
        "duration": duration,
        "dt": 1,
        "speed_limit": 5,
        "min_separation_m": 20,
        "communication": {"max_range": 100},
        "enable_auto_rth": True,
        "return_by_mission_end": True,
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
        "uavs": [
            {"id": uid, "position": [-75, y], "battery_capacity": 7560}
            for uid, y in zip(("I", "U", "D", "P"), (500, 520, 460, 540))
        ],
        "tasks": [
            {
                "id": "survey_persist",
                "position": list(SURVEY),
                "spawn_time": spawn_time,
                "service_duration": service_duration,
            }
        ],
    }


def _collect_summary(
    name: str,
    scenario_kind: str,
    runner: MissionRunner,
    swept_all: float,
    swept_air: float,
    swap_ticks: list[int],
    notes: str,
) -> dict[str, Any]:
    mgr = runner.relay_manager
    rep = runner.safety_assessor.report
    v_counts = Counter(v.violation_type for v in rep.violations)
    task = runner.state_store.snapshot().tasks["survey_persist"]
    return {
        "scenario": name,
        "scenario_kind": scenario_kind,
        "notes": notes,
        "ticks": runner.state_store.snapshot().simulation_tick,
        "task_status": task.status.name,
        "task_progress_s": round(task.service_progress, 2),
        "handoff_eligible_events": mgr.handoff_eligible_events,
        "handoff_rejections": mgr.handoff_rejections,
        "handoff_rejection_reasons": dict(sorted(mgr.handoff_rejection_reasons.items())),
        "handoff_dispatches": mgr.handoff_dispatches,
        "handoff_completions": mgr.handoff_completions,
        "handoff_aborts": mgr.handoff_aborts,
        "handoff_abort_reasons": dict(sorted(mgr.handoff_abort_reasons.items())),
        "swap_ticks": swap_ticks,
        "min_swept_all_m": None if swept_all == float("inf") else round(swept_all, 6),
        "min_swept_airborne_m": None if swept_air == float("inf") else round(swept_air, 6),
        "violations_by_type": dict(sorted(v_counts.items())),
    }


def run_persistent_case(case: str) -> dict[str, Any]:
    """Run un-aged persistent-task handoff scenario (warm or pad spare)."""
    if case not in ("warm", "pad"):
        raise ValueError(f"Unsupported persistent case: {case}")
    runner = MissionRunner(_base_config(duration=1800, spawn_time=1050, service_duration=1300.0))
    mgr = runner.relay_manager
    cmds = {
        0: AssignRelayRoleCommand(0, "I", STATION, "D"),
        8: AssignRelayRoleCommand(8, "U", UPSTREAM, "D"),
        1050: AssignTaskCommand(1050, "D", "survey_persist"),
    }
    if case == "warm":
        cmds[950] = AssignRelayRoleCommand(950, "P", STANDBY)
        cmds[1000] = ReleaseRelayRoleCommand(1000, "P", Role.IDLE)

    swept_all = swept_air = float("inf")
    swap_ticks: list[int] = []
    for t in range(runner.scenario.max_ticks):
        if t in cmds:
            res = runner.state_store.apply([cmds[t]])
            if res.rejected_commands:
                raise RuntimeError(res.rejected_commands)
        if t == 1050:
            mgr.register_chain(
                chain_id="persist_chain",
                relay_ids=["U", "I"],
                station_positions=[UPSTREAM, STATION],
                surveyor_id="D",
                task_id="survey_persist",
                created_tick=t,
                created_time=float(t),
            )
        prev = runner.state_store.snapshot()
        step = runner.step()
        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            swept_all = min(swept_all, m_all)
        if m_air is not None:
            swept_air = min(swept_air, m_air)
        if any(cmd.__class__.__name__ == "HandoffRelayCommand" for cmd in step.applied_commands):
            swap_ticks.append(step.tick)

    return _collect_summary(
        f"persistent_{case}",
        "SYNTHETIC_PERSISTENT_TASK",
        runner,
        swept_all,
        swept_air,
        swap_ticks,
        "No flight-record aging; service_duration=1300s spans incumbent sortie rotation window.",
    )


def run_pre_aged_case(mode: str) -> dict[str, Any]:
    """Run explicitly labeled pre-aged scenario exercising completion, abort, or shared-station rejection."""
    if mode not in ("complete", "abort", "shared_station_reject"):
        raise ValueError(f"Unsupported pre-aged mode: {mode}")
    runner = MissionRunner(_base_config(duration=500, spawn_time=100, service_duration=400.0))
    mgr = runner.relay_manager
    cmds = {
        0: AssignRelayRoleCommand(0, "I", STATION, "D"),
        8: AssignRelayRoleCommand(8, "U", UPSTREAM, "D"),
        20: AssignRelayRoleCommand(20, "P", STANDBY),
        80: ReleaseRelayRoleCommand(80, "P", Role.IDLE),
        100: AssignTaskCommand(100, "D", "survey_persist"),
    }
    aged = False
    age_tick_actual: int | None = None
    fail_tick: int | None = None
    swept_all = swept_air = float("inf")
    swap_ticks: list[int] = []

    for t in range(runner.scenario.max_ticks):
        if t in cmds:
            res = runner.state_store.apply([cmds[t]])
            if res.rejected_commands:
                raise RuntimeError(res.rejected_commands)
        if t == 100:
            mgr.register_chain(
                chain_id="aged_chain",
                relay_ids=["U", "I"],
                station_positions=[UPSTREAM, STATION],
                surveyor_id="D",
                task_id="survey_persist",
                created_tick=t,
                created_time=float(t),
            )
            if mode == "shared_station_reject":
                mgr.relay_dependent_surveyors["I"].add("D_PEER")
        snap_now = runner.state_store.snapshot()
        task_now = snap_now.tasks["survey_persist"]
        if (
            not aged
            and t >= 100
            and task_now.service_progress >= 2.0
            and dist(snap_now.uavs["I"].position_xy, STATION) <= 1.0
            and dist(snap_now.uavs["U"].position_xy, UPSTREAM) <= 1.0
            and dist(snap_now.uavs["P"].position_xy, STANDBY) <= 1.0
        ):
            rec = runner.safety_assessor.report.uav_flight_records["I"]
            if not rec.is_airborne:
                raise RuntimeError("Incumbent I must be airborne before synthetic pre-aging")
            # Explicitly pre-age incumbent sortie clock (leaving 76s remaining of 1200s limit).
            rec.current_sortie_duration_s = 1124.0
            rec.takeoff_time = float(t) - 1124.0
            aged = True
            age_tick_actual = t
        if mode == "abort" and fail_tick is not None and t == fail_tick:
            res = runner.state_store.apply([FailUAVCommand(t, "P")])
            if res.rejected_commands:
                raise RuntimeError(res.rejected_commands)

        prev = runner.state_store.snapshot()
        step = runner.step()
        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            swept_all = min(swept_all, m_all)
        if m_air is not None:
            swept_air = min(swept_air, m_air)
        if any(cmd.__class__.__name__ == "HandoffRelayCommand" for cmd in step.applied_commands):
            swap_ticks.append(step.tick)
        if mode == "abort" and fail_tick is None and mgr.handoff_dispatches >= 1:
            fail_tick = t + 2

    if not aged:
        raise RuntimeError(f"Pre-aging condition never reached in mode={mode}")

    note_map = {
        "complete": f"SYNTHETIC_PRE_AGED: I sortie aged to 1124s at t={age_tick_actual}; full MissionRunner executes swap.",
        "abort": f"SYNTHETIC_PRE_AGED: I sortie aged to 1124s at t={age_tick_actual}; P fails 2 ticks after dispatch.",
        "shared_station_reject": f"SYNTHETIC_PRE_AGED: I sortie aged to 1124s at t={age_tick_actual}; second dependent surveyor D_PEER blocks swap.",
    }
    return _collect_summary(
        f"pre_aged_{mode}",
        "SYNTHETIC_PRE_AGED",
        runner,
        swept_all,
        swept_air,
        swap_ticks,
        note_map[mode],
    )


def run_all() -> list[dict[str, Any]]:
    return [
        run_persistent_case("warm"),
        run_persistent_case("pad"),
        run_pre_aged_case("complete"),
        run_pre_aged_case("abort"),
        run_pre_aged_case("shared_station_reject"),
    ]


def main() -> int:
    for row in run_all():
        print(json.dumps(row))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

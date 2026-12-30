"""Phase 6J tests for predictive ground-to-chain relay replacement and hidden-POI all_done semantics."""
from __future__ import annotations

from dataclasses import replace
from math import dist
from pathlib import Path
from runpy import run_path

from ares_swarm.autonomy.handoff import HandoffGuard, route_via_portal
from ares_swarm.autonomy.relay_manager import ChainStatus, DynamicRelayManager, RelayChain, RelayManagementConfig
from ares_swarm.core.commands import AssignRelayRoleCommand, AssignTaskCommand, FailUAVCommand
from ares_swarm.core.enums import Role, RTHState, SortieState, TaskStatus
from ares_swarm.simulation.runner import MissionRunner

_EVAL = run_path(str(Path(__file__).resolve().parents[2] / "scripts" / "run_predictive_handoff_eval.py"))


def test_timing_contract_non_double_counted_and_portal_routed():
    """Verify predictive timing contract sums disjoint intervals and routes grounded spares via portal."""
    cfg = _EVAL["_base_config"](
        1800, 1000, 1300.0,
        uavs=_EVAL["_std_uavs"]((("I", 500), ("U", 520), ("D", 460), ("P", 540))),
    )
    runner = MissionRunner(cfg, enable_predictive_handoff=True)
    runner.state_store.apply([
        AssignRelayRoleCommand(0, "I", (105.0, 500.0), "D"),
        AssignRelayRoleCommand(8, "U", (15.0, 500.0), "D"),
        AssignTaskCommand(1000, "D", "survey_persist"),
    ])
    for _ in range(1000):
        runner.step()
    snap = runner.state_store.snapshot()
    net = runner.comm_analyzer.analyze(snap)
    guard = HandoffGuard(runner.scenario, runner.safety_assessor, runner.rth_router,
                         runner.relay_manager.config, snap, net)
    budget = guard.compute_timing_budget(snap.uavs["I"], snap.uavs["P"], (105.0, 479.0))
    assert budget.is_cold_spare is True
    assert budget.waypoints == ((0.0, 479.0), (105.0, 479.0))
    assert budget.t_handoff_total_s == budget.t_approach_s + budget.t_verify_s
    assert budget.t_lead_window_s == budget.t_handoff_total_s + runner.relay_manager.config.predictive_lead_margin_s
    assert budget.spare_elapsed_s == 0.0
    assert budget.spare_sortie_ok and budget.spare_battery_ok and budget.spare_horizon_ok
    # Grounded spare route stays completely inside corridor U arena.
    prev = snap.uavs["P"].position_xy
    for wp in budget.waypoints:
        assert runner.airspace.is_in_authorized_union(wp)
        mid = ((prev[0] + wp[0]) * 0.5, (prev[1] + wp[1]) * 0.5)
        assert runner.airspace.is_in_authorized_union(mid)
        prev = wp
    # Single-sortie mode prohibits relaunching a previously landed spare.
    rec_p = runner.safety_assessor.report.uav_flight_records["P"]
    rec_p.landing_time = 500.0
    runner.safety_assessor.enforce_single_sortie = True
    try:
        assert guard._is_eligible_cold_spare(snap.uavs["P"]) is False
    finally:
        runner.safety_assessor.enforce_single_sortie = False


def test_planner_driven_ground_spare_predictive_vs_reactive():
    """Un-aged planner mission: predictive launches ground spare uav_5 and swaps uav_4 with 0 outage."""
    reactive = _EVAL["run_case"]("planner_ground_spare", False)
    predictive = _EVAL["run_case"]("planner_ground_spare", True)
    assert reactive["task_status"] == "COMPLETE"
    assert reactive["handoff_dispatches"] == 0
    assert reactive["handoff_completions"] == 0
    assert reactive["e2e_outage_ticks"] == 0

    assert predictive["task_status"] == "COMPLETE"
    assert predictive["handoff_dispatches"] == 1
    assert predictive["handoff_completions"] == 1
    assert predictive["handoff_aborts"] == 0
    assert predictive["swap_ticks"] == [1153]
    assert predictive["post_handoff_progress_s"] > 0.0
    assert predictive["e2e_outage_ticks"] == 0
    assert any(uid == "uav_4" and tick <= 1200 for uid, tick in predictive["incumbent_landings"])
    events = [ev["event"] for ev in predictive["handoff_trace"]]
    assert events == ["DISPATCH", "ARRIVAL", "LINK_VERIFIED", "SWAP"]
    assert predictive["handoff_trace"][0]["is_cold_spare"] is True
    assert predictive["min_swept_all_m"] >= 20.0 - 1e-6
    assert predictive["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert predictive["geofence_violations"] == 0
    assert predictive["max_sortie_s"] <= 1200.0
    assert predictive["grounded_at_base"] == "6/6"
    assert not predictive["violations_by_type"]


def test_predictive_cold_pad_settled_completes_and_increases_progress():
    """Controlled un-aged cold-spare swap completes when surveyor is settled, advancing task progress."""
    reactive = _EVAL["run_case"]("persistent_cold_pad_settled", False)
    predictive = _EVAL["run_case"]("persistent_cold_pad_settled", True)
    assert reactive["handoff_completions"] == 0
    assert predictive["handoff_dispatches"] == 1
    assert predictive["handoff_completions"] == 1
    assert predictive["task_progress_s"] > reactive["task_progress_s"]
    assert predictive["post_handoff_progress_s"] > 0.0
    assert predictive["e2e_outage_ticks"] == 0
    assert predictive["min_swept_all_m"] >= 20.0 - 1e-6
    assert predictive["max_sortie_s"] <= 1200.0
    assert not predictive["violations_by_type"]


def test_predictive_honest_rejections_and_aborts():
    """Insufficient reserve, blocked route, moving-downstream RF breach, and no-spare fail cleanly."""
    ins = _EVAL["run_case"]("persistent_insufficient_reserve", True)
    assert ins["handoff_dispatches"] == 0
    assert "insufficient_spare_reserve" in ins["handoff_rejection_reasons"]
    assert not ins["violations_by_type"]

    blk = _EVAL["run_case"]("persistent_blocked_route", True)
    assert blk["handoff_dispatches"] == 0
    assert "approach_path_blocked" in blk["handoff_rejection_reasons"]
    assert blk["min_swept_all_m"] >= 20.0 - 1e-6
    assert not blk["violations_by_type"]

    moving = _EVAL["run_case"]("persistent_cold_pad", True)
    assert moving["handoff_dispatches"] == 1
    assert moving["handoff_completions"] == 0
    assert moving["handoff_aborts"] == 1
    assert "rf_margin_exceeded" in moving["handoff_abort_reasons"]
    assert moving["e2e_outage_ticks"] == 0
    assert not moving["violations_by_type"]

    no_sp = _EVAL["run_case"]("persistent_no_spare", True)
    assert no_sp["handoff_dispatches"] == 0
    assert "no_connected_idle_spare" in no_sp["handoff_rejection_reasons"]
    assert not no_sp["violations_by_type"]


def test_pending_predictive_spare_released_if_incumbent_hits_rth():
    """If an incumbent becomes unusable mid-approach, the in-transit predictive spare is released to RTH."""
    cfg = _EVAL["_base_config"](
        120, 0, 200.0,
        uavs=[
            {"id": "I", "position": [-75, 500], "battery_capacity": 7560},
            {"id": "U", "position": [-75, 520], "battery_capacity": 7560},
            {"id": "D", "position": [-75, 460], "battery_capacity": 7560},
            {"id": "P", "position": [20.0, 521.0], "battery_capacity": 7560},
        ],
    )
    runner = MissionRunner(cfg, enable_predictive_handoff=True)
    runner.state_store.apply([
        AssignRelayRoleCommand(0, "I", (105.0, 500.0), "D"),
        AssignRelayRoleCommand(0, "U", (15.0, 500.0), "D"),
        AssignRelayRoleCommand(0, "P", (105.0, 521.0), "D"),
        AssignTaskCommand(0, "D", "survey_persist"),
    ])
    mgr = runner.relay_manager
    chain = RelayChain(
        chain_id="c1", task_id="survey_persist", surveyor_id="D",
        relay_ids=["U", "I"], station_positions=[(15.0, 500.0), (105.0, 500.0)],
        created_tick=0, created_time=0.0, status=ChainStatus.HANDOFF,
        pending_handoffs={1: {"station_idx": 1, "incumbent_id": "I", "replacement_id": "P",
                              "station_position": (105.0, 521.0), "is_cold_spare": True,
                              "status": "IN_PROGRESS", "start_tick": 0, "start_time": 0.0}},
    )
    mgr.register_chain(chain)
    runner.state_store.apply([FailUAVCommand(0, "I")])
    step = runner.step()
    assert mgr.handoff_aborts == 1
    assert mgr.handoff_abort_reasons.get("incumbent_lost_or_rth") == 1
    assert not chain.pending_handoffs
    assert step.snapshot.uavs["P"].rth_state == RTHState.ACTIVE
    assert step.snapshot.uavs["P"].role == Role.IDLE


def test_hidden_poi_all_done_does_not_leak_undiscovered_tasks():
    """all_done triggers RTH using materialized tasks only (no oracle peek at undiscovered hidden POIs)."""
    cfg = {
        "duration": 600,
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
            "enforce_single_sortie": False,
            "max_sortie_duration_s": 1200,
            "enforce_separation": True,
            "enforce_geofence": True,
            "enable_relay_manager": True,
            "enable_connectivity_aware_planning": True,
            "airspace": {"enabled": True, "staging_pad_radius_m": 75, "corridor_bounds_y": [400, 600]},
        },
        "uavs": [
            {"id": "uav_1", "position": [-75.0, 500.0], "battery_capacity": 5000.0},
            {"id": "uav_2", "position": [-75.0, 520.0], "battery_capacity": 5000.0},
        ],
        "tasks": [
            {"id": "known_1", "position": [10.0, 500.0], "spawn_time": 0.0, "service_duration": 2.0},
        ],
        "hidden_pois": [
            {"id": "hidden_far", "position": [900.0, 900.0], "spawn_time": 0.0, "service_duration": 2.0},
        ],
    }
    runner = MissionRunner(cfg)
    rth_triggered_without_hidden = False
    for _ in range(100):
        step = runner.step()
        # Undiscovered hidden POI must never leak into authoritative snapshot/tasks.
        assert "hidden_far" not in step.snapshot.tasks
        if step.snapshot.tasks["known_1"].status == TaskStatus.COMPLETE:
            if any(u.rth_state == RTHState.ACTIVE for u in step.snapshot.uavs.values()):
                rth_triggered_without_hidden = True
    assert rth_triggered_without_hidden is True
    assert runner.discovery_manager.total_discoveries == 0
    assert runner.discovery_manager.total_hidden_pois == 1
    # Grounded READY uav_2 stays READY instead of looping into fake landings.
    assert runner.state_store.snapshot().uavs["uav_2"].sortie_state == SortieState.READY

    # A hidden POI along the return sweep is still discovered and materialized normally.
    cfg_sweep = {**cfg, "hidden_pois": [{"id": "hidden_near", "position": [20.0, 500.0], "spawn_time": 0.0, "service_duration": 2.0}]}
    runner_sweep = MissionRunner(cfg_sweep)
    discovered = False
    for _ in range(100):
        step = runner_sweep.step()
        if "hidden_near" in step.snapshot.tasks:
            discovered = True
            break
    assert discovered is True

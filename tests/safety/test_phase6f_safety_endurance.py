"""Deterministic Phase 6F regression tests for safety, geofence, endurance, and N=13 staging."""
from __future__ import annotations

from itertools import combinations
import math
from pathlib import Path
from types import MappingProxyType

import pytest

from ares_swarm.autonomy.handoff import HandoffGuard
from ares_swarm.autonomy.relay_manager import DynamicRelayManager, RelayChain, RelayManagementConfig
from ares_swarm.core.commands import StartRTHCommand, StepPhysicsCommand
from ares_swarm.core.enums import Role, RTHState, SortieState
from ares_swarm.core.models import StateSnapshot, UAVState
from ares_swarm.safety.airspace import ChallengeAirspace, FlightPhase
from ares_swarm.safety.geofence import GeofenceEnforcer
from ares_swarm.safety.rth_router import RTHRouter
from ares_swarm.safety.safety_assessor import SafetyAssessor, UAVFlightRecord
from ares_swarm.safety.separation import SeparationEnforcer, min_continuous_separation
from ares_swarm.simulation.runner import MissionRunner
from ares_swarm.simulation.scenario import (
    ChallengeAirspaceConfig,
    ChallengeProfileConfig,
    CommunicationConfig,
    ScenarioConfig,
)


def _snap(uavs: dict[str, UAVState], gcs: tuple[float, float] = (-75.0, 500.0), tick: int = 0) -> StateSnapshot:
    return StateSnapshot(
        simulation_tick=tick,
        simulation_time=float(tick),
        state_version=tick,
        uavs=MappingProxyType(uavs),
        tasks=MappingProxyType({}),
        gcs_position=gcs,
    )


def test_airspace_validate_segment_catches_nonconvex_corner_clip():
    """Exact segment check rejects a chord whose endpoints are inside the union but clips outside."""
    airspace = ChallengeAirspace(
        arena_bounds_x=(0.0, 1000.0),
        arena_bounds_y=(0.0, 1000.0),
        corridor_bounds_x=(-75.0, 0.0),
        corridor_bounds_y=(400.0, 600.0),
        staging_pad_center=(-75.0, 500.0),
        staging_pad_radius_m=15.0,
    )
    p_corridor = (-2.0, 599.0)
    p_arena = (2.0, 605.0)
    assert airspace.is_in_authorized_union(p_corridor)
    assert airspace.is_in_authorized_union(p_arena)
    assert not airspace.is_segment_in_authorized_union(p_corridor, p_arena)
    ok, _ = airspace.validate_segment(p_corridor, p_arena, FlightPhase.INGRESS)
    assert not ok

    # Convex fast path inside arena stays valid.
    ok_arena, _ = airspace.validate_segment((50.0, 100.0), (500.0, 900.0), FlightPhase.MISSION)
    assert ok_arena
    # MISSION phase cannot exit west into corridor.
    ok_mission_exit, _ = airspace.validate_segment((1.0, 500.0), (-1.0, 500.0), FlightPhase.MISSION)
    assert not ok_mission_exit


def test_separation_detour_stays_inside_corridor_and_preserves_20m():
    """Reproduces the s20170 failure geometry: detour must stay inside corridor while keeping >=20m separation."""
    airspace = ChallengeAirspace(
        arena_bounds_x=(0.0, 1000.0),
        arena_bounds_y=(0.0, 1000.0),
        corridor_bounds_x=(-75.0, 0.0),
        corridor_bounds_y=(400.0, 600.0),
        staging_pad_center=(-75.0, 500.0),
        staging_pad_radius_m=15.0,
    )
    geo = GeofenceEnforcer(airspace=airspace, margin_m=1.0)
    sep = SeparationEnforcer(min_separation_m=20.0, gcs_position=(-75.0, 500.0))

    u4 = UAVState(id="uav_4", position_xy=(-1.0, 576.0), target_position=(-1.0, 576.0), active=True)
    u5 = UAVState(id="uav_5", position_xy=(-6.248, 596.638), target_position=(28.13, 675.38), active=True)
    cmds, _ = sep.enforce_step(
        _snap({"uav_4": u4, "uav_5": u5}),
        configured_speed=5.0,
        dt=1.0,
        idle_rate=1.0,
        movement_rate=0.5,
        airspace=airspace,
        flight_phases={"uav_4": FlightPhase.INGRESS, "uav_5": FlightPhase.INGRESS},
        geofence_enforcer=geo,
    )
    c5 = next(c for c in cmds if c.uav_id == "uav_5")
    ok, reason = airspace.validate_segment(u5.position_xy, c5.new_position_xy, FlightPhase.INGRESS)
    assert ok, f"Accepted detour exited corridor: {reason}"
    assert min_continuous_separation(u5.position_xy, c5.new_velocity_xy, u4.position_xy, (0.0, 0.0), 1.0) >= 20.0


def test_geofence_enforcer_allows_inward_recovery_from_outside():
    """Outward-only truncation signs must not stop an already-outside UAV from re-entering the corridor."""
    airspace = ChallengeAirspace(
        corridor_bounds_x=(-75.0, 0.0),
        corridor_bounds_y=(400.0, 600.0),
        staging_pad_center=(-75.0, 500.0),
        staging_pad_radius_m=15.0,
    )
    geo = GeofenceEnforcer(airspace=airspace, margin_m=1.0)
    u = UAVState(id="u9", position_xy=(-15.24, 602.84), target_position=(-15.24, 595.0))
    p1, _, _ = geo.compute_effective_movement(u, configured_speed=5.0, dt=1.0, tick=1, sim_time=1.0)
    assert airspace.is_in_corridor(p1)
    assert p1[1] < 600.0


def test_rth_router_backs_out_to_align_x_when_west_of_threshold():
    """Regression for s20300/s10142: unaligned RTH UAV west of -50 must align at -50, never behind parked pads."""
    router = RTHRouter(gcs_position=(-75.0, 500.0), corridor_bounds_y=(360.0, 640.0))
    router.register_uav_lane("uav_5", 460.0)
    u5 = UAVState(id="uav_5", position_xy=(-71.43, 420.08), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING)
    tgt = router.get_rth_target(u5)
    assert tgt == (-50.0, 460.0)


def test_rth_stall_escape_clears_obstacle_without_violations():
    """Adversarial stalled RTH UAV blocked directly ahead escapes via sign-consistent wider arc safely."""
    airspace = ChallengeAirspace(
        arena_bounds_x=(0.0, 1000.0),
        arena_bounds_y=(0.0, 1000.0),
        corridor_bounds_x=(-75.0, 0.0),
        corridor_bounds_y=(400.0, 600.0),
    )
    sep = SeparationEnforcer(min_separation_m=20.0, gcs_position=(-75.0, 500.0))
    # Box u_rth from front (west, NW, SW) leaving only NE/SE (>105 deg from west).
    blockers = {
        "b_nw": UAVState(id="b_nw", position_xy=(42.0, 518.5), active=True),
        "b_sw": UAVState(id="b_sw", position_xy=(42.0, 481.5), active=True),
        "b_n": UAVState(id="b_n", position_xy=(52.0, 520.0), active=True),
        "b_s": UAVState(id="b_s", position_xy=(52.0, 480.0), active=True),
    }
    u_rth = UAVState(id="u_rth", position_xy=(50.0, 500.0), target_position=(0.0, 500.0), rth_state=RTHState.ACTIVE, active=True)
    pos = u_rth.position_xy
    phases = {k: FlightPhase.EGRESS for k in ("u_rth", *blockers)}
    moved = False
    for t in range(5):
        u_cur = UAVState(id="u_rth", position_xy=pos, target_position=(0.0, 500.0), rth_state=RTHState.ACTIVE, active=True)
        cmds, _ = sep.enforce_step(
            _snap({"u_rth": u_cur, **blockers}, tick=t),
            configured_speed=5.0,
            dt=1.0,
            idle_rate=1.0,
            movement_rate=0.5,
            airspace=airspace,
            flight_phases=phases,
        )
        c = next(cmd for cmd in cmds if cmd.uav_id == "u_rth")
        for b in blockers.values():
            assert min_continuous_separation(pos, c.new_velocity_xy, b.position_xy, (0.0, 0.0), 1.0) >= 20.0
        assert airspace.validate_segment(pos, c.new_position_xy, FlightPhase.EGRESS)[0]
        if math.dist(pos, c.new_position_xy) > 1.0:
            moved = True
        pos = c.new_position_xy
    assert moved, "Expected wider RTH stall escape arc to break the 3-sided trap"


def test_safety_assessor_uses_lane_route_and_reports_infeasible_rth():
    """Assessor uses portal+lane route distance and flags impossible sortie/battery and alignment pressure."""
    airspace = ChallengeAirspace(
        arena_bounds_x=(0.0, 1000.0),
        arena_bounds_y=(0.0, 1000.0),
        corridor_bounds_x=(-75.0, 0.0),
        corridor_bounds_y=(400.0, 600.0),
        staging_pad_center=(-75.0, 500.0),
        staging_pad_radius_m=15.0,
    )
    assessor = SafetyAssessor(
        gcs_position=(-75.0, 500.0),
        airspace=airspace,
        max_sortie_duration_s=1200.0,
        enforce_sortie_limit=True,
    )
    # Place u1 at (15, 500) with lane 520: actual route = dist((15,500),(0,520)) + 75 = 100m = 20s.
    # (Legacy (0,500) estimate gave 90m = 18s.)
    u1 = UAVState(id="u1", position_xy=(15.0, 500.0), battery_energy=5000.0, battery_capacity=5000.0, active=True)
    # u2 has only 10s sortie left at 175m (~35s) from GCS and low battery.
    u2 = UAVState(id="u2", position_xy=(100.0, 500.0), battery_energy=10.0, battery_capacity=5000.0, active=True)
    assessor.report.uav_flight_records["u1"] = UAVFlightRecord(uav_id="u1", is_airborne=True, current_sortie_duration_s=1160.0)
    assessor.report.uav_flight_records["u2"] = UAVFlightRecord(uav_id="u2", is_airborne=True, current_sortie_duration_s=1190.0)

    cmds = assessor.evaluate_rth_triggers(
        _snap({"u1": u1, "u2": u2}, tick=10),
        speed_limit=5.0,
        idle_rate=1.0,
        movement_rate=0.5,
        enable_battery_rth=True,
        enable_sortie_rth=True,
        rth_lanes={"u1": 520.0, "u2": 540.0},
    )
    assert {c.uav_id for c in cmds} == {"u1", "u2"}
    reasons = {e["reason"] for e in assessor.report.infeasible_rth_events}
    assert "SORTIE_UNOBSTRUCTED_INFEASIBLE" in reasons
    assert "BATTERY_UNOBSTRUCTED_INFEASIBLE" in reasons
    # Violation reporting is never suppressed when sortie exceeds 1200s.
    assessor.report.uav_flight_records["u2"].current_sortie_duration_s = 1205.0
    assessor.report.uav_flight_records["u2"].takeoff_time = -1195.0
    viols = assessor.assess_snapshot(_snap({"u1": u1, "u2": u2}, tick=10))
    assert any(v.violation_type == "FLIGHT_DURATION" and v.entity_ids == ("u2",) for v in viols)


def _swept_step_min(runner: MissionRunner, previous: StateSnapshot, step) -> tuple[float | None, float | None]:
    """Minimum continuous swept separation over linear StepPhysicsCommand segments."""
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


def test_simultaneous_returns_no_spare_six_uavs():
    """Six simultaneous RTH returns with no spare relays preserve >=20m separation and geofence."""
    gcs = (-75.0, 500.0)
    airspace_cfg = ChallengeAirspaceConfig(
        enabled=True,
        staging_pad_center=gcs,
        staging_pad_radius_m=60.0,
        corridor_bounds_x=(-75.0, 0.0),
        corridor_bounds_y=(400.0, 600.0),
        arena_bounds_x=(0.0, 1000.0),
        arena_bounds_y=(0.0, 1000.0),
    )
    prof = ChallengeProfileConfig(
        enabled=True,
        airspace=airspace_cfg,
        enforce_separation=True,
        enforce_geofence=True,
        enforce_sortie_limit=True,
        max_sortie_duration_s=1200.0,
    )
    # 6 UAVs spaced near the portal with swapped Y coordinates relative to their pad lanes.
    uavs = tuple(
        {
            "id": f"uav_{i + 1}",
            "position": [60.0 + (i % 2) * 25.0, 550.0 - i * 20.0],
            "role": "IDLE",
            "battery_capacity": 4200.0,
            "battery_energy": 4200.0,
        }
        for i in range(6)
    )
    scenario = ScenarioConfig(
        name="adversarial_6_simultaneous_rth",
        seed=7,
        dt=1.0,
        speed_limit=5.0,
        duration=220.0,
        max_ticks=220,
        gcs_position=gcs,
        communication=CommunicationConfig(max_range=100.0),
        uavs=uavs,
        tasks=(),
        challenge_profile=prof,
    )
    runner = MissionRunner(scenario)
    for i in range(6):
        runner.rth_router.register_uav_lane(f"uav_{i + 1}", 450.0 + i * 20.0)
    snap0 = runner.state_store.snapshot()
    runner.state_store.apply([StartRTHCommand(0, f"uav_{i + 1}") for i in range(6)])
    min_swept_all = min_swept_air = float("inf")
    for _ in range(200):
        prev = runner.state_store.snapshot()
        step = runner.step()
        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            min_swept_all = min(min_swept_all, m_all)
        if m_air is not None:
            min_swept_air = min(min_swept_air, m_air)
    final = runner.state_store.snapshot()
    assert min_swept_all >= 20.0 - 1e-9
    assert min_swept_air >= 20.0 - 1e-9
    assert runner.safety_assessor.report.separation_violations_count == 0
    assert runner.safety_assessor.report.geofence_violations_count == 0
    assert all(u.rth_state == RTHState.COMPLETE for u in final.uavs.values())


def test_n13_staging_geometry_audit():
    """Verify original, widened, and proposed 2-column N=13 staging geometry bounds explicitly."""
    gcs = (-75.0, 500.0)
    orig_1col = [(-75.0, 380.0 + 20.0 * i) for i in range(13)]
    assert max(math.dist(gcs, p) for p in orig_1col) == pytest.approx(120.0)
    assert sum(math.dist(gcs, p) <= 100.0 for p in orig_1col) == 11
    assert sum(400.0 <= p[1] <= 600.0 for p in orig_1col) == 11

    router_orig = RTHRouter(gcs_position=gcs, corridor_bounds_y=(400.0, 600.0))
    for i, p in enumerate(orig_1col):
        router_orig.register_uav_lane(f"uav_{i + 1}", p[1])
    router_orig.separate_lanes()
    assert len(set(router_orig.uav_rth_lanes.values())) < 13  # Original [400,600] cannot separate 13 lanes.

    router_wide = RTHRouter(gcs_position=gcs, corridor_bounds_y=(360.0, 640.0))
    for i, p in enumerate(orig_1col):
        router_wide.register_uav_lane(f"uav_{i + 1}", p[1])
    router_wide.separate_lanes()
    assert len(set(router_wide.uav_rth_lanes.values())) == 13

    proposed_2col = [(-75.0, 440.0 + 20.0 * i) for i in range(7)] + [(-55.0, 450.0 + 20.0 * i) for i in range(6)]
    assert max(math.dist(gcs, p) for p in proposed_2col) == pytest.approx(60.0)
    assert all(400.0 <= p[1] <= 600.0 and -75.0 <= p[0] <= 0.0 for p in proposed_2col)
    for i in range(len(proposed_2col)):
        for j in range(i + 1, len(proposed_2col)):
            assert math.dist(proposed_2col[i], proposed_2col[j]) >= 20.0


def test_saved_6e_corridor_escape_scenario_zero_geofence():
    """Saved 6E worst geofence case (corner_biased_N05_hidden_s20170_holdout) has 0 geofence/sep violations."""
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
    import benchmark_generalization as bg

    built = bg.build_scenario("corner_biased", 5, "hidden", 20170, "holdout")
    runner = MissionRunner(built["scenario_dict"])
    min_swept_all = min_swept_air = float("inf")
    for _ in range(runner.scenario.max_ticks):
        prev = runner.state_store.snapshot()
        step = runner.step()
        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            min_swept_all = min(min_swept_all, m_all)
        if m_air is not None:
            min_swept_air = min(min_swept_air, m_air)
    rep = runner.safety_assessor.report
    assert min_swept_all >= 20.0 - 1e-9
    assert min_swept_air >= 20.0 - 1e-9
    assert rep.geofence_violations_count == 0
    assert rep.separation_violations_count == 0


def test_handoff_guard_choose_with_reason_and_manager_reset():
    """Verify deterministic admission rejection reasons and full counter reset."""
    mgr = DynamicRelayManager()
    mgr.handoff_eligible_events = 3
    mgr.handoff_rejections = 2
    mgr.handoff_rejection_reasons["no_connected_idle_spare"] = 2
    mgr.handoff_dispatches = 1
    mgr.handoff_completions = 1
    mgr.handoff_aborts = 1
    mgr.handoff_abort_reasons["replacement_aborted"] = 1
    mgr.reset()
    assert mgr.handoff_eligible_events == 0
    assert mgr.handoff_rejections == 0
    assert mgr.handoff_rejection_reasons == {}
    assert mgr.handoff_dispatches == 0
    assert mgr.handoff_completions == 0
    assert mgr.handoff_aborts == 0
    assert mgr.handoff_abort_reasons == {}

    snap = _snap(
        {"I": UAVState(id="I", position_xy=(105.0, 500.0), role=Role.RELAY, active=True)},
        tick=1,
    )
    sc = ScenarioConfig(
        name="reason_check",
        seed=1,
        dt=1.0,
        speed_limit=5.0,
        duration=100.0,
        max_ticks=100,
        gcs_position=(-75.0, 500.0),
        communication=CommunicationConfig(max_range=100.0),
        uavs=(),
        tasks=(),
    )
    guard = HandoffGuard(sc, SafetyAssessor(), RTHRouter(), RelayManagementConfig(), snap, None)
    chain = RelayChain(
        chain_id="c1",
        task_id="t1",
        surveyor_id="D",
        relay_ids=["I"],
        station_positions=[(105.0, 500.0)],
        created_tick=0,
        created_time=0.0,
    )
    plan, reason = guard.choose_with_reason(chain, 0, ())
    assert plan is None
    assert reason == "invalid_config_or_stale_net"

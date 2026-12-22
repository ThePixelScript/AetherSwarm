"""Deterministic Phase 6G regressions for return congestion, lane serialization, and tangent keyholes."""
from __future__ import annotations

from itertools import combinations
import math
from pathlib import Path
from types import MappingProxyType

import pytest

from ares_swarm.core.commands import StartRTHCommand, StepPhysicsCommand
from ares_swarm.core.enums import Role, RTHState, SortieState
from ares_swarm.core.models import StateSnapshot, UAVState
from ares_swarm.safety.rth_router import RTHRouter
from ares_swarm.safety.separation import min_continuous_separation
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


def _swept_step_min(runner: MissionRunner, prev: StateSnapshot, step) -> tuple[float | None, float | None]:
    starts = {k: u.position_xy for k, u in prev.uavs.items()}
    ends = dict(starts)
    for c in step.applied_commands:
        if isinstance(c, StepPhysicsCommand):
            ends[c.uav_id] = c.new_position_xy
    delta = {k: (ends[k][0] - starts[k][0], ends[k][1] - starts[k][1]) for k in starts}
    flying = {k for k, rec in runner.safety_assessor.report.uav_flight_records.items() if rec.is_airborne}
    flying.update(e.entity_id for e in step.events if e.event_type.name == "UAV_LANDED")
    moving, air = [], []
    for a, b in combinations(starts, 2):
        v = min_continuous_separation(starts[a], delta[a], starts[b], delta[b], 1.0)
        if any(delta[a]) or any(delta[b]):
            moving.append(v)
        if a in flying and b in flying:
            air.append(v)
    return min(moving, default=None), min(air, default=None)


def test_rth_router_tangent_keyhole_aligns_y_before_pad_glide():
    """s20140 geometry: uav_10 at (-72.73, 560.13) between parked (-75,540) and (-75,580) aligns y=560 first."""
    router = RTHRouter(gcs_position=(-75.0, 500.0), corridor_bounds_y=(360.0, 640.0))
    for uid, y in (("uav_9", 540.0), ("uav_10", 560.0), ("uav_11", 580.0)):
        router.register_uav_lane(uid, y)
    u9 = UAVState(id="uav_9", position_xy=(-75.0, 540.0), rth_state=RTHState.COMPLETE, sortie_state=SortieState.READY, active=True)
    u10 = UAVState(id="uav_10", position_xy=(-72.73, 560.13), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    u11 = UAVState(id="uav_11", position_xy=(-75.0, 580.0), rth_state=RTHState.COMPLETE, sortie_state=SortieState.READY, active=True)
    router._pad_locked.add("uav_10")

    tgt = router.get_rth_target(u10, _snap({"uav_9": u9, "uav_10": u10, "uav_11": u11}))
    assert tgt == (-72.73, 560.0)

    u10_aligned = UAVState(id="uav_10", position_xy=(-72.73, 560.0), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    tgt2 = router.get_rth_target(u10_aligned, _snap({"uav_9": u9, "uav_10": u10_aligned, "uav_11": u11}))
    assert tgt2 == (-75.0, 560.0)


def test_rth_router_subnanometer_tangent_keyhole_breaks_zeno():
    """s20120 uav_6 geometry: 1e-9 m Y offset between parked pads aligns exact lane_y first."""
    router = RTHRouter(gcs_position=(-75.0, 500.0), corridor_bounds_y=(400.0, 600.0))
    for uid, y in (("uav_5", 490.0), ("uav_6", 510.0), ("uav_7", 530.0)):
        router.register_uav_lane(uid, y)
    u5 = UAVState(id="uav_5", position_xy=(-75.0, 490.0), rth_state=RTHState.NONE, sortie_state=SortieState.ACTIVE, active=True)
    u6 = UAVState(id="uav_6", position_xy=(-74.99979923636607, 509.99999999899234), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    u7 = UAVState(id="uav_7", position_xy=(-75.0, 530.0), rth_state=RTHState.NONE, sortie_state=SortieState.ACTIVE, active=True)
    router._pad_locked.add("uav_6")
    assert router.get_rth_target(u6, _snap({"uav_5": u5, "uav_6": u6, "uav_7": u7})) == (
        -74.99979923636607,
        510.0,
    )


def test_rth_router_portal_bypass_avoids_stationary_blockers():
    """s10072 uav_6 geometry: bypass stationary uav_8/uav_3 at (0, 480) using a clear [440, 560] portal."""
    router = RTHRouter(gcs_position=(-75.0, 500.0), corridor_bounds_y=(360.0, 640.0))
    router.register_uav_lane("uav_6", 480.0)
    u6 = UAVState(id="uav_6", position_xy=(20.9, 469.8), rth_state=RTHState.ACTIVE, sortie_state=SortieState.RTH, active=True)
    u8 = UAVState(id="uav_8", position_xy=(0.7, 473.4), rth_state=RTHState.NONE, sortie_state=SortieState.ACTIVE, active=True)
    u3 = UAVState(id="uav_3", position_xy=(9.8, 491.5), rth_state=RTHState.NONE, sortie_state=SortieState.ACTIVE, active=True)
    tgt = router.get_rth_target(u6, _snap({"uav_6": u6, "uav_8": u8, "uav_3": u3}))
    assert tgt[0] == 0.0
    assert 440.0 <= tgt[1] <= 560.0
    assert math.dist(tgt, u8.position_xy) >= 20.5
    assert math.dist(tgt, u3.position_xy) >= 20.5


def test_rth_router_complete_tolerance_prevents_micrometer_zeno():
    """s20030 uav_2 geometry: 1-3 um residual at pad triggers CompleteRTHCommand cleanly."""
    router = RTHRouter(gcs_position=(-75.0, 500.0), corridor_bounds_y=(400.0, 600.0))
    router.register_uav_lane("uav_2", 450.0)
    u2 = UAVState(
        id="uav_2",
        position_xy=(-74.999997, 450.0),
        target_position=(-75.0, 450.0),
        rth_state=RTHState.ACTIVE,
        sortie_state=SortieState.LANDING,
        active=True,
    )
    cmds, _ = router.step(_snap({"uav_2": u2}))
    assert any(c.__class__.__name__ == "CompleteRTHCommand" and c.uav_id == "uav_2" for c in cmds)


def test_rth_router_direct_pad_when_unobstructed_avoids_parked_x45_blocker():
    """s20050 geometry: uav_4 at (-62, 462) lands straight on (-75, 470) instead of flying east into uav_3 at (-45, 472.8)."""
    router = RTHRouter(gcs_position=(-75.0, 500.0), corridor_bounds_y=(400.0, 600.0))
    for uid, y in (("uav_2", 430.0), ("uav_3", 450.0), ("uav_4", 470.0), ("uav_5", 490.0)):
        router.register_uav_lane(uid, y)
    u2 = UAVState(id="uav_2", position_xy=(-75.0, 430.0), rth_state=RTHState.COMPLETE, sortie_state=SortieState.RECHARGING, active=True)
    u3 = UAVState(id="uav_3", position_xy=(-45.0, 472.8), target_position=(-45.0, 472.8), rth_state=RTHState.NONE, sortie_state=SortieState.READY, active=True)
    u4 = UAVState(id="uav_4", position_xy=(-62.0, 462.25), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    u5 = UAVState(id="uav_5", position_xy=(-75.0, 490.0), rth_state=RTHState.COMPLETE, sortie_state=SortieState.RECHARGING, active=True)

    tgt = router.get_rth_target(u4, _snap({"uav_2": u2, "uav_3": u3, "uav_4": u4, "uav_5": u5}))
    assert tgt == (-75.0, 470.0)


def test_rth_router_serializes_crossing_pair_without_pulling_aligned_uav_off_pad():
    """s20300/s20120: conflicting misaligned pair yields one owner; aligned near-pad UAV never yields."""
    router = RTHRouter(gcs_position=(-75.0, 500.0), corridor_bounds_y=(360.0, 640.0))
    for uid, y in (("uav_3", 420.0), ("uav_5", 460.0), ("uav_6", 510.0)):
        router.register_uav_lane(uid, y)
    u3 = UAVState(id="uav_3", position_xy=(-50.8, 452.3), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    u5 = UAVState(id="uav_5", position_xy=(-53.8, 431.3), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    yielding = router._compute_yielding_uavs(_snap({"uav_3": u3, "uav_5": u5}))
    # Westmost uav_5 owns landing; uav_3 yields east to clear the column.
    assert yielding == {"uav_3"}

    # An already aligned UAV near its pad (-74, 510) must never yield to a crossing peer at (-50, 510).
    u6 = UAVState(id="uav_6", position_xy=(-74.0, 510.0), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    u_cross = UAVState(id="uav_9", position_xy=(-50.0, 510.0), rth_state=RTHState.ACTIVE, sortie_state=SortieState.LANDING, active=True)
    router.register_uav_lane("uav_9", 570.0)
    yielding2 = router._compute_yielding_uavs(_snap({"uav_6": u6, "uav_9": u_cross}))
    assert "uav_6" not in yielding2


def test_adversarial_portal_crowd_no_spare_returns_safely_within_budget():
    """Six returning UAVs packed around (0, 500) with swapped lanes land cleanly with swept >= 20m."""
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
    positions = [
        (5.0, 550.0), (5.0, 525.0), (5.0, 500.0),
        (5.0, 475.0), (5.0, 450.0), (30.0, 500.0),
    ]
    uavs = tuple(
        {
            "id": f"uav_{i + 1}",
            "position": list(positions[i]),
            "role": "IDLE",
            "battery_capacity": 4200.0,
            "battery_energy": 4200.0,
        }
        for i in range(6)
    )
    scenario = ScenarioConfig(
        name="adversarial_portal_crowd_rth",
        seed=11,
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
    runner.state_store.apply([StartRTHCommand(0, f"uav_{i + 1}") for i in range(6)])
    min_all = min_air = float("inf")
    for _ in range(200):
        prev = runner.state_store.snapshot()
        step = runner.step()
        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            min_all = min(min_all, m_all)
        if m_air is not None:
            min_air = min(min_air, m_air)
    final = runner.state_store.snapshot()
    assert min_all >= 20.0 - 1e-9
    assert min_air >= 20.0 - 1e-9
    assert runner.safety_assessor.report.separation_violations_count == 0
    assert runner.safety_assessor.report.geofence_violations_count == 0
    assert runner.safety_assessor.report.flight_duration_violations_count == 0
    assert all(u.rth_state == RTHState.COMPLETE for u in final.uavs.values())


@pytest.mark.parametrize(
    ("spatial", "fleet", "vis", "seed", "split"),
    [
        ("full_arena", 10, "known", 20120, "inspected_holdout"),
        ("corner_biased", 10, "known", 10201, "eval"),
        ("full_arena", 13, "known", 20140, "inspected_holdout"),
        ("near_gcs", 10, "hidden", 20050, "inspected_holdout"),
    ],
)
def test_representative_overrun_scenarios_clear_zero_violations(spatial, fleet, vis, seed, split):
    """Saved 6E overrun scenarios across both corridors complete with 0 geo/sep/endurance violations."""
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
    import benchmark_generalization as bg

    built = bg.build_scenario(spatial, fleet, vis, seed, split)
    runner = MissionRunner(built["scenario_dict"])
    min_all = min_air = float("inf")
    for _ in range(runner.scenario.max_ticks):
        prev = runner.state_store.snapshot()
        step = runner.step()
        m_all, m_air = _swept_step_min(runner, prev, step)
        if m_all is not None:
            min_all = min(min_all, m_all)
        if m_air is not None:
            min_air = min(min_air, m_air)
    rep = runner.safety_assessor.report
    assert min_all >= 20.0 - 1e-9
    assert min_air >= 20.0 - 1e-9
    assert rep.geofence_violations_count == 0
    assert rep.separation_violations_count == 0
    assert rep.flight_duration_violations_count == 0

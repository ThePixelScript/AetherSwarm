"""Phase 6H regressions for handoff continuity, bridge-safe idle recycling, and s10071 endurance."""
from __future__ import annotations

from itertools import combinations
from pathlib import Path
from runpy import run_path
import sys
from types import MappingProxyType

from ares_swarm.communication.analysis import BaselineCommunicationAnalyzer
from ares_swarm.communication.config import CommunicationConfig
from ares_swarm.core.commands import StepPhysicsCommand
from ares_swarm.core.enums import Role, RTHState, SortieState
from ares_swarm.core.models import StateSnapshot, UAVState
from ares_swarm.safety.safety_assessor import UAVFlightRecord
from ares_swarm.safety.separation import min_continuous_separation
from ares_swarm.simulation.runner import MissionRunner, _find_bridge_uav_ids

_AUDIT = run_path(str(Path(__file__).resolve().parents[2] / "scripts" / "audit_relay_handoff.py"))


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


def test_warm_handoff_continuous_connectivity_through_return():
    """Full MissionRunner warm case: dispatch 1124, swap 1128, zero outages on D through landing."""
    runner = _AUDIT["control_runner"]()
    rows = {r["t"]: r for r in _AUDIT["experiment"]("warm", runner)}
    assert rows[1124]["chains"]["audit"]["pending"][0]["replacement_id"] == "P"
    assert [(t, r["swaps"]) for t, r in rows.items() if r["swaps"]] == [(1128, [("I", "P")])]
    assert rows[1165]["rth"]["I"] == "COMPLETE"
    assert rows[1165]["progress_s"] > rows[1127]["progress_s"]
    # Post-handoff bridge P holds (0, 500) until D enters direct GCS range (zero 1182-1194 outage).
    offline_d = [
        t for t, r in rows.items()
        if "D" not in r["connected"] and r["sortie"]["D"] not in ("LANDED", "RECHARGING")
    ]
    assert offline_d == []
    assert rows[1173]["rth"]["P"] == "NONE"
    assert any(r["rth"]["P"] == "ACTIVE" for t, r in rows.items() if t >= 1190)
    assert min(r["swept_m"] for r in rows.values() if r["swept_m"] is not None) >= 20.0 - 1e-9
    assert not rows[1799]["violations"]


def test_find_bridge_uav_ids_sole_vs_redundant_and_direct():
    """Bridge check flags sole articulation relays only, never redundant or direct-GCS topologies."""
    analyzer = BaselineCommunicationAnalyzer(CommunicationConfig(max_range=100.0))

    # Sole bridge: GCS(-75,500) - P(0,500) - D(85,500)
    uavs_sole = {
        "P": UAVState(id="P", position_xy=(0.0, 500.0), role=Role.IDLE, active=True),
        "D": UAVState(id="D", position_xy=(85.0, 500.0), role=Role.SURVEYOR, active=True),
    }
    snap_sole = StateSnapshot(1, 1.0, 1, MappingProxyType(uavs_sole), MappingProxyType({}), (-75.0, 500.0))
    recs_sole = {k: UAVFlightRecord(uav_id=k, is_airborne=True) for k in uavs_sole}
    assert _find_bridge_uav_ids(snap_sole, analyzer.analyze(snap_sole), recs_sole) == {"P"}

    # Redundant parallel bridge: add P2(0,520) also reaching GCS and D -> neither is a sole bridge.
    uavs_red = {
        **uavs_sole,
        "P2": UAVState(id="P2", position_xy=(0.0, 520.0), role=Role.IDLE, active=True),
    }
    snap_red = StateSnapshot(2, 2.0, 2, MappingProxyType(uavs_red), MappingProxyType({}), (-75.0, 500.0))
    recs_red = {k: UAVFlightRecord(uav_id=k, is_airborne=True) for k in uavs_red}
    assert _find_bridge_uav_ids(snap_red, analyzer.analyze(snap_red), recs_red) == set()

    # Peer already within direct GCS range: P is not a bridge.
    uavs_dir = {
        "P": UAVState(id="P", position_xy=(0.0, 500.0), role=Role.IDLE, active=True),
        "D": UAVState(id="D", position_xy=(10.0, 500.0), role=Role.SURVEYOR, active=True),
    }
    snap_dir = StateSnapshot(3, 3.0, 3, MappingProxyType(uavs_dir), MappingProxyType({}), (-75.0, 500.0))
    recs_dir = {k: UAVFlightRecord(uav_id=k, is_airborne=True) for k in uavs_dir}
    assert _find_bridge_uav_ids(snap_dir, analyzer.analyze(snap_dir), recs_dir) == set()


def test_s10071_zero_endurance_and_continuous_swept_separation():
    """Widened-corridor s10071 now finishes <=1200s with zero geo/sep/endurance violations."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
    import benchmark_generalization as bg

    built = bg.build_scenario("near_gcs", 13, "hidden", 10071, "eval")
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
    assert rep.max_observed_sortie_duration_s <= 1200.0

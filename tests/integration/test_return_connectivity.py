"""Phase 6D regressions: return connectivity, grounded lifecycle, and failure accounting."""
from __future__ import annotations

from math import dist
from pathlib import Path
from types import MappingProxyType

import pytest

from ares_swarm.autonomy.relay_manager import DynamicRelayManager
from ares_swarm.communication.analysis import BaselineCommunicationAnalyzer
from ares_swarm.communication.config import CommunicationConfig
from ares_swarm.core.commands import (
    AssignRelayRoleCommand,
    AssignTaskCommand,
    CompleteRechargeCommand,
    CompleteRTHCommand,
    ReleaseRelayRoleCommand,
    ReleaseTaskCommand,
    StartRechargeCommand,
    StartRTHCommand,
    StepPhysicsCommand,
)
from ares_swarm.core.enums import FailureState, Role, RTHState, SortieState
from ares_swarm.core.models import StateSnapshot, TaskState, UAVState
from ares_swarm.core.state_store import StateStore
from ares_swarm.safety.airspace import ChallengeAirspace, FlightPhase
from ares_swarm.safety.safety_assessor import SafetyAssessor, UAVFlightRecord
from ares_swarm.simulation.runner import MissionRunner


def _snap(uavs: dict[str, UAVState], tasks: dict[str, TaskState] | None = None, tick: int = 0, sim_time: float = 0.0) -> StateSnapshot:
    return StateSnapshot(
        simulation_tick=tick,
        simulation_time=sim_time,
        state_version=tick + 1,
        uavs=MappingProxyType(uavs),
        tasks=MappingProxyType(tasks or {}),
        gcs_position=(-75.0, 500.0),
    )


def test_return_support_releases_immediately_on_mandatory_rth():
    """Return support must never delay a holding relay's own mandatory RTH."""
    rm = DynamicRelayManager()
    u_relay = UAVState(
        id="u_r1",
        position_xy=(15.0, 500.0),
        role=Role.RELAY,
        active=True,
        rth_state=RTHState.ACTIVE,
        sortie_state=SortieState.RTH,
    )
    u_ret = UAVState(
        id="u_ret",
        position_xy=(180.0, 500.0),
        role=Role.IDLE,
        active=True,
        rth_state=RTHState.ACTIVE,
        sortie_state=SortieState.RTH,
    )
    snap = _snap({"u_r1": u_relay, "u_ret": u_ret}, tick=5, sim_time=5.0)
    net = BaselineCommunicationAnalyzer(CommunicationConfig(max_range=100.0)).analyze(snap)
    rm.return_support["u_r1"] = "u_ret"
    rm._return_support_peers["u_r1"] = {"u_ret"}

    cmds = rm.step(snapshot=snap, network_analysis=net)
    assert "u_r1" not in rm.return_support
    assert "u_r1" not in rm._return_support_peers
    # Safety RTH already owns the route and role release; manager emits no override/duplicate.
    assert not cmds


def test_return_support_yields_to_safety_assessor_battery_rth():
    """Low-battery holding relay gets mandatory RTH from SafetyAssessor and exits return_support."""
    airspace = ChallengeAirspace()
    assessor = SafetyAssessor(gcs_position=(-75.0, 500.0), airspace=airspace)
    rm = DynamicRelayManager()
    analyzer = BaselineCommunicationAnalyzer(CommunicationConfig(max_range=100.0))

    u_relay = UAVState(
        id="u_r1",
        position_xy=(15.0, 500.0),
        role=Role.RELAY,
        active=True,
        battery_energy=50.0,
        battery_capacity=7560.0,
        rth_state=RTHState.NONE,
        sortie_state=SortieState.ACTIVE,
    )
    u_ret = UAVState(
        id="u_ret",
        position_xy=(180.0, 500.0),
        role=Role.IDLE,
        active=True,
        battery_energy=5000.0,
        battery_capacity=7560.0,
        rth_state=RTHState.ACTIVE,
        sortie_state=SortieState.RTH,
    )
    snap0 = _snap({"u_r1": u_relay, "u_ret": u_ret}, tick=5, sim_time=5.0)
    store = StateStore(snap0)
    assessor.assess_snapshot(snap0, analyzer.analyze(snap0))
    rm.return_support["u_r1"] = "u_ret"
    rm._return_support_peers["u_r1"] = {"u_ret"}

    rth_cmds = assessor.evaluate_rth_triggers(store.snapshot(), enable_battery_rth=True)
    assert any(isinstance(c, StartRTHCommand) and c.uav_id == "u_r1" for c in rth_cmds)
    assert not store.apply(rth_cmds).rejected_commands

    snap1 = store.snapshot()
    rm.step(snapshot=snap1, network_analysis=analyzer.analyze(snap1))
    assert "u_r1" not in rm.return_support
    assert snap1.uavs["u_r1"].rth_state == RTHState.ACTIVE


def test_return_support_covers_withdrawing_peer_until_direct_gcs_link():
    """Connected airborne relay stays until withdrawing peer enters direct GCS range."""
    rm = DynamicRelayManager()
    analyzer = BaselineCommunicationAnalyzer(CommunicationConfig(max_range=100.0))

    u_relay = UAVState(
        id="u_r1",
        position_xy=(15.0, 500.0),
        role=Role.RELAY,
        active=True,
        rth_state=RTHState.NONE,
        sortie_state=SortieState.ACTIVE,
    )
    # 160m from GCS (needs relay), 85m from u_r1 (connected via relay)
    u_far = UAVState(
        id="u_far",
        position_xy=(85.0, 500.0),
        role=Role.IDLE,
        active=True,
        rth_state=RTHState.ACTIVE,
        sortie_state=SortieState.RTH,
    )
    snap1 = _snap({"u_r1": u_relay, "u_far": u_far}, tick=1, sim_time=1.0)
    rm.return_support["u_r1"] = "u_far"
    rm._return_support_peers["u_r1"] = {"u_far"}
    cmds1 = rm.step(snapshot=snap1, network_analysis=analyzer.analyze(snap1))
    assert "u_r1" in rm.return_support
    assert not cmds1

    # Once u_far is inside direct GCS range (95m), relay releases and starts RTH.
    u_near = UAVState(
        id="u_far",
        position_xy=(20.0, 500.0),
        role=Role.IDLE,
        active=True,
        rth_state=RTHState.ACTIVE,
        sortie_state=SortieState.RTH,
    )
    snap2 = _snap({"u_r1": u_relay, "u_far": u_near}, tick=2, sim_time=2.0)
    cmds2 = rm.step(snapshot=snap2, network_analysis=analyzer.analyze(snap2))
    assert "u_r1" not in rm.return_support
    assert any(isinstance(c, ReleaseRelayRoleCommand) and c.uav_id == "u_r1" for c in cmds2)
    assert any(isinstance(c, StartRTHCommand) and c.uav_id == "u_r1" for c in cmds2)


def test_grounded_release_restores_ready_but_departed_stays_active():
    """Never-departed UAVs released on their pad return to READY; departed ones stay ACTIVE."""
    u1 = UAVState(id="u1", position_xy=(-75.0, 570.0), sortie_state=SortieState.READY)
    u2 = UAVState(id="u2", position_xy=(-75.0, 550.0), sortie_state=SortieState.READY)
    task = TaskState(id="t1", position_xy=(100.0, 550.0), priority=1)
    store = StateStore(_snap({"u1": u1, "u2": u2}, {"t1": task}, tick=0, sim_time=0.0))

    # Relay assigned then released without moving -> READY
    assert not store.apply([AssignRelayRoleCommand(0, "u1", (-75.0, 570.0), "u2")]).rejected_commands
    assert store.snapshot().uavs["u1"].sortie_state == SortieState.ACTIVE
    assert not store.apply([ReleaseRelayRoleCommand(0, "u1", Role.IDLE)]).rejected_commands
    assert store.snapshot().uavs["u1"].sortie_state == SortieState.READY

    # Task assigned then released without moving -> READY
    assert not store.apply([AssignTaskCommand(0, "u2", "t1")]).rejected_commands
    assert store.snapshot().uavs["u2"].sortie_state == SortieState.ACTIVE
    assert not store.apply([ReleaseTaskCommand(0, "u2", "t1", "abort")]).rejected_commands
    assert store.snapshot().uavs["u2"].sortie_state == SortieState.READY
    assert store.snapshot().uavs["u2"].role == Role.IDLE

    # Moving via StepPhysicsCommand clears the grounded pad marker -> stays ACTIVE on release
    assert not store.apply([AssignRelayRoleCommand(0, "u1", (20.0, 570.0), "u2")]).rejected_commands
    assert not store.apply([StepPhysicsCommand(0, "u1", (-70.0, 570.0), (5.0, 0.0), 3.5)]).rejected_commands
    assert not store.apply([ReleaseRelayRoleCommand(0, "u1", Role.IDLE)]).rejected_commands
    assert store.snapshot().uavs["u1"].sortie_state == SortieState.ACTIVE

    # After RTH -> recharge -> READY, pad-only release restores READY again
    assert not store.apply([StartRTHCommand(0, "u1")]).rejected_commands
    assert not store.apply([StepPhysicsCommand(0, "u1", (-75.0, 570.0), (0.0, 0.0), 1.0)]).rejected_commands
    assert not store.apply([CompleteRTHCommand(0, "u1")]).rejected_commands
    assert not store.apply([StartRechargeCommand(0, "u1", 10.0)]).rejected_commands
    assert not store.apply([CompleteRechargeCommand(0, "u1")]).rejected_commands
    assert not store.apply([AssignRelayRoleCommand(0, "u1", (-75.0, 570.0), "u2")]).rejected_commands
    assert not store.apply([ReleaseRelayRoleCommand(0, "u1", Role.IDLE)]).rejected_commands
    assert store.snapshot().uavs["u1"].sortie_state == SortieState.READY


def test_failed_airframe_phase_and_accounting_preserve_real_violations():
    """In-flight failure inside arena is not a landing; real exits/landings still violate."""
    airspace = ChallengeAirspace()
    assessor = SafetyAssessor(gcs_position=(-75.0, 500.0), airspace=airspace)

    # Failed inside authorized arena: FAILED phase, sortie clock stopped, no fake landing or sortie completion.
    u_fail = UAVState(
        id="u_fail",
        position_xy=(105.0, 500.0),
        active=False,
        failure_state=FailureState.FAILED,
        rth_state=RTHState.NONE,
        sortie_state=SortieState.ACTIVE,
    )
    assessor.report.uav_flight_records["u_fail"] = UAVFlightRecord(
        uav_id="u_fail", is_airborne=True, takeoff_time=0.0
    )
    assert airspace.determine_flight_phase(u_fail) == FlightPhase.FAILED
    v_fail = assessor.assess_snapshot(_snap({"u_fail": u_fail}, tick=10, sim_time=10.0))
    assert not v_fail
    rec = assessor.report.uav_flight_records["u_fail"]
    assert rec.is_airborne is False
    assert rec.landing_time is None
    assert rec.landing_position is None
    assert rec.sorties_completed == 0

    # Failed outside authorized airspace union MUST still produce GEOFENCE.
    u_out = UAVState(
        id="u_out",
        position_xy=(1500.0, 500.0),
        active=False,
        failure_state=FailureState.FAILED,
        rth_state=RTHState.NONE,
        sortie_state=SortieState.ACTIVE,
    )
    v_out = assessor.assess_snapshot(_snap({"u_out": u_out}, tick=11, sim_time=11.0))
    assert [v.violation_type for v in v_out] == ["GEOFENCE"]

    # Actual landing (RTHState.COMPLETE) outside staging MUST still produce GEOFENCE and LANDING_LOCATION,
    # even if the airframe is marked FAILED.
    u_land = UAVState(
        id="u_land",
        position_xy=(500.0, 500.0),
        active=False,
        failure_state=FailureState.FAILED,
        rth_state=RTHState.COMPLETE,
        sortie_state=SortieState.LANDED,
    )
    assessor.report.uav_flight_records["u_land"] = UAVFlightRecord(
        uav_id="u_land", is_airborne=True, takeoff_time=0.0
    )
    assert airspace.determine_flight_phase(u_land) == FlightPhase.LANDED
    v_land = assessor.assess_snapshot(_snap({"u_land": u_land}, tick=12, sim_time=12.0))
    assert {v.violation_type for v in v_land} == {"GEOFENCE", "LANDING_LOCATION"}

    # Non-failed inactive UAV outside staging MUST still raise GEOFENCE and LANDING_LOCATION.
    u_inact = UAVState(
        id="u_inact",
        position_xy=(400.0, 500.0),
        active=False,
        failure_state=FailureState.NORMAL,
        rth_state=RTHState.NONE,
        sortie_state=SortieState.ACTIVE,
    )
    assessor.report.uav_flight_records["u_inact"] = UAVFlightRecord(
        uav_id="u_inact", is_airborne=True, takeoff_time=0.0
    )
    assert airspace.determine_flight_phase(u_inact) == FlightPhase.LANDED
    v_inact = assessor.assess_snapshot(_snap({"u_inact": u_inact}, tick=13, sim_time=13.0))
    assert {v.violation_type for v in v_inact} == {"GEOFENCE", "LANDING_LOCATION"}


def test_seed_2026_return_connectivity_and_no_grounded_active_uav():
    """Unchanged seed-2026 2700-tick run keeps all airborne UAVs connected through return."""
    scenario = Path(__file__).resolve().parents[2] / "scenarios" / "random_seed_2026.yaml"
    runner = MissionRunner(scenario)
    outages = []
    u5_held = False
    for _ in range(runner.scenario.max_ticks):
        step = runner.step()
        snap = step.snapshot
        eligible = {
            k for k, rec in runner.safety_assessor.report.uav_flight_records.items()
            if rec.is_airborne and snap.uavs[k].active
        }
        missing = eligible.difference(step.network_analysis.connected_uav_ids)
        if missing:
            outages.append((step.tick, sorted(missing)))
        if step.tick == 2181:
            assert "uav_5" in runner.relay_manager.return_support
            assert dist(snap.uavs["uav_5"].position_xy, (17.4, 502.97)) < 1e-2
            u5_held = True
        if step.tick == 2218:
            assert "uav_5" not in runner.relay_manager.return_support
            assert snap.uavs["uav_5"].rth_state == RTHState.ACTIVE
    assert u5_held
    assert not outages
    assert not runner.safety_assessor.report.violations
    # Verify no zero-distance pad-only landing occurred for never-departed uav_1 at t=2619.
    saw_air = {uid: False for uid in runner.initial_snapshot.uavs}
    pad_only = []
    for step in runner.history:
        for uid, rec in runner.safety_assessor.report.uav_flight_records.items():
            if step.snapshot.uavs[uid].position_xy != runner.initial_snapshot.uavs[uid].position_xy:
                saw_air[uid] = True
        for ev in step.events:
            if ev.event_type.name == "UAV_RECHARGED":
                saw_air[ev.entity_id] = False
            elif ev.event_type.name == "UAV_LANDED" and not saw_air[ev.entity_id]:
                pad_only.append((step.tick, ev.entity_id))
    assert not pad_only
    final = runner.state_store.snapshot()
    for uid, uav in final.uavs.items():
        rec = runner.safety_assessor.report.uav_flight_records[uid]
        assert not rec.is_airborne
        assert runner.airspace.is_in_staging_area(uav.position_xy)
        assert uav.sortie_state in (SortieState.READY, SortieState.RECHARGING, SortieState.LANDED)


def test_pad_bound_replan_skips_zero_distance_rth():
    """COMMUNICATION_REPLAN releases a never-departed pad surveyor without RTH/recharge."""
    from ares_swarm.autonomy.connectivity_planner import ConnectivityAwarePlanner
    from ares_swarm.autonomy.relay_manager import ChainStatus, RelayChain
    from ares_swarm.core.enums import TaskStatus

    rm = DynamicRelayManager()
    planner = ConnectivityAwarePlanner(relay_manager=rm)
    u_surv = UAVState(
        id="uav_1",
        position_xy=(-75.0, 430.0),
        velocity_xy=(0.0, 0.0),
        role=Role.SURVEYOR,
        assigned_task_id="poi_10",
        sortie_state=SortieState.ACTIVE,
        active=True,
    )
    u_rel = UAVState(
        id="uav_2",
        position_xy=(100.0, 500.0),
        role=Role.RELAY,
        rth_state=RTHState.ACTIVE,
        sortie_state=SortieState.RTH,
        active=True,
    )
    task = TaskState(id="poi_10", position_xy=(400.0, 500.0), priority=1, status=TaskStatus.ASSIGNED, assigned_uav_id="uav_1")
    snap = _snap({"uav_1": u_surv, "uav_2": u_rel}, {"poi_10": task}, tick=10, sim_time=10.0)
    chain = RelayChain("c1", "poi_10", "uav_1", ["uav_2"], [(100.0, 500.0)], 0, 0.0, status=ChainStatus.DEGRADED)
    rm.register_chain(chain)
    records = {"uav_1": UAVFlightRecord(uav_id="uav_1", is_airborne=False)}

    cmds = planner.monitor_active_tasks(snap, flight_records=records)
    assert any(isinstance(c, ReleaseTaskCommand) and c.uav_id == "uav_1" for c in cmds)
    assert not any(isinstance(c, StartRTHCommand) and c.uav_id == "uav_1" for c in cmds)

    # Same degraded chain when surveyor IS airborne must still issue StartRTHCommand.
    rm.register_chain(RelayChain("c1", "poi_10", "uav_1", ["uav_2"], [(100.0, 500.0)], 0, 0.0, status=ChainStatus.DEGRADED))
    records_air = {"uav_1": UAVFlightRecord(uav_id="uav_1", is_airborne=True)}
    cmds_air = planner.monitor_active_tasks(snap, flight_records=records_air)
    assert any(isinstance(c, StartRTHCommand) and c.uav_id == "uav_1" for c in cmds_air)

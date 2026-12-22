"""Phase 6B regressions using the original Phase 6A flights and Gamma."""
from dataclasses import replace
from math import dist
from pathlib import Path
from runpy import run_path

import pytest

from ares_swarm.autonomy.handoff import HandoffGuard
from ares_swarm.autonomy.relay_manager import RelayManagementConfig
from ares_swarm.communication.scenario import CommunicationCondition
from ares_swarm.core.commands import FailUAVCommand
from ares_swarm.core.enums import FailureState
from ares_swarm.core.models import UAVState

audit = run_path(str(Path(__file__).resolve().parents[2] / "scripts" / "audit_relay_handoff.py"))
EPS = 1e-6


def test_warm_swap_verified_before_release_and_safe_through_landing():
    runner = audit["control_runner"]()
    rows = {r["t"]: r for r in audit["experiment"]("warm", runner)}
    assert rows[1123]["chains"]["audit"]["state"] == "ACTIVE"
    assert rows[1124]["remaining_s"]["I"] == 76 and rows[1124]["battery"]["I"] > 6000
    for t in range(1124, 1128):
        r = rows[t]
        assert r["chains"]["audit"]["pending"][0]["replacement_id"] == "P"
        assert r["rth"]["I"] == "NONE" and r["station_m"]["I"] == 0
        assert r["station_m"]["P"] >= 21 and not r["swaps"]
    before = rows[1127]
    assert before["gcs_upstream_m"] == before["links_m"]["UI"] == before["links_m"]["ID"] == 90
    assert before["xy"]["P"] == (105, 521)
    assert max(before["links_m"]["UP"], before["links_m"]["PD"]) <= 95
    assert ["P", "U"] in before["active_links"] and ["D", "P"] in before["active_links"]
    assert [(t, r["swaps"]) for t, r in rows.items() if r["swaps"]] == [(1128, [("I", "P")])]
    assert rows[1128]["chains"]["audit"]["relays"] == ["U", "P"]
    assert [e[0] for e in rows[1128]["events"] if e[1] == "I"] == [
        "RELAY_HANDOFF", "RELAY_RELEASED", "RTH_TRIGGERED"]
    assert rows[1164]["rth"]["I"] == "ACTIVE"
    assert rows[1164]["xy"]["I"][1] == 500  # Aligned with the lane before touchdown.
    assert 0 < dist(rows[1164]["xy"]["I"], (-75, 500)) <= 5
    assert rows[1165]["rth"]["I"] == "COMPLETE"
    assert rows[1165]["xy"]["I"] == (-75, 500)
    assert ("UAV_LANDED", "I") in [e[:2] for e in rows[1165]["events"]]
    assert rows[1165]["progress_s"] > before["progress_s"]
    for t in range(1124, 1166):
        r = rows[t]
        assert r["swept_m"] >= 20 and "D" in r["connected"]
        assert r["physics_peak_mps"] <= 5 + EPS
        for k in "IUDP":
            assert dist(r["xy"][k], rows[t - 1]["xy"][k]) <= 5 + EPS
        assert all(runner.airspace.is_in_authorized_union(p) for p in r["xy"].values())
        assert not r["rejections"]
    assert not rows[1799]["violations"]


def test_pad_cannot_arrive_before_safety_rth():
    rows = {r["t"]: r for r in audit["experiment"]("pad")}
    assert rows[1124]["station_m"]["P"] > 180
    assert rows[1139]["rth"]["I"] == "NONE"
    assert rows[1140]["rth"]["I"] == "ACTIVE" and "audit" not in rows[1140]["chains"]
    # U holds return support until its own mandatory RTH trigger at 1159
    # (exact lane-route distance hypot(15,20)+75=100m -> 20s + 20s margin + 12s stagger = 52s remaining,
    # vs legacy 90m -> 18s -> 50s at 1161);
    # I bypasses U cleanly and lands at 1177 (3s faster than 6F) while preserving separation and D stays connected.
    assert rows[1158]["rth"]["U"] == "NONE" and rows[1159]["rth"]["U"] == "ACTIVE"
    assert rows[1176]["rth"]["I"] == "ACTIVE" and rows[1177]["rth"]["I"] == "COMPLETE"
    assert all("D" in rows[t]["connected"] for t in range(1140, 1178))
    assert min(rows[t]["swept_m"] for t in range(1140, 1178) if rows[t]["swept_m"]) >= 20
    assert not any(r["swaps"] or r["chains"].get("audit", {}).get("pending") for r in rows.values())
    assert not any(r["rejections"] for r in rows.values())
    assert not rows[1799]["violations"]


def test_failed_relay_dispatch_is_not_recovery():
    rows = {r["t"]: r for r in audit["experiment"]("failure")}
    assert "D" in rows[1109]["connected"] and "D" not in rows[1110]["connected"]
    assert any(name == "COMMUNICATION_REPLAN" for name, _, _ in rows[1110]["events"])
    assert "audit" not in rows[1110]["chains"]
    assert not any(r["recoveries"] or r["swaps"] for r in rows.values())
    # Emergency connectivity while returning is distinct from task recovery.
    assert [r["t"] for r in rows.values() if "D" not in r["connected"]
            and r["rth"]["D"] == "ACTIVE"] == list(range(1110, 1126))
    assert ["D", "U"] in rows[1126]["active_links"]
    assert ["U", "gcs"] in rows[1126]["active_links"]
    assert ["D", "gcs"] in rows[1146]["active_links"]
    assert rows[1146]["rth"]["U"] == "NONE" and rows[1147]["rth"]["U"] == "ACTIVE"
    assert all(rows[1170]["rth"][k] == "COMPLETE" for k in "UD")
    assert min(rows[t]["swept_m"] for t in range(1110, 1165) if rows[t]["swept_m"]) >= 20


@pytest.mark.parametrize("fault", ["replacement", "link", "arrival_link"])
def test_approach_abort_keeps_incumbent(fault):
    runner = audit["control_runner"]()
    if fault != "replacement":
        start = 1128 if fault == "arrival_link" else 1126
        outage = CommunicationCondition("P", "D", start, 1200, outage=True)
        runner.comm_analyzer = replace(runner.comm_analyzer, scenario_conditions=(outage,))
    for r in audit["experiment"]("warm", runner):
        if r["t"] == 1125:
            assert r["chains"]["audit"]["state"] == "HANDOFF"
            if fault == "replacement":
                result = runner.state_store.apply([FailUAVCommand(1126, "P")])
                assert not result.rejected_commands
        if r["t"] == 1128:
            assert r["chains"]["audit"]["relays"] == ["U", "I"]
            assert not r["chains"]["audit"]["pending"]
            assert r["rth"]["I"] == "NONE" and "D" in r["connected"]
            if fault != "replacement":
                assert ["D", "P"] not in r["active_links"]
        assert not r["swaps"] and not r["recoveries"]
        if r["t"] == 1140:
            assert r["rth"]["I"] == "ACTIVE"
            break


@pytest.fixture(scope="module")
def ready():
    runner = audit["control_runner"]()
    for row in audit["experiment"]("warm", runner):
        if row["t"] == 1123:
            break
    snap = runner.state_store.snapshot()
    guard = HandoffGuard(runner.scenario, runner.safety_assessor, runner.rth_router,
                         runner.relay_manager.config, snap, runner.comm_analyzer.analyze(snap))
    return guard, runner.relay_manager.chains["audit"], runner.comm_analyzer


def test_margin_and_geofence(ready):
    guard, chain, _ = ready
    assert guard.choose(chain, 1, ()) == ("P", (105, 521))
    assert replace(guard, config=RelayManagementConfig(handoff_clearance_m=3)).choose(
        chain, 1, ()) == ("P", (105, 523))
    assert replace(guard, config=RelayManagementConfig(handoff_rf_margin_m=9)).choose(chain, 1, ()) is None
    assert replace(guard, net=None).choose(chain, 1, ()) is None
    with pytest.raises(ValueError):
        RelayManagementConfig(handoff_clearance_m=-1)
    space = replace(guard.safety.airspace, arena_bounds_y=(528, 1000))
    assert not replace(guard, safety=type(guard.safety)(airspace=space))._clear(
        guard.snapshot.uavs["P"], (105, 521), 21)


@pytest.mark.parametrize("case", ["impossible", "blocked", "no_spare", "incumbent", "spare", "stale"])
def test_infeasible_admission(ready, case):
    guard, chain, analyzer = ready
    uavs = dict(guard.snapshot.uavs)
    if case == "impossible":
        uavs["U"] = replace(uavs["U"], position_xy=(6, 500))
        uavs["D"] = replace(uavs["D"], position_xy=(204, 500))
    elif case == "blocked":
        # A failed aircraft remains an obstacle. Both endpoints clear it, the approach does not.
        uavs["P"] = replace(uavs["P"], position_xy=(105, 580))
        uavs["X"] = UAVState("X", position_xy=(105, 550), active=False, failure_state=FailureState.FAILED)
    elif case == "no_spare":
        del uavs["P"]
    elif case in ("incumbent", "spare"):
        uid = "I" if case == "incumbent" else "P"
        uavs[uid] = replace(uavs[uid], battery_energy=100)
    snap = replace(guard.snapshot, uavs=uavs, state_version=guard.snapshot.state_version + 1)
    net = guard.net if case == "stale" else analyzer.analyze(snap)
    assert replace(guard, snapshot=snap, net=net).choose(chain, 1, ()) is None


def test_egress_declined_when_pad_approach_is_obstructed():
    runner = audit["control_runner"]()
    for row in audit["experiment"]("warm", runner):
        if row["t"] == 1127:
            break
    snap = runner.state_store.snapshot()
    manager = runner.relay_manager
    chain = manager.chains["audit"]
    pending = chain.pending_handoffs[1]
    # Neither participant can be reassigned to support a second task in transit.
    assert manager.select_relay_candidate(
        snap, "D", (105, 521), exclude_uav_ids={"U"}
    ) is None
    guard = HandoffGuard(runner.scenario, runner.safety_assessor, runner.rth_router,
                         manager.config, snap, runner.comm_analyzer.analyze(snap))
    assert guard.choose(chain, 1, (), pending) == ("P", (105, 521))
    # The two links and spare position stay valid. Only the incumbent's return is obstructed.
    obstacle = UAVState("X", position_xy=(-60, 500), active=False, failure_state=FailureState.FAILED)
    blocked = replace(snap, uavs={**snap.uavs, "X": obstacle}, state_version=snap.state_version + 1)
    guard = replace(guard, snapshot=blocked, net=runner.comm_analyzer.analyze(blocked))
    assert guard.choose(chain, 1, (), pending) is None
    assert runner.state_store.snapshot() == snap


def test_seed_5001_ingress_and_redeployment():
    runner = audit["MissionRunner"](Path(__file__).resolve().parents[2] / "scenarios/random_seed_5001.yaml")
    crossed = recharged = relaunched = False
    for t in range(runner.scenario.max_ticks):
        step = runner.step()
        uavs = step.snapshot.uavs
        if t == 572:
            assert dist(uavs["uav_5"].position_xy, (0, 500)) < 20
            assert uavs["uav_1"].position_xy[0] < 0
        if 572 < t < 650 and uavs["uav_1"].position_xy[0] > 0:
            crossed = True
        if t == 750:
            assert crossed and step.snapshot.tasks["poi_04"].status.name == "COMPLETE"
        rec = runner.safety_assessor.report.uav_flight_records["uav_6"]
        if uavs["uav_6"].sortie_state.name == "READY" and rec.current_sortie_duration_s > 900:
            recharged = True
        if recharged:
            if rec.is_airborne:
                assert rec.current_sortie_duration_s < 1
                relaunched = True
                break
            assert uavs["uav_6"].rth_state.name == "NONE"
    assert recharged and relaunched
    assert not runner.safety_assessor.report.violations


def test_symmetric_endpoint_grid_matches_bound():
    results = list(audit["geometry"]())
    assert len(results) == 10
    for result in results:
        assert (result["max_safe_offset"] is not None) == (result["spacing"] <= result["s_max"])

"""Phase 6K development pilot, standby-connectivity attribution, and hidden-POI termination tests."""
from __future__ import annotations

from pathlib import Path
from runpy import run_path

from ares_swarm.core.enums import RTHState, SortieState, TaskStatus
from ares_swarm.safety.airspace import ChallengeAirspace
from ares_swarm.simulation.runner import MissionRunner

_PILOT = run_path(str(Path(__file__).resolve().parents[2] / "scripts" / "run_predictive_pilot.py"))


def _spec_by_id(sid: str) -> dict:
    return {s["id"]: s for s in _PILOT["build_pilot_specs"]()}[sid]


def test_pilot_specs_use_disjoint_development_seeds():
    specs = _PILOT["build_pilot_specs"]()
    seeds = [s["cfg"]["seed"] for s in specs]
    assert len(specs) == 20
    assert len(set(seeds)) == 20
    assert all(41000 <= s < 42000 for s in seeds)
    assert all(not (10000 <= s <= 20310) and not (30000 <= s <= 30310) for s in seeds)


def test_pilot_negative_control_and_planner_two_wave_gain():
    neg_rx = _PILOT["run_one"](_spec_by_id("neg_ctrl_short_s41001"), False)
    neg_pr = _PILOT["run_one"](_spec_by_id("neg_ctrl_short_s41001"), True)
    assert neg_rx["handoff_completions"] == neg_pr["handoff_completions"] == 0
    assert neg_rx["tasks_completed"] == neg_pr["tasks_completed"] == 1
    assert not neg_rx["violations_by_type"] and not neg_pr["violations_by_type"]

    seq_rx = _PILOT["run_one"](_spec_by_id("planner_seq_2wave_s41006"), False)
    seq_pr = _PILOT["run_one"](_spec_by_id("planner_seq_2wave_s41006"), True)
    assert seq_rx["tasks_completed"] == 1 and seq_pr["tasks_completed"] == 2
    assert seq_pr["total_progress_s"] > seq_rx["total_progress_s"]
    assert seq_pr["handoff_completions"] == 1
    assert seq_pr["max_sortie_s"] <= 1200.0
    assert not seq_rx["violations_by_type"] and not seq_pr["violations_by_type"]


def test_pilot_congestion_dual_swap_and_standby_only_attribution():
    cong_rx = _PILOT["run_one"](_spec_by_id("ctrl_congestion_returners_s41013"), False)
    cong_pr = _PILOT["run_one"](_spec_by_id("ctrl_congestion_returners_s41013"), True)
    assert cong_rx["handoff_completions"] == 0
    assert cong_pr["handoff_completions"] == 2
    assert cong_pr["total_progress_s"] > cong_rx["total_progress_s"]
    assert cong_pr["surveyor_outage_ticks"] == 0
    assert not cong_pr["violations_by_type"]

    shared = _PILOT["run_one"](_spec_by_id("pre_aged_shared_station_s41020"), True)
    assert shared["surveyor_outage_ticks"] == 0
    assert shared["all_airborne_outage_ticks"] == 246
    assert shared["all_airborne_eligible_ticks"] == 376
    assert shared["standby_only_outage_ticks"] == 246


def test_endpoint_midpoint_misses_concave_notch_that_exact_segment_catches():
    """Documents frozen-6J _clear_path sampling limitation vs exact is_segment_in_authorized_union."""
    space = ChallengeAirspace(corridor_bounds_y=(400.0, 600.0))
    p0, p1 = (-20.0, 590.0), (60.0, 650.0)
    mid = ((p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5)
    # Endpoint + midpoint all lie inside corridor U arena, while x=0 crossing is at y=605 > 600.
    assert space.is_in_authorized_union(p0)
    assert space.is_in_authorized_union(mid)
    assert space.is_in_authorized_union(p1)
    assert space.is_segment_in_authorized_union(p0, p1) is False


def test_public_horizon_task_avoids_premature_termination_without_hidden_leak():
    """A public horizon-hold task discovers emerging hidden POIs with zero oracle leak."""
    def _cfg(tasks: list[dict], *, auto_rth: bool = True) -> dict:
        return {
            "duration": 600, "dt": 1, "speed_limit": 5, "min_separation_m": 20,
            "communication": {"max_range": 100},
            "enable_auto_rth": auto_rth, "return_by_mission_end": True,
            "arena": {"bounds_x": [0, 1000], "bounds_y": [0, 1000]},
            "challenge_profile": {
                "enabled": True, "enforce_sortie_limit": True, "enforce_single_sortie": False,
                "max_sortie_duration_s": 1200, "enforce_separation": True, "enforce_geofence": True,
                "enable_relay_manager": True, "enable_connectivity_aware_planning": True,
                "airspace": {"enabled": True, "staging_pad_radius_m": 75, "corridor_bounds_y": [400, 600]},
            },
            "uavs": [
                {"id": "uav_1", "position": [-75.0, 500.0], "battery_capacity": 5000.0},
                {"id": "uav_2", "position": [-75.0, 520.0], "battery_capacity": 5000.0},
            ],
            "tasks": tasks,
            "hidden_pois": [{"id": "hidden_emerge", "position": [20.0, 500.0], "spawn_time": 300.0, "emergence_time": 300.0, "service_duration": 2.0}],
        }

    known = [{"id": "known_1", "position": [10.0, 500.0], "spawn_time": 0.0, "service_duration": 2.0}]
    r_a = MissionRunner(_cfg(known, auto_rth=True))
    for _ in range(600):
        st = r_a.step()
        assert "hidden_emerge" not in st.snapshot.tasks
    assert r_a.discovery_manager.total_discoveries == 0

    # Disabling enable_auto_rth also disables safety horizon RTH (coupled flag defect).
    r_b = MissionRunner(_cfg(known, auto_rth=False))
    for _ in range(600):
        r_b.step()
    assert r_b.state_store.snapshot().uavs["uav_1"].sortie_state == SortieState.ACTIVE
    assert r_b.state_store.snapshot().uavs["uav_1"].rth_state == RTHState.NONE

    # Public horizon-hold task keeps safety RTH active and discovers emerging POI with no leak.
    sentinel = known + [{"id": "public_horizon_hold", "position": [10.0, 520.0], "spawn_time": 0.0, "service_duration": 500.0}]
    r_c = MissionRunner(_cfg(sentinel, auto_rth=True))
    for _ in range(600):
        r_c.step()
    assert r_c.discovery_manager.total_discoveries == 1
    assert r_c.state_store.snapshot().tasks["hidden_emerge"].status == TaskStatus.COMPLETE
    assert r_c.safety_assessor.report.flight_duration_violations_count == 0

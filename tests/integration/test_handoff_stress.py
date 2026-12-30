"""Deterministic persistent-task and SYNTHETIC_PRE_AGED relay handoff stress tests."""
from __future__ import annotations

from pathlib import Path
from runpy import run_path

_STRESS = run_path(str(Path(__file__).resolve().parents[2] / "scripts" / "run_handoff_stress.py"))


def test_persistent_warm_exercises_handoff_completion_safely():
    row = _STRESS["run_persistent_case"]("warm")
    assert row["scenario_kind"] == "SYNTHETIC_PERSISTENT_TASK"
    assert row["handoff_eligible_events"] >= 1
    assert row["handoff_dispatches"] >= 1
    assert row["handoff_completions"] >= 1
    assert row["handoff_aborts"] == 0
    assert row["post_handoff_progress_s"] > 0.0
    assert row["surveyor_outage_ticks"] == 0
    assert row["e2e_outage_ticks"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_persistent_two_spare_executes_swap_and_documents_staging_recycle():
    row = _STRESS["run_persistent_case"]("two_spare")
    assert row["scenario_kind"] == "SYNTHETIC_PERSISTENT_TASK"
    assert row["handoff_dispatches"] >= 1
    assert row["handoff_completions"] >= 1
    assert row["handoff_aborts"] == 0
    assert row["post_handoff_progress_s"] > 0.0
    assert row["surveyor_outage_ticks"] == 0
    assert row["e2e_outage_ticks"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_persistent_planner_pad_spares_completes_without_fake_handoff():
    row = _STRESS["run_persistent_case"]("planner_pad_spares")
    assert row["scenario_kind"] == "SYNTHETIC_PERSISTENT_TASK"
    assert row["task_status"] == "COMPLETE"
    assert row["handoff_eligible_events"] >= 1
    assert row["handoff_rejections"] >= 1
    assert "insufficient_incumbent_reserve" in row["handoff_rejection_reasons"]
    assert row["handoff_dispatches"] == 0
    assert row["e2e_outage_ticks"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_persistent_pad_records_honest_rejections_safely():
    row = _STRESS["run_persistent_case"]("pad")
    assert row["scenario_kind"] == "SYNTHETIC_PERSISTENT_TASK"
    assert row["handoff_eligible_events"] >= 1
    assert row["handoff_rejections"] >= 1
    assert row["handoff_rejection_reasons"]
    assert row["handoff_dispatches"] == 0
    assert row["handoff_completions"] == 0
    assert row["surveyor_outage_ticks"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_persistent_no_spare_records_honest_rejections_safely():
    row = _STRESS["run_persistent_case"]("no_spare")
    assert row["scenario_kind"] == "SYNTHETIC_PERSISTENT_TASK"
    assert row["handoff_eligible_events"] >= 1
    assert row["handoff_rejections"] >= 1
    assert row["handoff_dispatches"] == 0
    assert row["handoff_completions"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_persistent_relay_failure_reports_loss_and_no_fake_recovery():
    row = _STRESS["run_persistent_case"]("relay_failure")
    assert row["scenario_kind"] == "SYNTHETIC_PERSISTENT_TASK"
    assert row["relay_losses"] >= 1
    assert row["chain_failures"] >= 1
    assert row["chain_recoveries"] == 0
    assert row["handoff_completions"] == 0
    assert row["surveyor_outage_ticks"] > 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_pre_aged_handoff_complete_counters_and_swept_sep():
    row = _STRESS["run_pre_aged_case"]("complete")
    assert row["scenario_kind"] == "SYNTHETIC_PRE_AGED"
    assert row["handoff_eligible_events"] >= 1
    assert row["handoff_dispatches"] == 1
    assert row["handoff_completions"] == 1
    assert row["handoff_aborts"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_pre_aged_handoff_abort_counters_and_swept_sep():
    row = _STRESS["run_pre_aged_case"]("abort")
    assert row["scenario_kind"] == "SYNTHETIC_PRE_AGED"
    assert row["handoff_eligible_events"] >= 1
    assert row["handoff_dispatches"] >= 1
    assert row["handoff_aborts"] >= 1
    assert "replacement_aborted" in row["handoff_abort_reasons"]
    assert row["handoff_completions"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]


def test_pre_aged_shared_station_rejection_reason():
    row = _STRESS["run_pre_aged_case"]("shared_station_reject")
    assert row["scenario_kind"] == "SYNTHETIC_PRE_AGED"
    assert row["handoff_eligible_events"] >= 1
    assert row["handoff_rejections"] >= 1
    assert "shared_station" in row["handoff_rejection_reasons"]
    assert row["handoff_dispatches"] == 0
    assert row["min_swept_all_m"] >= 20.0 - 1e-6
    assert row["min_swept_airborne_m"] >= 20.0 - 1e-6
    assert not row["violations_by_type"]

"""Phase 6A characterization. Revisit known-defect assertions when production changes."""
from math import dist
from pathlib import Path
from runpy import run_path

# pytest's console entry point puts src, but not necessarily the project root, on sys.path.
audit = run_path(str(Path(__file__).resolve().parents[2] / "scripts" / "audit_relay_handoff.py"))


def test_known_defect_swap_only_after_incumbent_rth():
    rows = {r["t"]: r for r in audit["experiment"]("warm")}
    assert rows[1123]["chains"]["audit"]["state"] == "ACTIVE"
    assert rows[1124]["remaining_s"]["I"] == 76
    assert rows[1124]["battery"]["I"] > 6000
    assert rows[1124]["chains"]["audit"]["pending"][0]["replacement_id"] == "P"
    witness = rows[1127]
    assert witness["gcs_upstream_m"] == witness["links_m"]["UI"] == witness["links_m"]["ID"] == 90
    assert max(witness["links_m"]["UP"], witness["links_m"]["PD"]) <= 95
    assert ["P", "U"] in witness["active_links"] and ["D", "P"] in witness["active_links"]
    assert any(name == "SEPARATION_INTERVENTION" and uid == "P" and data["partner_id"] == "I"
               for name, uid, data in witness["events"])

    for t in range(1124, 1146):
        row = rows[t]
        assert "D" in row["connected"]
        assert row["links_m"]["IP"] >= 20
        assert all(dist(row["xy"][k], rows[t - 1]["xy"][k]) <= 5 + 1e-6 for k in "IUDP")
        if t < 1140:
            assert row["rth"]["I"] == "NONE" and row["station_m"]["I"] == 0
            assert row["station_m"]["P"] >= 20
    assert rows[1140]["rth"]["I"] == "ACTIVE"
    assert rows[1144]["station_m"]["P"] <= 1
    assert [(t, r["swaps"]) for t, r in rows.items() if r["swaps"]] == [(1145, [("I", "P")])]
    assert rows[1145]["chains"]["audit"]["relays"] == ["U", "P"]
    assert rows[1145]["rth"]["I"] == "ACTIVE"
    assert not rows[1799]["violations"]


def test_known_defect_pad_dispatch_stalls_until_teardown():
    rows = {r["t"]: r for r in audit["experiment"]("pad")}
    assert rows[1124]["station_m"]["P"] > 100
    assert rows[1140]["rth"]["I"] == "ACTIVE"
    assert rows[1181]["station_m"]["P"] <= 1
    assert "P" not in rows[1181]["connected"]
    assert all(rows[t]["chains"]["audit"]["state"] == "HANDOFF" for t in range(1124, 1741))
    assert "audit" not in rows[1741]["chains"]
    assert not any(r["swaps"] for r in rows.values())
    assert not rows[1799]["violations"]


def test_known_defect_recovery_count_precedes_physical_recovery():
    rows = {r["t"]: r for r in audit["experiment"]("failure")}
    assert "D" in rows[1109]["connected"] and rows[1109]["recoveries"] == 0
    assert rows[1110]["recoveries"] == 1 and rows[1110]["station_m"]["P"] > 100
    assert all("D" not in rows[t]["connected"] for t in range(1110, 1120))
    assert any(name == "COMMUNICATION_REPLAN" for name, _, _ in rows[1119]["events"])
    assert "audit" not in rows[1119]["chains"]
    assert min(r["station_m"]["P"] for r in rows.values()) >= 20


def test_symmetric_endpoint_grid_matches_bound():
    results = list(audit["geometry"]())
    assert len(results) == 10
    for result in results:
        assert (result["max_safe_offset"] is not None) == (result["spacing"] <= result["s_max"])

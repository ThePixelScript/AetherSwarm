# AetherSwarm 2.0 generalization benchmark | Phase 6E

Source branch `research/aetherswarm-v2-return-connectivity` at
`9fc5123b2ec245be65d0002700ee90d87a568c51` (Phase 6D). Paired baseline:
`c663ec28c8c22ac1ec6fe472775f9a5ee0f88af0` (Phase 6C). New branch:
`research/aetherswarm-v2-generalization-benchmark`. No policy parameters were
tuned to test seeds. Raw JSONL traces and benchmark artifacts stay outside Git.

## Reproduction

```powershell
git archive --format=zip -o ../bench6e_6c.zip c663ec28c8c22ac1ec6fe472775f9a5ee0f88af0
git archive --format=zip -o ../bench6e_6d.zip 9fc5123b2ec245be65d0002700ee90d87a568c51
python -m zipfile -e ../bench6e_6c.zip ../bench6e_src6c
python -m zipfile -e ../bench6e_6d.zip ../bench6e_src6d
python scripts/benchmark_generalization.py `
  --tree-a ../bench6e_src6c --label-a 6C --sha-a c663ec28c8c22ac1ec6fe472775f9a5ee0f88af0 `
  --tree-b ../bench6e_src6d --label-b 6D --sha-b 9fc5123b2ec245be65d0002700ee90d87a568c51 `
  --output-dir ../bench6e_out --workers 10
```

Each run executes inside a fresh child Python process with `PYTHONPATH` pinned
to its frozen `src/` tree (CPython 3.12.14, 12 logical CPUs). `manifest.json`
stores exact seeds, generator parameters, scenario SHA-256 hashes, and
simplified geometric labels; `results.jsonl` and `summary.json` store per-run
and paired statistics.

## Experimental matrix

- **128 paired, fixed-seed, 2700-tick scenarios** (256 runs, `0` failed runs,
  `857.74 s` wall clock with 10 workers; cumulative CPU time `4030.83 s` 6C /
  `4018.10 s` 6D).
- **Spatial profiles (4):** `near_gcs` (`x=[5,320], y=[280,720], r<=350 m`),
  `full_arena` (`[5,995]^2, no radius cap`), `corner_biased` (4 corner boxes
  `[5,250]` / `[750,995]`), and `clustered` (2 seeded centers inside
  `[80,720]x[150,850]`, `r<=800 m` from GCS, cluster radius `90 m`).
- **Fleet sizes (4):** `N = 5, 8, 10, 13`. For `N = 13`, `corridor_bounds_y` is
  widened to `[360, 640]` (vs `[400, 600]` for `N <= 10`) so 13 UAVs spaced at
  `20 m` (`y in [380, 620]`) have distinct legal pads and RTH lanes.
- **Visibility profiles (2):** `known` (`10` known POIs, `0` hidden) and
  `hidden` (`5` known + `5..7` hidden/emerging POIs in `[0, 300] s`, matching
  `generate_scenario.py --final-profile`).
- **Splits:** `eval` (`96` scenarios, `3`/cell, seeds `10000..10312` disjoint
  from historical seeds) and reserved `holdout` (`32` scenarios, `1`/cell,
  seeds `20000..20310`).

### Geometric bounds (necessary only)

Assumptions: static straight/corridor chain, `comm_range=100 m`, planner
effective hop `95 m`, sensor FOV `40 m`, speed `5 m/s`, sortie limit `1200 s`,
ignoring separation detours, concurrent contention, handoffs, and recharge
scheduling. These bounds are **not** sufficient proofs of dynamic feasibility.

| Stratum | `n` | Tasks (6C → 6D) | Disconnected ticks | Scenarios w/ outage | Geofence | Endurance |
|---|---:|---|---|---|---|---|
| `all_pois_reachable_eff95_fov40` | 72 | 406 → 407 / 763 | 2835 → 2764 | 60 → 60 | 3028 → 3028 | 1903 → 1779 |
| `any_poi_exceeds_eff95_fov40` | 56 | 163 → 167 / 598 | 468 → 447 | 12 → 12 | 9811 → 10115 | 176 → 370 |
| `any_poi_exceeds_hard100_fov40` | 53 | 147 → 151 / 565 | 359 → 338 | 11 → 11 | 9811 → 10115 | 176 → 370 |
| `all_pois_exceed_hard100_fov40` | 1 | 0 → 0 / 11 | 0 → 0 | 0 → 0 | 0 → 0 | 0 → 0 |

## Paired results (6C vs 6D, `n=128`, 5000-resample 95% bootstrap CI)

| Metric | 6C median / mean `[p10, p90]` | 6D median / mean `[p10, p90]` | Mean `6D-6C` `[95% CI]` | `+ / = / -` |
|---|---:|---:|---:|---|
| `tasks_completed` | 4.0 / 4.445 `[0, 10]` | 4.0 / 4.484 `[0, 10]` | +0.039 `[-0.055, +0.148]` | 3 / 123 / 2 |
| `completion_ratio` | 0.400 / 0.419 `[0, 0.917]` | 0.400 / 0.423 `[0, 0.917]` | +0.003 `[-0.005, +0.014]` | 3 / 123 / 2 |
| `tasks_discovered` | 0.0 / 1.281 `[0, 5]` | 0.0 / 1.273 `[0, 5]` | -0.008 `[-0.023, 0.000]` | 0 / 127 / 1 |
| `reports_delivered` | 4.0 / 4.773 `[0, 10]` | 5.0 / 4.789 `[0, 10]` | +0.016 `[-0.047, +0.094]` | 2 / 123 / 3 |
| `reports_missed` | 0.0 / 0.016 `[0, 0]` | 0.0 / 0.023 `[0, 0]` | +0.008 `[0.000, +0.023]` | 1 / 127 / 0 |
| `connected_ratio` | 0.995 / 0.988 `[0.970, 1.0]` | 0.996 / 0.988 `[0.971, 1.0]` | +0.0004 `[-0.0003, +0.0012]` | 21 / 98 / 9 |
| `disconnected_ticks` | 9.5 / 25.805 `[0, 66.2]` | 8.5 / 25.086 `[0, 62.3]` | -0.719 `[-2.508, +0.742]` | 8 / 109 / 11 |
| `outage_uav_ticks` | 9.5 / 39.539 `[0, 125.8]` | 8.5 / 37.094 `[0, 123.3]` | -2.445 `[-7.273, +0.602]` | 8 / 109 / 11 |
| `longest_outage_s` | 6.5 / 17.664 `[0, 33.3]` | 6.0 / 16.945 `[0, 31.3]` | -0.719 `[-1.555, -0.125]` | 2 / 118 / 8 |
| `empty_ticks` | 412.5 / 840.594 `[88.4, 2073]` | 410.5 / 817.359 `[59.6, 2073]` | -23.234 `[-36.322, -11.211]` | 11 / 82 / 35 |
| `return_support_acts` | 0.0 / 0.0 `[0, 0]` | 0.0 / 0.289 `[0, 1]` | +0.289 `[+0.188, +0.399]` | 25 / 103 / 0 |
| `max_sortie_s` | 1163.5 / 955.5 `[338.4, 1203.8]` | 1167.0 / 958.2 `[338.4, 1203.8]` | +2.617 `[-0.602, +7.469]` | 17 / 103 / 8 |
| `pad_only_landings` | 1.0 / 5.531 `[0, 25]` | 1.0 / 5.523 `[0, 25]` | -0.008 `[-0.109, +0.078]` | 11 / 110 / 7 |

Totals across 128 scenarios:

- **Connected / eligible-airborne ticks:** `234701/238004` (`0.986122`) →
  `237767/240978` (`0.986675`); `72/128` scenarios had outages in both.
- **Tasks / detections / delivered / missed:** `569/1361`, `613/611/2` →
  `574/1361`, `616/613/3`; hidden discovered `164/401 → 163/401`.
- **Zero across all 256 runs:** failed runs (`0`), separation violations (`0`),
  swept `< 20.0 m` airborne or parked (`0`), battery exhaustions (`0`), landing
  violations (`0`), speed / physics-speed violations (`0`), handoff attempts
  (`0`), handoff swaps (`0`), relay losses (`0`), recoveries (`0`).
- **Non-zero defects:** geofence `12839 → 13143` (`14/128` scenarios in both),
  endurance `2079 → 2149` (`14/128` scenarios in both), all-grounded at tick
  2700 `122/128 → 124/128`, grounded-`ACTIVE` `35` scenarios (`56` UAVs) → `1`
  scenario (`5` UAVs, verified as a legitimate `FORMING` `chain_poi_02` in
  `clustered_N13_hidden_s10311_eval`), `pad_only_landings` `708 → 707`.
- **Eval vs holdout:** `longest_outage_s` improved `-0.469 s`
  `[-1.375, +0.021]` on `eval` (`n=96`) and `-1.469 s` `[-3.156, -0.156]` on
  `holdout` (`n=32`); `disconnected_ticks` CI spanned zero in both splits
  (`[-2.709, +0.958]` and `[-4.500, +2.001]`).

### Breakdown by profile, fleet size, and visibility

| Slice | `n` | Tasks (6C→6D) | Disc. ticks | Outage scens | Geofence | Endurance | Missed | `rs` acts |
|---|---:|---|---|---|---|---|---|---:|
| `near_gcs` | 32 | 261→259 / 340 | 1125→1131 | 25→25 | 0→0 | 1072→948 | 2→3 | 2 |
| `full_arena` | 32 | 98→97 / 338 | 616→590 | 16→16 | 3084→3084 | 944→910 | 0→0 | 9 |
| `corner_biased` | 32 | 53→57 / 343 | 420→424 | 11→11 | 8296→8600 | 0→228 | 0→0 | 15 |
| `clustered` | 32 | 157→161 / 340 | 1142→1066 | 20→20 | 1459→1459 | 63→63 | 0→0 | 11 |
| `N=5` | 32 | 145→145 / 340 | 77→75 | 7→7 | 3009→3007 | 0→0 | 0→0 | 10 |
| `N=8` | 32 | 165→165 / 338 | 570→513 | 15→15 | 1741→1741 | 103→322 | 0→0 | 19 |
| `N=10` | 32 | 154→162 / 343 | 1183→1155 | 18→18 | 6520→6826 | 195→170 | 1→1 | 8 |
| `N=13` | 32 | 105→102 / 340 | 1473→1468 | 32→32 | 1569→1569 | 1781→1657 | 1→2 | 0 |
| `known` | 64 | 275→276 / 640 | 1438→1364 | 36→36 | 7988→8213 | 1446→1528 | 1→2 | 26 |
| `hidden` | 64 | 294→298 / 721 | 1865→1847 | 36→36 | 4851→4930 | 633→621 | 1→1 | 11 |

## Key regressions, systemic defects, and trade-offs

1. **Corridor detour geofence bug (`14/128` scenarios):** `runner.py` calls
   `step_swarm(..., airspace=self.airspace)` without `flight_phases`, so
   `SeparationEnforcer.enforce_step` skips its `airspace.validate_position`
   guard (`corner_biased_N05_hidden_s20170_holdout`: `uav_5` detoured to
   `(-4.19, 601.20)` in `INGRESS`).
2. **Congestion-induced endurance overrun (`14/128` scenarios, max `1708 s`):**
   `SafetyAssessor.evaluate_rth_triggers` ignores separation/corridor queuing.
   In `corner_biased_N08_known_s10181_eval`, `return_support` coincided with an
   endurance regression `0 → 228` (`max_sortie_s: 1428 s`, `4/8` airborne at
   2700), while 4 other scenarios improved (`10060: 246→125`,
   `10120: 152→127`, `10111: 9→0`, `10072: 179→176`).
3. **Why `72/128` scenarios still had outages:**
   - Outer staging pads at `N=13` (`y=380, 620`) exceed `100 m` from GCS
     (`32/32` `N=13` scenarios had outages, e.g. `uav_12` at `(-70, 600)`).
   - Non-`return_support` `IDLE` and returning aircraft drift beyond `100 m`
     (e.g., `near_gcs_N10_known_s10041_eval`: `287`-tick outage on `uav_3`
     `IDLE` at `(82.0, 494.7)`; `clustered_N13_hidden_s10312_eval`: `289` ticks,
     `rs=0`).
   - Largest 6D connectivity regressions: `near_gcs_N08_hidden_s20030_holdout`
     (`34→60`, `rs=0`), `near_gcs_N13_known_s10060_eval` (`31→55`, `tasks 8→5`,
     `missed 1→2`, `rs=0`, `poi_09` detected while disconnected at `t=1224`),
     and `clustered_N10_hidden_s10290_eval` (`77→100`, `rs=74`). Largest
     improvement: `clustered_N08_known_s10261_eval` (`105→22`, gap `51→11`,
     `rs=151`).
4. **Zero-distance pad RTH/recharge fix (Phase 6E on top of 6D):** The paired
   benchmark exposed `708` (6C) / `707` (6D) `pad_only_landings`. On
   `COMMUNICATION_REPLAN`, `connectivity_planner.monitor_active_tasks` now
   skips `StartRTHCommand` for stationary, non-airborne pad surveyors inside
   staging bounds, and `StateStore` restores `Role.IDLE` + `SortieState.READY`
   on grounded `ReleaseTaskCommand`. Re-running seed `2026` eliminated
   `pad_only_landings` (`1 → 0`), keeping `2070/2070` connected airborne ticks,
   `0` violations, and `READY 3, RECHARGING 5` (`chain_failures: 2 → 3` as
   `uav_1` retried `poi_10` once instead of entering a spurious 300 s recharge).
   Controls (`warm`, `pad`, `failure`) and seeds `42` and `5001` were
   unchanged.

## Recommended next research step

Before predictive multi-hop optimization, fix the two safety-gate defects
exposed here (`flight_phases` geofence gating inside `SeparationEnforcer` and
congestion-aware RTH time budgeting in `SafetyAssessor`) and address `N=13`
outer-pad staging geometry, then evaluate proactive/predictive relay rotation
on this same 128-scenario manifest (which currently produces `0` handoff
attempts).

## Limitations

Results reflect the deterministic planar simulation model and the 128 synthetic
scenarios above (plus 3 historical scenarios and 3 controls); they do not
establish universal safety, universal connectivity, or algorithmic novelty.
Full per-run records and bootstrap statistics stay in the local `results.jsonl`
and `summary.json` artifacts outside Git.

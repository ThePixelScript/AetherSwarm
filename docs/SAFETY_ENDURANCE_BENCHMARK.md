# AetherSwarm 2.0 safety & endurance | Phase 6F

Source branch `research/aetherswarm-v2-generalization-benchmark` at
`68f0576987a54039c5863950e4fd5f4408098b99`. Paired benchmark baseline: frozen
Phase 6D `9fc5123b2ec245be65d0002700ee90d87a568c51` on the **exact** Phase 6E
manifest (SHA-256 `921f82bad67213a4`, `128` scenarios, `eval` `n=96` and
reserved `holdout` `n=32`). New branch:
`research/aetherswarm-v2-safety-endurance`. Raw JSONL traces and benchmark
outputs stay outside Git. No `1200 s` limit was raised and no violation was
suppressed or reclassified.

## Root causes reproduced

1. **Corridor-geofence escapes (`14/128` scenarios, `13,143` violations in 6D):**
   - `runner.py` called `step_swarm(..., airspace=self.airspace)` without
     `flight_phases`, so `SeparationEnforcer.enforce_step` skipped its
     `airspace.validate_position` guard.
   - Example (`corner_biased_N05_hidden_s20170_holdout`, tick `228`):
     `GeofenceEnforcer` produced a valid step `(-1.571, 598.406)` inside
     `corridor_y_max = 600.0`, then `SeparationEnforcer` rotated it away from
     `uav_4` to `(-4.191, 601.196)` outside the authorized union.
   - Secondary bug in `GeofenceEnforcer.compute_effective_movement`: checking
     `abs(dx) > 1e-9` / `abs(dy) > 1e-9` instead of outward-only signs truncated
     recovery moves heading back inside (e.g. `s10200` tick `311`: `y=602.844`
     moving south stopped at `y=601.621`).
   - On `seed 2026` and `seed 42`, `MISSION`-phase detours near `x=0` also
     stepped into `x < 0` silently because `determine_flight_phase` relabeled
     them as `INGRESS`.
2. **Endurance overruns (`14/128` scenarios, max `1708 s` in 6D):**
   - None of the reproduced major overruns came from a slightly short margin;
     they were **local geometric deadlocks** near `x = 0` and `x = -50`:
     - `full_arena_N13_known_s10142_eval` (frozen 6D, `1708 s`): `uav_3`
       (`lane=420`, `64 s` left) and `uav_5` (`lane=460`, `350 s` left) arrived
       vertically swapped around parked `uav_4` (`-75, 440`) and ping-ponged
       across `RTHRouter`'s `x = -50` threshold for `~560` ticks.
     - `corner_biased_N08_known_s10181_eval` (`1428 s`): `uav_2` (`462 s` left)
       held `625` ticks against stationary `RELAY` `uav_6` inside a 20 m ring
       created by `connectivity_planner` sending waiting relays/surveyors with
       `x >= -1` to `(0.0, 500.0)`.
     - `near_gcs_N13_known_s10060_eval` (`1465 s` on 6E): `uav_5` (`68 s` left)
       held `311` ticks against `uav_8` in the same `(0, 500)` pileup.
   - `SafetyAssessor.evaluate_rth_triggers` also estimated return distance via
     `(0.0, 500.0)` instead of the actual `RTHRouter` portal+lane route (e.g.
     underestimating by `8–18 s` for outer lanes) and did not emit explicit
     infeasibility records.

## Changes in Phase 6F

- `safety/airspace.py`: added analytic segment-boundary splitting
  (`is_segment_in_authorized_union`, `validate_segment`) with O(1) convex-zone
  fast paths, plus `distance_to_phase_zone` for monotonic recovery when starting
  outside.
- `safety/geofence.py`: fixed outward-only truncation signs (`dx > 1e-9`,
  `dx < -1e-9`, `dy > 1e-9`, `dy < -1e-9`).
- `safety/separation.py`, `core/simulator.py`, `simulation/runner.py`:
  - `runner.py` now passes `flight_phases`, `flight_records`, and
    `max_sortie_duration_s` to `step_swarm`, and `rth_lanes` to
    `evaluate_rth_triggers`.
  - `SeparationEnforcer` validates continuous segment airspace containment
    inside candidate evaluation (holding safely when no feasible move exists;
    preserving hold-in-place when `geofence_enforcer is None` and the nominal
    step exits directly).
  - Added urgent-RTH slack tie-breaking within tier 2 (`rem_sortie <= 180 s`)
    and sign-consistent extended escape arcs (`±120°..±165°`, `180°`) after
    `>= 2` stalled RTH ticks while preserving `>= 20 m` separation and segment
    airspace containment.
- `safety/rth_router.py`: unaligned RTH UAVs west of `gcs_x + 25.0` back out to
  `(gcs_x + 25.0, lane_y)` instead of sliding vertically at `x_curr` behind
  parked pads. (Tested but **not** retained: a `wait_x = -29` alignment queue
  created gridlock on `s10120` (`4877` violations), and holding indirectly
  connected waiting relays/surveyors in `connectivity_planner` stranded `uav_1`
  on `seed 2026` at ticks `589–649`.)
- `safety/safety_assessor.py`: `evaluate_rth_triggers` uses actual
  `RTHRouter` portal+lane route distance and logs explicit
  `infeasible_rth_events` (`SORTIE_UNOBSTRUCTED_INFEASIBLE`,
  `BATTERY_UNOBSTRUCTED_INFEASIBLE`, `ALIGNMENT_CAPACITY_PRESSURE`) without
  suppressing `FLIGHT_DURATION` violations.
- `scripts/benchmark_generalization.py`: records `infeasible_rth_events` and
  `infeasible_rth_by_reason` (manifest generation unchanged).
- Regressions: `tests/safety/test_phase6f_safety_endurance.py` (`9` tests) and
  updated legacy tick/ID assertions in `test_relay_handoff_baseline.py`
  (`pad`: `U` RTH `1161 -> 1159` from exact `100 m` lane route `20+20+12=52 s`,
  `I` landing `1183 -> 1180`) and `test_return_connectivity.py` (`seed 2026`: `uav_4`
  in `return_support` at `2177` after strict `MISSION` containment at `x >= 0`).

## Paired 128-scenario benchmark (frozen 6D vs 6F)

256/256 runs succeeded (`0` failed runs, `1074.69 s` wall clock on 10 workers;
CPU `4403.9 s` 6D / `5790.13 s` 6F, median `27.61 s` / `35.79 s`). Exact
manifest match: `921f82bad67213a4`. 5000-resample 95% bootstrap CIs on
`6F - 6D`.

| Metric | 6D median / mean | 6F median / mean | Mean `6F - 6D` `[95% CI]` | `+ / = / -` |
|---|---:|---:|---:|---|
| `tasks_completed` | 4.0 / 4.484 | 4.0 / 4.492 | +0.008 `[-0.180, +0.203]` | 19 / 92 / 17 |
| `reports_delivered` | 5.0 / 4.789 | 4.0 / 4.828 | +0.039 `[-0.133, +0.203]` | 21 / 90 / 17 |
| `reports_missed` | 0.0 / 0.023 | 0.0 / 0.008 | -0.016 `[-0.039, 0.000]` | 0 / 126 / 2 |
| `connected_ratio` | 0.996 / 0.988 | 0.999 / 0.991 | +0.003 `[-0.0004, +0.006]` | 50 / 55 / 23 |
| `disconnected_ticks` | 8.5 / 25.086 | 3.0 / 18.547 | -6.539 `[-14.962, +0.852]` | 19 / 69 / 40 |
| `longest_outage_s` | 6.0 / 16.945 | 3.0 / 11.867 | -5.078 `[-13.008, +1.352]` | 19 / 80 / 29 |
| `max_sortie_s` | 1167.0 / 958.2 | 1170.0 / 1018.3 | +60.180 `[+28.844, +96.651]` | 58 / 30 / 40 |
| `pad_only_landings` | 1.0 / 5.523 | 0.0 / 3.781 | -1.742 `[-3.008, -0.461]` | 4 / 50 / 74 |
| `chain_failures` | 2.0 / 2.781 | 2.0 / 4.109 | +1.328 `[+0.930, +1.750]` | 63 / 54 / 11 |

- **Totals (6D → 6F):**
  - `geofence_violations`: **`13143 → 0`** (`14/128 → 0/128` scenarios).
  - `separation_violations`, `battery_exhaustions`, `landing_violations`,
    `speed_violations`, `physics_speed_violations`, `takeoff_violations`,
    `relaunch_violations`, `swept < 20.0 m`: **all `0 → 0`** (global min swept
    `20.0 m`, max landing snap `0.0 m`, max physics speed `5.0 m/s`).
  - `grounded_active_uavs`: `5 → 0` (`1 → 0` scenarios); `scenarios_all_grounded`
    `124 → 119`.
  - `connected / air_ticks`: `237767/240978` (`0.986675`) → `254559/256933`
    (`0.990760`); `disconnected_ticks` `3211 → 2374` (`72 → 68` scenarios).
  - `tasks_completed`: `574 → 575 / 1361`; `detections / delivered / missed`:
    `616/613/3 → 619/618/1`; `pad_only_landings`: `707 → 484`.
  - **`endurance_violations`: `2149 → 3665` (`14/128 → 18/128` scenarios).**
    `infeasible_rth_events`: `5249` across the exact same `18/128` scenarios
    (`SORTIE_UNOBSTRUCTED_INFEASIBLE: 4129`,
    `ALIGNMENT_CAPACITY_PRESSURE: 1120`).
- **Splits (`eval` vs `holdout` kept separate):**
  - `eval` (`n=96`): tasks `430→431/1018`, disc `2788→1977`
    `[-20.063, +1.427]`, outage scens `57→53`, geo `7124→0`, end `1504→1512`,
    missed `3→1`, all-grounded `93→91`, `infeasible_rth=2273`.
  - `holdout` (`n=32`): tasks `144→144/343`, disc `423→397`
    `[-4.845, +3.156]`, outage scens `15→15`, geo `6019→0`, end `645→2153`,
    missed `0→0`, all-grounded `31→28`, `infeasible_rth=2976`.
- **By fleet size (6D → 6F):**
  - `N=5` (`n=32`): geo `3007→0`, **end `0→0`**, disc `75→223` (`7→5` scens), tasks `145→138/340`.
  - `N=8` (`n=32`): geo `1741→0`, end `322→180`, disc `513→468`, tasks `165→162/338`.
  - `N=10` (`n=32`): geo `6826→0`, end `170→1440`, disc `1155→676`, miss `1→0`, tasks `162→168/343`.
  - `N=13` (`n=32`): geo `1569→0`, end `1657→2045`, disc `1468→1007` (`32→32`), miss `2→1`, tasks `102→107/340`.

### Remaining endurance violations and trade-offs

While 6F reduced `s10142` (`718→10`, `1708→1210 s`), `s20070` (`384→31`),
`s20060` (`194→9`), `s10060` (`125→10`), `s10120` (`127→0`), and `s10181`
(`228→0`), strict `MISSION` containment shifted timing on other seeds and
left `18/128` endurance-violating scenarios:
- Worst 3 (`2162/3665` = `59%` of total violations):
  `clustered_N13_known_s20300_holdout` (`2→995`, `1719 s`, unserialized RTH
  lane-swap around `x = -50` behind parked `uav_4`),
  `full_arena_N10_known_s20120_holdout` (`15→594`, `1522 s`), and
  `corner_biased_N10_known_s10201_eval` (`0→573`, `1516 s`).
- Portal-cage deadlocks from 4–7 waiting `RELAY`/`IDLE` UAVs targeting
  `(0.0, 500.0)` persisted in e.g. `full_arena_N13_known_s20140_holdout`
  (`50→270`, `1470 s`) and `near_gcs_N13_hidden_s10072_eval` (`176→220`,
  `1348 s`).
- `7` scenarios ended only `9–33 s` past `1200 s` (`1209–1233 s`) under
  simultaneous returns.
- `pad_only_landings` dropped `707→484` via Phase 6E's replan fix; remaining
  events arise from `auto_rth` on `all_done` calling `StartRTHCommand` on
  grounded `READY` aircraft.

## N=13 staging audit (manifest unchanged)

| Layout | Corridor Y | `min_pair` | `max_d_gcs` | In 95 m / 100 m | In corridor | Max 1-col RTH lanes |
|---|---|---:|---:|---:|---:|---:|
| `orig_1col_400_600` | `[400, 600]` | 20.0 m | 120.0 m | 9 / 11 of 13 | 11/13 | 10 (duplicate clamps) |
| `widened_1col_360_640` | `[360, 640]` | 20.0 m | 120.0 m | 9 / 11 of 13 | 13/13 | 14 (0 duplicates) |
| `proposed_2col_rect_400_600` | `[400, 600]` | 20.0 m | **60.0 m** | **13 / 13** | **13/13** | 10 (requires LIFO) |

4-scenario comparison (`s10060`, `s20070`, `s10142`, `s10312`, Phase 6F):
- `orig_400_600`: `disc 0–20`, `geo 0`, `sep 0`, **`end 1601–2691`**, `max_s 2360–2639 s`, `grounded 8–10/13`.
- `widened_360_640`: `disc 36–46`, `geo 0`, `sep 0`, **`end 0–31`**, `max_s 1175–1231 s`, `grounded 11–13/13`.
- `proposed_2col_rect_400_600` (`7` at `x=-75, y=440..560` + `6` at `x=-55, y=450..550`) is verified geometrically only; executing it requires LIFO column-aware pad assignment in `RTHRouter` and `DepartureSequencer` (eastern column departs first, lands last) because `20 m` spacing does not permit `40 m` pass-through gaps between parked eastern UAVs.

## Controls & historical missions (Phase 6F)

- `warm`: `progress_s=164.0`, `swap=[1128]`, `landings_I=[1167, 1780]`, `D` offline `0`, swept `20.0` (airborne `20.005`), violations `{}`.
- `pad`: `progress_s=165.0`, `swap=[]`, `landings_I=[1180, 1780]`, `D` offline `0`, swept `20.0` (airborne `20.005`), violations `{}`.
- `failure`: `progress_s=4.0`, `swap=[]`, `D` offline `16` (`1110..1125`), swept `20.0` (airborne `20.005`), recoveries `0`, violations `{}`.
- `random_seed_42.yaml`: `2/10` (down from `6/10`), `2431/2441` (`gap=10` at ticks `1212–1221`), `0` violations, `max_s=1165 s` — diverged at tick `90` when `6F` kept `uav_4` inside `x >= 0` (`MISSION` phase) instead of `6E`'s `x = -1.01`.
- `random_seed_2026.yaml`: `4/10` (down from `5/10`), `2053/2053` (`gap=0`), `0` violations, `max_s=1162 s`, `READY 3, RECHARGING 5`.
- `random_seed_5001.yaml`: `2/10`, `2164/2164` (`gap=0`), `0` violations, `max_s=1168 s`, `RECHARGING 8`.

## Limitations & next step

Results cover the deterministic planar simulator, the 128 synthetic scenarios,
3 historical seeds, and 3 controls; they do **not** establish universal safety,
universal endurance compliance, universal connectivity, or algorithmic novelty.
Before predictive multi-hop relay rotation, resolve the two remaining structural
sources of endurance overruns: dispersed staging/holding slots (replacing the
single `(0.0, 500.0)` waiting target) and deadlock-free multi-UAV lane-swap /
LIFO staging coordination inside `RTHRouter` and `DepartureSequencer`.

## Phase 6F continuation addendum

### Trace-verified `x = gcs_x + 25.0` (`-50.0`) regressions

Per-tick trace inspection of four scenarios where Phase 6F increased endurance
violations over frozen Phase 6D confirms that `RTHRouter`'s `(-50.0, lane_y)`
alignment rule directly introduced congestion/orbiting regressions even as it
helped `s10142` and `s10120`:

- `near_gcs_N10_hidden_s20050_holdout` (`6D: 0 -> 6F: 254`, `max_s=1454 s`):
  `uav_4` (`[-62.0, 462.26]`, `lane=470.0`) targeted `(-50.0, 470.0)`, which
  lay inside the 20 m bubble of parked `IDLE`/`READY` `uav_3` (`[-45.0, 472.8]`,
  `taxi_x=-45.0`). `uav_4` logged `HOLD=0, TRUNCATE=0, DETOUR=301`, all against
  `uav_3`, even though its own pad `(-75.0, 470.0)` was unobstructed.
- `corner_biased_N10_known_s10201_eval` (`6D: 0 -> 6F: 573`, `max_s=1516 s`):
  `uav_7` (`[-51.38, 556.18] -> [-50.0, 530.0]`) and `uav_9`
  (`[-59.03, 537.54] -> [-50.0, 570.0]`) orbited each other along `x = -50.0`
  beside parked `uav_8` (`-75, 550`): `uav_7` logged `DETOUR=264, TRUNCATE=61`;
  `uav_9` logged `DETOUR=267, TRUNCATE=99`.
- `clustered_N13_known_s20300_holdout` (`6D: 2 -> 6F: 995`, `max_s=1719 s`):
  `uav_5` (`[-54.12, 437.85] -> [-50.0, 460.0]`) and `uav_3`
  (`[-58.99, 454.0] -> [-50.0, 420.0]`) orbited around `x = -50.0` (`uav_5`:
  `HOLD=2, DETOUR=668, TRUNCATE=135`; `uav_3`: `HOLD=1, DETOUR=539, TRUNCATE=38`).
- `full_arena_N10_known_s20120_holdout` (`6D: 15 -> 6F: 594`, `max_s=1522 s`):
  `uav_5` stalled `679` ticks against `uav_8` in the `(0, 500)` portal mouth
  (even extended `±120°..180°` escape arcs failed `cand_alpha >= 0.35`), followed
  by `x = -50.0` contention across `uav_4, uav_5, uav_6, uav_8, uav_9`.

### Empirical thresholds vs formal guarantees

All numeric heuristics added or used in Phase 6F are **empirical tuning
hypotheses**, not formal feasibility, deadlock-freedom, or endurance guarantees:

| Parameter / rule | Location | Role (heuristic, not guarantee) |
|---|---|---|
| `align_x = gcs_x + 25.0` (`-50.0`) | `safety/rth_router.py:101` | Helps behind-pad deadlocks on `s10142`/`s10120`, but conflicts with `taxi_x = -45.0` and induces orbital contention on `s20050`/`s10201`/`s20300` |
| `rem_sortie <= 180.0` s | `safety/separation.py:108` | Tier-2 urgent-RTH slack tie-break cutoff |
| `stall_ticks >= 2` | `safety/separation.py:341` | Trigger for extended escape arcs (`±120°..±165°`, `180°`) |
| `cand_alpha >= 0.35` | `safety/separation.py:364` | Minimum forward-step fraction for escape arcs |
| `actual_dist < 0.5` m | `safety/separation.py:412` | Stall-detection step threshold |
| `stagger_time = uav_idx * 4.0` s | `safety/safety_assessor.py:438` | Fixed per-index RTH stagger |
| `rank * 8.0` s | `safety/safety_assessor.py:459` | Warning threshold for `ALIGNMENT_CAPACITY_PRESSURE` |
| `max_portal_range_m = 96.0` m | `safety/safety_assessor.py:355` | Nominal portal-route assumption in assessor |

### Original vs widened corridor results (kept separate)

Totals from the same frozen 6E manifest (`D:\workspace\bench6f_out\results.jsonl`):

| Corridor config | Version | `n` | `conn / air_ticks` | `disc` (scens) | `tasks` | `det / del / miss` | `geo` | `sep` | `end` (scens, `max_s`) | `all_gnd` | `infeas_rth` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `orig_400_600` (`N=5,8,10`) | 6D | 96 | 156864/158607 | 1743 (40) | 472/1021 | 500/499/1 | 11574 | 0 | 492 (6, 1428 s) | 95 | 0 |
| `orig_400_600` (`N=5,8,10`) | 6F | 96 | 171824/173191 | 1367 (36) | 468/1021 | 493/493/0 | 0 | 0 | 1620 (6, 1522 s) | 92 | 2171 |
| `widened_360_640` (`N=13`) | 6D | 32 | 80903/82371 | 1468 (32) | 102/340 | 116/114/2 | 1569 | 0 | 1657 (8, 1708 s) | 29 | 0 |
| `widened_360_640` (`N=13`) | 6F | 32 | 82735/83742 | 1007 (32) | 107/340 | 126/125/1 | 0 | 0 | 2045 (12, 1719 s) | 27 | 3078 |

`orig_400_600` `infeasible_rth` breakdown: `SORTIE_UNOBSTRUCTED_INFEASIBLE: 1752`,
`ALIGNMENT_CAPACITY_PRESSURE: 419`. `widened_360_640`:
`SORTIE_UNOBSTRUCTED_INFEASIBLE: 2377`, `ALIGNMENT_CAPACITY_PRESSURE: 701`.
Global `min_swept_all_m = 20.0` m, `battery_exhaustions = 0`, `landing_violations = 0`,
`speed_violations = 0`, `physics_speed_violations = 0` in both slices.

### Split hygiene & policy-comparison protocol

- Legacy `holdout` (`seeds 20000..20310`, `n=32`) has been inspected during
  Phase 6E/6F diagnosis and is now treated as **`inspected_holdout`** (no longer
  blind).
- A new untouched **`final_test_reserved`** seed manifest (`seeds 30000..30310`,
  `32` scenarios, `1`/cell, metadata SHA-256
  `d098986c1f1c83608ac8679c3ed443fa05d350edefd480af354b5a0ad24575d4`) was
  generated via `benchmark_generalization.py --reserve-final-test` and stored
  outside Git (`D:\workspace\final_test_reserved_manifest.json`). None of
  those scenarios have been executed or inspected.
- **Core-vs-policy comparison rule:** historical comparisons (e.g., 6D vs 6F)
  use `--manifest` on the saved 6E manifest to document safety-core changes.
  Future handoff-policy comparisons must pass `--manifest` and run both
  policies on the **same corrected Phase 6F safety core** so safety changes and
  handoff-policy changes are never confounded. `benchmark_generalization.py`
  now emits `by_corridor` (`orig_400_600` vs `widened_360_640`) separately.

### Handoff lifecycle counters & synthetic stress results

Normal 128-scenario POIs use `service_duration: 2.0 s`, so zero handoffs
were **dispatched** (`handoff_attempts = 0` across all 128 runs in both 6D and
6F); however, a 2-scenario `--manifest` smoke replay (`s20170` + `s10060`,
`orig_400_600` + `widened_360_640` separated cleanly in `by_corridor`) with the
new counters immediately revealed `handoff_eligible_events = 13`, all rejected
with `chain_not_active: 13` (zero dispatches, zero aborts, exact deterministic
match on identical Phase 6F trees). Phase 6F adds explicit counters to
`DynamicRelayManager`, `MissionResult.to_dict()["relay_management"]`, and
`benchmark_generalization.py`: `handoff_eligible_events`, `handoff_rejections`,
`handoff_rejection_reasons`, `handoff_dispatches`, `handoff_completions`,
`handoff_aborts`, and `handoff_abort_reasons`, backed by
`HandoffGuard.choose_with_reason`.

Full `MissionRunner` stress results (`scripts/run_handoff_stress.py`,
continuous swept separation verified on every tick across all moving and
airborne pairs; all synthetic scenarios explicitly tagged):

| Scenario | Kind | `eligible` | `rejected` (reasons) | `disp` | `comp` | `abort` (reasons) | `min_swept_all / air` | Viols |
|---|---|---:|---|---:|---:|---|---:|---|
| `persistent_warm` | `SYNTHETIC_PERSISTENT_TASK` | 7 | 6 (`no_connected_idle_spare: 6`) | 1 | 1 | 0 | 20.0 / 20.005 m | `{}` |
| `persistent_pad` | `SYNTHETIC_PERSISTENT_TASK` | 16 | 16 (`insufficient_incumbent_reserve: 16`) | 0 | 0 | 0 | 20.0 / 20.005 m | `{}` |
| `pre_aged_complete` | `SYNTHETIC_PRE_AGED` (`t=158`) | 1 | 0 | 1 | 1 | 0 | 20.0 / 20.005 m | `{}` |
| `pre_aged_abort` | `SYNTHETIC_PRE_AGED` (`t=158`) | 14 | 13 (`no_connected_idle_spare: 13`) | 1 | 0 | 1 (`replacement_aborted: 1`) | 20.0 / 20.005 m | `{}` |
| `pre_aged_shared_station_reject` | `SYNTHETIC_PRE_AGED` (`t=158`) | 16 | 16 (`shared_station: 16`) | 0 | 0 | 0 | 20.0 / 20.005 m | `{}` |

Note: `pre_aged_*` runs explicitly set `I`'s sortie clock to `1124.0 s`
(`takeoff_time = t - 1124.0`) once all four UAVs are stationary on task/station.
They validate handoff accounting and safety mechanics only, not natural
endurance frequency. Safe return within `1200 s` remains **infeasible under the
current planar unserialized router** in `18/128` scenarios (`6/96` in
`orig_400_600`, `12/32` in `widened_360_640`); no threshold was relaxed.

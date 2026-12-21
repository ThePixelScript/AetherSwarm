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

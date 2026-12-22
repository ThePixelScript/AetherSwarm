# AetherSwarm 2.0 return congestion | Phase 6G

Source branch `research/aetherswarm-v2-safety-endurance` at
`f3b004fd4808fda4a085cfcabfee2f704c65f2f6`. Paired benchmark baseline: frozen
Phase 6D `9fc5123b2ec245be65d0002700ee90d87a568c51` on the **exact** saved
Phase 6E manifest (`D:\workspace\bench6e_out\manifest.json`, SHA-256
`921f82bad67213a44e815a2210e364f154fd1c7942f024a54a0f0165bf97d0bc`, `128`
scenarios, `eval` `n=96`, `inspected_holdout` `n=32`). New branch:
`research/aetherswarm-v2-return-congestion`. Raw JSONL traces and benchmark
outputs remain outside Git (`D:\workspace\bench6g_final_out`). Reserved
`final_test_reserved` seeds `30000..30310` were **not** executed or inspected.
No `1200 s` limit, `20 m` separation, speed, or geofence rule was relaxed, and
no violation was suppressed or reclassified.

## Reproduced root causes (from Phase 6F traces)

1. **`x = -50.0` target flipping & unserialized lane swaps** (`s20300` `1719 s`,
   `s20120` `1522 s`, `s10201` `1516 s`): crossing returning UAVs repeatedly
   flipped targets between `(-50.0, lane_y)` and `(-75.0, lane_y)` (`uav_5` and
   `uav_3` orbited `546 s` in `s20300`; `uav_7` and `uav_9` orbited `370+ s` in
   `s10201`; `uav_9` entered diagonally in front of `uav_6` in `s20120`).
2. **Stranded idle UAVs & `(0.0, 500.0)` portal-cage pileup** (`s20050`
   `1454 s`, `s20140` `1470 s`, `s10072` `1348 s`, `s10071` `1343 s`):
   `runner.py`'s `hypot(x, y - 500) < 15.0` recycle check only admits one UAV at
   a time under `20 m` separation, leaving idle UAVs ringed around `(0, 500)`
   or parked in the corridor (e.g., `s20050` `uav_3` at `(-45.0, 472.8)` with
   `1144 s` remaining), blocking returning aircraft.
3. **Stationary portal blockers** (`s10072` `uav_6` `1782 s` in intermediate
   ablation): `RTHRouter` aimed unconditionally at `(0.0, clamp(lane_y, 440, 560))`
   even when stationary non-RTH aircraft blocked the mouth while clear
   direct-GCS portals in `[440, 560]` were open.
4. **Tangent-pad keyhole & sub-millimeter bisection Zeno loops** (`s20140`
   `uav_10` at `(-72.73, 560.13)`, `s20120` `uav_6` at `(-74.999799, 509.999999999)`,
   `s20030` `uav_2` at `(-74.999997, 450.0)`): two adjacent parked pads at
   `lane_y ± 20 m` leave zero lateral slack at `(-75, lane_y)`; diagonal steps
   alternated `alpha=0.5` truncation and `180°` detours, or hovered `1–3 µm`
   outside `dist_to_pad <= 1e-9`.

## Changes in Phase 6G

- `src/ares_swarm/safety/rth_router.py`:
  - Added per-UAV pad-approach latch (`_pad_locked`), `_direct_pad_clear()`
    (exact `min_separation_m` segment check against stationary/non-RTH UAVs),
    and `_compute_yielding_uavs()` (deterministic single-owner serialization
    within `zone_x = align_x + 25.0`, `abs(dx) <= 30.0`, never pulling back
    pad-locked or aligned near-pad aircraft; yielding peers wait east at
    `max(x_curr, align_x + 25.0)`).
  - Added tangent-keyhole Y-alignment (`(x_curr, lane_y)` first when blocked
    inside `[-75, -50]` with `1e-12 < |y_curr - lane_y| <= 2.0`),
    `_select_portal_y()` (bypasses stationary/non-RTH blockers within the
    direct-GCS `[440, 560]` portal span), and `dist_to_pad <= 1e-4` (`0.1 mm`)
    landing completion to stop micrometer Zeno loops.
- `src/ares_swarm/simulation/runner.py`:
  - Widened multi-sortie idle recycle trigger from `hypot(x, y - 500) < 15.0`
    to `x <= 40.0 and 380.0 <= y <= 620.0`, keeping `(0.0, 500.0)` as the return
    target for freed chains so multi-hop peers stay within `100 m` until they
    reach the portal (reverting an intermediate `(0.0, stage_y)` split that
    raised `clustered_*` outages).
- Tests: added `tests/safety/test_phase6g_return_congestion.py` (`11` tests
  covering tangent keyholes, sub-nanometer Zeno, unobstructed direct pad,
  lane-swap serialization, portal bypass, micrometer landing completion,
  6-UAV portal crowd with swept `>= 20 m`, and `4` saved overrun scenarios)
  and updated improvement-shifted tick assertions in
  `test_relay_handoff_baseline.py` (`warm`: `1167 → 1165`, `pad`: `1180 → 1177`)
  and `test_return_connectivity.py` (`seed 2026`: `uav_6` in `return_support`
  at `t=2187`).

## Paired 128-scenario benchmark (6D vs 6F vs 6G)

`256/256` runs succeeded in `D:\workspace\bench6g_final_out` (`0` failed runs,
`899.09 s` wall clock on `10` workers; CPU `4325.06 s` 6D / `4174.28 s` 6G).
Exact Phase 6E manifest SHA-256 verified. Original and widened corridors are
reported separately:

| Corridor | Ver | `n` | `conn / air_ticks` | `disc` (scens) | `tasks` | `det/del/miss` | `geo` | `sep` | `end` (scens, `max_s`) | `all_gnd` | `infeas_rth` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `orig_400_600` (`N=5,8,10`) | 6D | 96 | 156864/158607 | 1743 (40) | 472/1021 | 500/499/1 | 11574 | 0 | 492 (6, 1428 s) | 95 | 0 |
| `orig_400_600` (`N=5,8,10`) | 6F | 96 | 171824/173191 | 1367 (36) | 468/1021 | 493/493/0 | 0 | 0 | 1620 (6, 1522 s) | 92 | 2171 |
| `orig_400_600` (`N=5,8,10`) | **6G** | 96 | 166984/168147 | **1163** (56) | **478/1021** | **504/504/0** | **0** | **0** | **0 (0, 1200.0 s)** | **95** | **8** |
| `widened_360_640` (`N=13`) | 6D | 32 | 80903/82371 | 1468 (32) | 102/340 | 116/114/2 | 1569 | 0 | 1657 (8, 1708 s) | 29 | 0 |
| `widened_360_640` (`N=13`) | 6F | 32 | 82735/83742 | 1007 (32) | 107/340 | 126/125/1 | 0 | 0 | 2045 (12, 1719 s) | 27 | 3078 |
| `widened_360_640` (`N=13`) | **6G** | 32 | 80950/82315 | 1365 (32) | **112/340** | 124/122/2 | **0** | **0** | **140 (1, 1285.0 s)** | **29** | **283** |

- **Totals (6D → 6G):** `geofence 13143 → 0`, `endurance 2149 → 140` (`3665` in
  6F, `-96.2%` vs 6F, `-93.5%` vs 6D), `infeasible_rth 5249 (6F) → 291`,
  `separation`, `battery`, `landing`, `speed`, `physics_speed`, `swept < 20.0 m`,
  `grounded_active_uavs`: all **`0`** (`min_swept_all_m = 20.0`,
  `min_swept_airborne_m = 20.0`). `tasks 574 → 590 / 1361`,
  `reports 613/3 → 626/2`, `disconnected_ticks 3211 → 2528` (`72 → 88` scens),
  `pad_only_landings 707 → 519`, `chain_failures 356 → 464`.
- **Paired `6G - 6D` (`n=128`, 95% bootstrap CIs):**
  - `tasks_completed`: `+0.125 [-0.180, +0.438]` (`+31/=71/-26`).
  - `connected_ratio`: `+0.003 [-0.0003, +0.0068]` (`+49/=30/-49`).
  - `disconnected_ticks`: `-5.336 [-14.110, +2.524]` (median `8.5 → 4.0`).
  - `longest_outage_s`: `-6.219 [-14.297, +0.406]` (median `6.0 → 3.0`).
  - `max_sortie_s`: `-19.148 [-65.227, +26.915]` (median `1167.0 → 1161.5`).
  - `chain_failures`: `+0.844 [+0.430, +1.250]` (`+62/=45/-21`).
- **Splits (`6G`):**
  - `eval` (`n=96`): `end=140`, `geo=0`, `tasks=435/1018`, `disc=1902 (62)`, `missed=2`, `all_gnd=94/96`, `infeas=291`.
  - `inspected_holdout` (`n=32`, legacy `20000..20310`): **`end=0`, `geo=0`, `infeas=0`, `missed=0`**, `tasks=155/343`, `disc=626 (26)`, `all_gnd=30/32`.
- **Non-grounded at horizon `t=2700` (`4/128`, all `end=0` and `max_s <= 1178 s`):**
  `s10061` (`11/13`, `LANDING: 2`), `s10142` (`12/13`, `LANDING: 1`), `s20210`
  (`9/10`, `LANDING: 1`), `s20230` (`12/13`, `RTH: 1, LANDED: 1`).
- **Remaining endurance violation (`1/128`):**
  `near_gcs_N13_hidden_s10071_eval` (`widened_360_640`, `end=140`, `max_s=1285.0 s`,
  `13/13` grounded, `disc=65`, `tasks=4`, `infeas={'SORTIE_UNOBSTRUCTED_INFEASIBLE': 196, 'ALIGNMENT_CAPACITY_PRESSURE': 78}`).
  `orig_400_600` had `8` `SORTIE_UNOBSTRUCTED_INFEASIBLE` warning events with `0`
  realized violations.
- **Handoff funnel (`6G`):** `296` eligible events (`228` `orig`, `68` `widened`),
  `296` rejected (`chain_not_active: 245`, `broken_chain_or_disconnected: 34`,
  `insufficient_incumbent_reserve: 14`, `incumbent_off_station_or_role: 3`),
  `0` dispatched, `0` completed, `0` aborted.

## Controls & historical missions (Phase 6G)

- `warm`: `progress_s=167.0`, `swap=[1128]`, `landings_I=[1165, 1781]`, `swept=20.0`, violations `{}` (trade-off: `D` offline `1182–1194` after `x <= 40.0` recycled `P` at `t=1173` onto lane `540`).
- `pad`: `progress_s=164.0`, `swap=[]`, `landings_I=[1177, 1781]`, `D` offline `0`, `swept=20.0`, violations `{}`.
- `failure`: `progress_s=4.0`, `swap=[]`, `D` offline `16` (`1110–1125`), `swept=20.0`, `recoveries=0`, violations `{}`.
- `random_seed_42.yaml`: `6/10` (up from `2/10` in 6F), `1859/1873` (`gap=8`), `max_s=630 s`, `8/8` grounded, violations `{}`.
- `random_seed_2026.yaml`: `4/10`, `2049/2049` (`gap=0`), `max_s=1173 s`, `8/8` grounded, violations `{}`.
- `random_seed_5001.yaml`: `2/10`, `2163/2163` (`gap=0`), `max_s=1170 s`, `8/8` grounded, violations `{}`.

## Trade-offs, assumptions & limitations

- More scenarios experienced short outages (`72 → 88`) and `chain_failures`
  increased (`356 → 464`), and `N=5` tasks dipped (`145 → 128`, `disc 75 → 97`)
  while `N=8` (`165 → 170`), `N=10` (`162 → 180`), and `N=13` (`102 → 112`)
  improved. Early `x <= 40.0` recycling also shifted `warm`'s `P` northward at
  `t=1173`, producing the `1182–1194` outage on `D`.
- All parameters (`zone_x = align_x + 25.0`, `abs(dx) <= 30.0`, `2.0 m` keyhole
  window, `1e-4 m` landing completion tolerance, `[440, 560]` portal bypass
  range, `x <= 40.0` recycle threshold) are empirical planar heuristics, not
  formal deadlock-freedom proofs. Results apply only to the deterministic planar
  simulator and tested manifest; no universal safety, endurance, connectivity,
  or novelty claims are made.
- `final_test_reserved` seeds `30000..30310` remain untouched for final
  evaluation after predictive/adaptive relay rotation work.

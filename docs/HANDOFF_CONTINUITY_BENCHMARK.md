# AetherSwarm 2.0 handoff continuity | Phase 6H

Source branch `research/aetherswarm-v2-return-congestion` at
`231880f74f30e5013a3acc10b8ed7a0dcca6bbc1`. Paired benchmark baseline: frozen
Phase 6G `231880f74f30e5013a3acc10b8ed7a0dcca6bbc1` exported at
`D:\workspace\bench6h_src6g` on the **exact** saved Phase 6E manifest
(`D:\workspace\bench6e_out\manifest.json`, SHA-256
`921f82bad67213a44e815a2210e364f154fd1c7942f024a54a0f0165bf97d0bc`, `128`
scenarios, `eval` `n=96`, `inspected_holdout` `n=32`). New branch:
`research/aetherswarm-v2-handoff-continuity`. Raw traces and benchmark outputs
remain outside Git (`D:\workspace\bench6h_out`). Reserved
`final_test_reserved` seeds `30000..30310`
(`D:\workspace\final_test_reserved_manifest.json`, SHA-256
`d098986c1f1c83608ac8679c3ed443fa05d350edefd480af354b5a0ad24575d4`) were
**not** executed or inspected. No `1200 s` limit, `20 m` separation, speed, or
geofence rule was relaxed, and no outage or violation was hidden or
reclassified.

## Reproduced root causes (from Phase 6G traces)

1. **`warm`-case post-handoff outage (`t=1182–1194`, `13` ticks) — safely
   feasible:** At `t=1158`, `audit` was `ACTIVE` with relays `['U', 'P']`
   (`U`: `rem_s=53.0 s`; `P`: `rem_s=992.0 s`, `181.22 m` from GCS). At
   `t=1159`, `U` hit mandatory RTH (`rem_s=52.0 s`), triggering
   `COMMUNICATION_REPLAN`, `StartRTHCommand(D)`, and chain teardown releasing
   `P` to `Role.IDLE` targeting `(0.0, 500.0)`. Because `P` lacked a direct GCS
   link (`d_gcs=176.24 m`), `return_support` did not adopt it. At `t=1173`,
   `P` crossed `x=36.36 -> 32.64 <= 40.0` with `rem_s=977.0 s` and
   `bat=7199.0`, so `MissionRunner`'s optional early staging recycler issued
   `StartRTHCommand(P)` and turned `P` north toward `(0.0, 540.0)`. That
   stretched `PD` from `99.84 m` (`t=1181`) to `100.54 m` (`t=1182`), dropping
   `D` until `D` entered direct GCS range (`96.24 m`) at `t=1195`.
2. **Widened-corridor `s10071` sortie overrun (`140` events, `max_s=1285.0 s`):**
   In `near_gcs_N13_hidden_s10071_eval`, `uav_10` (`RTH`, `lane=560.0`,
   `rem_s=29.0 s` at `t=1372`) was boxed at `(4.76, 488.51)` against the
   `(0.0, 490.0)` portal by non-RTH aircraft targeting `(0.0, 500.0)` /
   `(0.3, 496.7)` (`uav_6` `RELAY`, `uav_11`, `uav_12`, `uav_1` `SURVEYOR`s),
   and `uav_4` (`RTH`, `lane=440.0`) queued directly behind `uav_10` (`d=20.0 m`).
   `uav_4` accumulated `85` endurance events (`max_s=1285.0 s`) and `uav_10`
   accumulated `55` (`max_s=1255.0 s`). No separate `separation.py` or
   `rth_router.py` edit was made for `s10071`; the change below eliminated its
   overrun incidentally by reducing early recycle churn.

## Changes in Phase 6H

- `src/ares_swarm/simulation/runner.py`:
  - Added `_find_bridge_uav_ids(snapshot, net_analysis, flight_records)`, a
    BFS articulation-vertex check over active links with `estimated_pdr > 0.0`
    that returns airborne active UAVs whose removal disconnects any active
    airborne peer lacking a direct GCS link.
  - Updated the optional early staging idle recycler in `MissionRunner.step()`
    to `(is_at_staging and u.id not in bridge_ids) or rem_sortie < 300.0 or u.battery_percent < 70.0`.
    Mandatory reserve, battery, and `SafetyAssessor` RTH remain strictly
    preemptive and are never deferred.
- `scripts/run_handoff_stress.py` & `tests/integration/test_handoff_stress.py`:
  - Added `persistent_no_spare`, `persistent_relay_failure`,
    `surveyor_outage_ticks`, `relay_losses`, `chain_failures`,
    `chain_recoveries`, and `rth_outcomes`.
  - Added `test_persistent_no_spare_records_honest_rejections_safely` and
    `test_persistent_relay_failure_reports_loss_and_no_fake_recovery`, plus
    `surveyor_outage_ticks == 0` assertions on `persistent_warm` and
    `persistent_pad`.
- `tests/integration/test_handoff_continuity.py` (`3` new tests):
  - `test_warm_handoff_continuous_connectivity_through_return`: dispatch `1124`,
    swap `1128`, `I` landed `1165`, `D` zero outage through landing, `P` held
    at `t=1173`, `P` RTH active at `t>=1190`, swept `>= 20.0 m`, zero violations.
  - `test_find_bridge_uav_ids_sole_vs_redundant_and_direct`: sole bridge
    flagged; redundant parallel bridge and direct-GCS peer return empty set.
  - `test_s10071_zero_endurance_and_continuous_swept_separation`: verifies
    `s10071` completes with `0` endurance, geofence, and separation violations,
    `max_sortie_s <= 1200.0`, and swept separation `>= 20.0 m`.
- `tests/integration/test_return_connectivity.py`: updated `seed 2026`
  `return_support` tick assertion from `t=2187` (`uav_6`) to `t=2190`
  (`uav_3`).

## Stress suite, controls & historical missions

All `7` stress scenarios ran through full `MissionRunner` with `violations={}`,
`min_swept_all_m = 20.0`, and `min_swept_airborne_m >= 20.0`:

| Scenario | Kind | `prog_s` | `outage` | `elig` | `rej` (reason) | `disp/comp/abort` | `loss/cf/rec` | `swap` | RTH / sortie outcomes |
|---|---|---:|---:|---:|---|---:|---:|---|---|
| `persistent_warm` | `SYNTHETIC_PERSISTENT_TASK` | 53.0 | 0 | 7 | 6 (`no_connected_idle_spare: 6`) | 1/1/0 | 0/1/0 | `[1128]` | D,I,P,U: `READY` |
| `persistent_pad` | `SYNTHETIC_PERSISTENT_TASK` | 34.0 | 0 | 16 | 16 (`insufficient_incumbent_reserve: 16`) | 0/0/0 | 0/1/0 | `[]` | D,I,P,U: `READY` |
| `persistent_no_spare` | `SYNTHETIC_PERSISTENT_TASK` | 34.0 | 0 | 16 | 16 (`no_connected_idle_spare: 16`) | 0/0/0 | 0/1/0 | `[]` | D,I,U: `READY` |
| `persistent_relay_failure` | `SYNTHETIC_PERSISTENT_TASK` | 4.0 | 16 | 0 | 0 | 0/0/0 | 1/1/0 | `[]` | I: `ACTIVE` (failed); D,P,U: `READY` |
| `pre_aged_complete` | `SYNTHETIC_PRE_AGED` | 275.0 | 0 | 1 | 0 | 1/1/0 | 0/0/0 | `[162]` | D,I,P,U: `LANDED` |
| `pre_aged_abort` | `SYNTHETIC_PRE_AGED` | 18.0 | 0 | 14 | 13 (`no_connected_idle_spare: 13`) | 1/0/1 (`replacement_aborted: 1`) | 0/1/0 | `[]` | P: `ACTIVE` (failed); D,I,U: `LANDED` |
| `pre_aged_shared_station_reject` | `SYNTHETIC_PRE_AGED` | 18.0 | 0 | 16 | 16 (`shared_station: 16`) | 0/0/0 | 0/1/0 | `[]` | D,I,P,U: `LANDED` |

Controls and historical `2700`-tick missions (`scripts/audit_relay_handoff.py`,
all `violations={}`, `min_swept_all_m = 20.0`, `landing_snap_m = 0.0`):

- `warm`: `progress_s=159.0`, `dispatch=1124`, `swap=[1128]`,
  `landings_I=[1165, 1780]`, **`survey_offline=[]`**,
  `airborne_swept_m=20.0049`.
- `pad`: `progress_s=164.0`, `swap=[]`, `landings_I=[1177, 1783]`,
  `survey_offline=[]`, `airborne_swept_m=20.0000`.
- `failure`: `progress_s=4.0`, `swap=[]`, `survey_offline=[1110..1125]` (`16`
  ticks), `recoveries=0`, `airborne_swept_m=20.0050`.
- `random_seed_42.yaml`: `5/10`, `2088/2088` (`gap=0`), `max_s=1178.0 s`,
  `8/8` grounded.
- `random_seed_2026.yaml`: `4/10`, `2028/2028` (`gap=0`), `max_s=1168.0 s`,
  `8/8` grounded.
- `random_seed_5001.yaml`: `2/10`, `2136/2144` (`gap=8`), `max_s=1193.0 s`,
  `8/8` grounded.

## Paired 128-scenario benchmark (6G vs 6H)

`256/256` runs succeeded in `D:\workspace\bench6h_out` (`0` failed runs,
`1416.53 s` wall clock on `10` workers; CPU `6159.66 s` 6G / `7429.97 s` 6H).
Manifest SHA-256 verified. Original and widened corridors are reported
separately:

| Corridor | Ver | `n` | `conn / air_ticks` | `disc` (scens) | `tasks` | `det/del/miss` | `geo` | `sep` | `end` (scens, `max_s`) | `all_gnd` | `infeas_rth` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `orig_400_600` (`N=5,8,10`) | 6G | 96 | 166984/168147 | 1163 (56) | 478/1021 | 504/504/0 | 0 | 0 | 0 (0, 1200.0 s) | 95 | 8 |
| `orig_400_600` (`N=5,8,10`) | **6H** | 96 | 154362/155698 | 1336 (41) | **505/1021** | **527/527/0** | **0** | **0** | 2 (1, 1202.0 s) | 94 | 19 |
| `widened_360_640` (`N=13`) | 6G | 32 | 80950/82315 | 1365 (32) | 112/340 | 124/122/2 | 0 | 0 | 140 (1, 1285.0 s) | 29 | 283 |
| `widened_360_640` (`N=13`) | **6H** | 32 | 80059/81528 | 1469 (32) | **114/340** | 125/122/3 | **0** | **0** | **7 (1, 1207.0 s)** | 29 | **48** |

- **Overall totals (`6G → 6H`):** `endurance_violations` `140 → 9` (`-93.6%`),
  `infeasible_rth_events` `291 → 67` (`-77.0%`; all `67` in 6H are
  `SORTIE_UNOBSTRUCTED_INFEASIBLE`, `0` `ALIGNMENT_CAPACITY_PRESSURE` vs `78`
  in 6G), `tasks_completed` `590 → 619 / 1361` (`+29`), `tasks_discovered`
  `157 → 165`, `detections/delivered/missed` `628/626/2 → 652/649/3`,
  `scenarios_with_outage` `88 → 73`, `disconnected_ticks` `2528 → 2805`
  (`outage_uav_ticks` `3747 → 4189`), `chain_failures` `464 → 443`,
  `return_support` `41/903 → 36/885` (`activations/uav_ticks`),
  `pad_only_landings` `519 → 705`, `scenarios_all_grounded` `124 → 123`.
  `geofence`, `separation`, `battery`, `landing`, `speed`, `physics_speed`,
  `swept_airborne_lt_20`, `swept_all_lt_20`, and `grounded_active_uavs` are
  all **`0`** (`min_swept_all_m = 20.0`, `min_swept_airborne_m = 20.0`).
- **Paired `6H - 6G` (`n=128`, 95% bootstrap CIs):**
  - `tasks_completed`: `+0.2266 [-0.0156, +0.4922]` (`+25/=84/-19`, med `4.0→4.0`, mean `4.6094→4.8359`).
  - `reports_delivered`: `+0.1797 [-0.0391, +0.4219]` (`+19/=91/-18`).
  - `reports_missed`: `+0.0078 [0.0, +0.0234]` (`+1/=127/-0`).
  - `connected_ratio`: `-0.0021 [-0.0042, -0.0001]` (`+43/=48/-37`, mean `0.9914→0.9893`).
  - `disconnected_ticks`: `+2.1641 [-2.2658, +6.758]` (`+33/=53/-42`, med `4.0→8.0`, mean `19.75→21.9141`).
  - `longest_outage_s`: `+2.5078 [+0.1717, +5.0703]` (`+30/=66/-32`, med `3.0→6.0`, mean `10.7266→13.2344`).
  - `max_sortie_s`: `+28.9453 [-18.6666, +75.884]` (`+52/=43/-33`, med `1161.5→1162.5`, mean `939.0156→967.9609`).
  - `pad_only_landings`: `+1.4531 [+0.1402, +2.9611]` (`+16/=107/-5`).
  - `chain_failures`: `-0.1641 [-0.4611, +0.125]` (`+26/=71/-31`).
- **Splits (`6H`):**
  - `eval` (`n=96`): `end=0`, `infeas=0`, `geo=0`, `tasks=463/1018`,
    `disc=2269 (55)`, `missed=3`, `all_gnd=93/96`, `h_elig=175`.
  - `inspected_holdout` (`n=32`, legacy `20000..20310`): `end=9`, `infeas=67`,
    `geo=0`, `tasks=156/343`, `disc=536 (18)`, `missed=0`, `all_gnd=30/32`,
    `h_elig=110`.
- **By fleet (`6G → 6H`):** `N05` `end 0→0`, `disc 97→61`, `tasks 128→147`,
  `all_gnd 32→32`; `N08` `end 0→0`, `disc 361→498`, `tasks 170→172`,
  `all_gnd 32→31`; `N10` `end 0→2`, `disc 705→777`, `tasks 180→186`,
  `all_gnd 31→31`; `N13` `end 140→7`, `disc 1365→1469`, `tasks 112→114`,
  `all_gnd 29→29`.
- **Remaining `6H` endurance violations (`2/128`, total `9` events, both
  `inspected_holdout`, both `100%` grounded):**
  - `near_gcs_N13_known_s20060_holdout` (`widened_360_640`): `end=7`,
    `max_s=1207.0 s`, `13/13` grounded, `disc=12`, `tasks=8`,
    `infeas={'SORTIE_UNOBSTRUCTED_INFEASIBLE': 48}`.
  - `near_gcs_N10_known_s20040_holdout` (`orig_400_600`): `end=2`,
    `max_s=1202.0 s`, `10/10` grounded, `disc=21`, `tasks=10`,
    `infeas={'SORTIE_UNOBSTRUCTED_INFEASIBLE': 19}`.
- **`s10071` (`6G → 6H`):** `end 140 → 0`, `max_s 1285.0 → 1183.0 s`,
  `tasks 4 → 11`, `disc 65 → 87`, `infeas 274 → 0`, `13/13` grounded.
- **Missed reports in `6H` (`3` total, both `N=13`):**
  `near_gcs_N13_known_s10060_eval` (`det=9, del=8, miss=1`),
  `near_gcs_N13_hidden_s10071_eval` (`det=11, del=9, miss=2`).
- **Non-grounded at horizon `t=2700` (`5/128`, all `end=0` and
  `max_s <= 1178 s`):** `near_gcs_N08_known_s10020_eval` (`6/8`,
  `LANDING: 1, RTH: 1`), `near_gcs_N13_known_s10061_eval` (`12/13`,
  `LANDING: 1`), `full_arena_N13_known_s10142_eval` (`12/13`, `LANDING: 1`),
  `corner_biased_N10_hidden_s20210_holdout` (`9/10`, `LANDING: 1`),
  `corner_biased_N13_hidden_s20230_holdout` (`12/13`, `RTH: 1, LANDED: 1`).
- **Handoff funnel (`6H`):** `285` eligible (`224` `orig`, `61` `widened`),
  `285` rejected (`chain_not_active: 244`, `broken_chain_or_disconnected: 38`,
  `incumbent_off_station_or_role: 3`), `0` dispatched, `0` completed,
  `0` aborted (`0` `insufficient_incumbent_reserve` vs `14` in 6G).
- **Largest outage regressions (`6H` vs `6G`):**
  `full_arena_N13_known_s10141_eval` (`52→190`, `gap 28→117`),
  `clustered_N10_hidden_s10292_eval` (`30→130`, `gap 14→41`, `tasks 9→10`),
  `full_arena_N10_known_s10120_eval` (`0→69`, `gap 0→62`, `tasks 5→6`),
  `clustered_N08_hidden_s10271_eval` (`2→66`, `gap 2→26`, `tasks 7→6`),
  `clustered_N08_hidden_s20270_holdout` (`0→58`, `gap 0→30`, `tasks 5→6`).
- **Largest outage improvements (`6H` vs `6G`):**
  `clustered_N13_known_s20300_holdout` (`158→41`, `gap 42→14`),
  `clustered_N08_known_s10262_eval` (`112→19`, `gap 54→19`),
  `near_gcs_N05_known_s10000_eval` (`71→7`, `tasks 4→10`),
  `clustered_N10_hidden_s10291_eval` (`43→0`),
  `clustered_N08_known_s20260_holdout` (`56→31`, `tasks 3→7`).

## Trade-offs, assumptions & limitations

- Holding sole idle articulation bridges until mandatory reserve/battery RTH
  or direct-GCS coverage cleared the `warm` post-handoff outage and cut
  `endurance_violations` from `140` to `9` (`scenarios_with_outage` `88 → 73`),
  but increased total `disconnected_ticks` (`2528 → 2805`), mean
  `longest_outage_s` (`10.73 → 13.23 s`, CI `[+0.17, +5.07]`), `reports_missed`
  (`2 → 3`), and `pad_only_landings` (`519 → 705`), slightly lowered
  `connected_ratio` (`0.9914 → 0.9893`, CI `[-0.0042, -0.0001]`) and
  `scenarios_all_grounded` (`124 → 123`), and shifted `2` small endurance
  overruns onto `inspected_holdout` (`s20060`: `1207.0 s`, `s20040`: `1202.0 s`).
- In the 128-scenario manifest itself, `0` handoffs were dispatched
  (`285/285` rejected, mostly `chain_not_active: 244`); handoff dispatch, swap,
  completion, and abort paths remain exercised by the synthetic stress and
  control scenarios rather than emergent manifest runs.
- `_find_bridge_uav_ids()` only inspects instantaneous articulation status at
  the optional recycle decision tick and does not prevent future motion-induced
  disconnects or provide formal deadlock-freedom guarantees. Results apply only
  to the deterministic planar simulator and tested manifest; no universal
  safety, endurance, connectivity, or novelty claims are made.
- `final_test_reserved` seeds `30000..30310` remain untouched for final blind
  evaluation after predictive/adaptive relay rotation work.

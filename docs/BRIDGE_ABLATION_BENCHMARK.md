# AetherSwarm 2.0 bridge-rule ablation & handoff benchmark | Phase 6I

Source branch `research/aetherswarm-v2-handoff-continuity` at
`dde01466bf504bddbab8a1eb3a8290a5877279d1`. New branch:
`research/aetherswarm-v2-bridge-ablation`. Exact frozen Phase 6E manifest:
`D:\workspace\bench6e_out\manifest.json` (SHA-256
`921f82bad67213a44e815a2210e364f154fd1c7942f024a54a0f0165bf97d0bc`, `128`
scenarios, `eval` `n=96`, `inspected_holdout` `n=32`). Raw traces and ablation
outputs remain outside Git (`D:\workspace\bench6i_ablation_out`). Reserved
`final_test_reserved` seeds `30000..30310`
(`D:\workspace\final_test_reserved_manifest.json`, SHA-256
`d098986c1f1c83608ac8679c3ed443fa05d350edefd480af354b5a0ad24575d4`) were
**not** executed or inspected. No `1200 s`, `20 m`, speed, or geofence rule was
relaxed, and no predictive scheduling was implemented.

## 1. `pad_only_landings` diagnosis (`519 → 705`) & lifecycle fix

- **Metric definition (`scripts/benchmark_generalization.py`):** increments
  `pad_only_landings` on `UAV_LANDED` when `saw_air[uid]` is `False` (reset to
  `False` on `UAV_RECHARGED`, set `True` whenever `rec.is_airborne and active`).
- **Root cause (confirmed grounded lifecycle bug, NOT real sorties):** In
  `MissionRunner.step()`, when `all_done` becomes `True` (all materialized
  tasks complete — including `12` `hidden` scenarios with undiscovered PoIs
  left), `enable_auto_rth` sent `StartRTHCommand` to already-grounded `READY`
  UAVs sitting on their assigned pads (`is_airborne=False`, full battery).
  `RTHRouter.step()` completed RTH on the same tick (`UAV_LANDED` →
  `SORTIE_COMPLETED`), multi-sortie recharge immediately started a `300 s`
  `RECHARGING` cycle, and `301 s` later `UAV_RECHARGED` restored `READY` so
  `auto_rth` repeated indefinitely until `t=2700`. Representative traces:
  - `clustered_N08_hidden_s10270_eval` (`0 → 51` in `6G → 6H`): `uav_8` real
    landing `t=267`, recharged `t=568`, then `t=605/907/1209/1511/1813/2115`
    same-tick `CMD_START_RTH -> EV_LANDED` at `(-75.0, 570.0)` (`6–7` fake
    landings per UAV across `uav_1..uav_8`).
  - `near_gcs_N10_known_s10040_eval` (`67` in both): `uav_4` real landing
    `t=301`, recharged `t=602`, then `t=620/922/1224/1526/1828/2130` at
    `(-75.0, 470.0)` (`6–7` per UAV across `uav_1..uav_10`).
  - `near_gcs_N08_hidden_s10030_eval` (`11 → 52`): `uav_6` real landing `t=334`,
    recharged `t=635`, then `t=636/938/1240/1542/1844/2146` at `(-75.0, 530.0)`.
- **Why it spiked `519 → 705`:** Phase 6H finished all materialized tasks in
  more scenarios/earlier, exposing more UAVs to the `301 s` loop.
- **Fix applied (`src/ares_swarm/simulation/runner.py`):** In multi-sortie
  `enable_auto_rth`, skip `StartRTHCommand` for UAVs with `not is_airborne`,
  `sortie_state == READY`, `dist(pos, assigned_pad) <= 1e-4`, and full
  battery (`>= capacity - 1e-6`). Updated `MissionRunner.run()`'s
  `all_uavs_landed` check consistently so early exit still works. Across the
  full 128-scenario manifest, `pad_only_landings` dropped from `519/705` to
  **`0/0`**, spurious `recharges` dropped (`1906` OFF / `1590` ON), and
  phantom outage ticks from cycling grounded `READY` aircraft fell (`-19` OFF,
  `-35` ON, e.g. `s10040` `[655, 657]` and `s10071`'s 7 single-tick blips),
  with **`0`** task, detection, report, endurance, geofence, separation,
  `max_sortie_s`, grounding, handoff, or `infeasible_rth` diffs vs `6G`/`6H`.
  (`all_done` still ignores undiscovered `hidden_pois`; left untouched to avoid
  changing hidden-mission termination semantics.)

## 2. Causal traces: connectivity regressions & endurance overruns

Toggling `_find_bridge_uav_ids` OFF reproduced `6G` identically on all `5`
scenarios (`s10141`, `s10292`, `s10120`, `s20040`, `s20060`):

- **`near_gcs_N10_known_s20040_holdout` (`end 0→2`, `max_s 502.0→1202.0 s`):**
  At `t=285`, the bridge rule deferred `uav_3`'s optional recycle for `1` tick
  (`(2.4, 515.6)`, `rem_s=963.0 s`). At `t=286`, `uav_3` took `RELAY` at
  `(1.0, 503.9)` and remained airborne until mandatory sortie-limit RTH fired
  at `t=1197` (`(-0.0, 508.8)`, `rem_s=51.0 s`, `bat=82.0%`). Corridor/lane
  contention to `(-75.0, 450.0)` pushed landing to `t=1250` (`1202.0 s`, `2 s`
  overrun; policy/timing-induced, not physical infeasibility).
- **`near_gcs_N13_known_s20060_holdout` (`end 0→7`, `max_s 1187.0→1207.0 s`):**
  At `t=346–351`, the bridge rule deferred `uav_13` for `6` ticks (`rem_s`
  `1019→1014 s`); `uav_13` still recycled at `t=352` (`bat=95.5%`). That phase
  shift caused a later sortie (`RELAY` at `(20.2, 514.1)`) to trigger mandatory
  RTH at `t=1873` (`rem_s=65.0 s`, `bat=73.1%`) with a cross-corridor portal
  bypass south to `(0.0, 440.0)` and north to `(-50.0, 620.0)` → `(-75.0, 620.0)`
  (`~72 s` flight), landing at `t=1945` (`1207.0 s`, `7 s` overrun).
- **`full_arena_N13_known_s10141_eval` (`disc 52→190`, `longest 28→117`):**
  Bridge holds on `uav_11` and `uav_9` at `t=489–493` shifted downstream
  dispatch so `uav_12` (`SURVEYOR`, `tgt=(-34.4, 574.6)`) oscillated at
  `x≈0.0–0.3, y=572–577` (`108.1 m > 100 m` from GCS) and `uav_2` crossed
  `(-74.6, 400.0)` (`> 100 m` from GCS) during `t=592–708`.
- **`clustered_N10_hidden_s10292_eval` (`disc 30→130`, `tasks 9→10`):**
  An early 1-tick hold on `uav_5` (`t=699`) shifted task assignment (`9→10`).
  Later at `t=2615–2640`, `uav_3` was held at `(0.0, 500.0)` (`rem_s=344→319`),
  which did not cover returning `uav_10` (`188.6 m` away at `t=2619`, offline
  `t=2619–2659`).
- **`full_arena_N10_known_s10120_eval` (`disc 0→69`, `tasks 5→6`):**
  `uav_6` was legitimately held at `t=1040–1062` while `uav_9` returned past
  `x=100.5`, keeping `uav_9` connected. Downstream task timing shifted
  (`tasks 5→6`), and later simultaneous RTHs (`t=2542`: `uav_4` `rem=236`,
  `uav_6` `rem=62`) left `uav_3/4/9` without a bridge at `t=2589–2650` after
  `uav_6` landed.

## 3. Paired 128-scenario bridge ablation (`6I_OFF` vs `6I_ON`)

Added reversible `preserve_idle_bridges: bool = True` (`ScenarioConfig`,
`MissionRunner`, `benchmark_generalization.py --bridge-a/--bridge-b`) plus
`bridge_recycle_deferrals` counter without modifying the manifest or SHA-256.
Both arms ran on the **exact same 6I tree** (`256/256` ok, `0` failed,
`858.7 s` wall clock, `10` workers, CPU `3720.76 s` OFF / `4448.86 s` ON):

| Corridor | Arm | `conn / air_ticks` | `disc` (scens) | `tasks` | `det/del/miss` | `geo/sep/bat/land/spd` | `end` (`max_s`) | `all_gnd` | `infeas_rth` | `pad_only` | `rech` | `defers` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `orig_400_600` (`n=96`) | `6I_OFF` | 167000/168147 | 1147 (56) | 478/1021 | 504/504/0 | all `0` | 0 (1200.0 s) | 95 | 8 | 0 | 1394 | 0 |
| `orig_400_600` (`n=96`) | **`6I_ON`** | 154384/155698 | 1314 (41) | **505/1021** | **527/527/0** | all `0` | 2 (1202.0 s) | 94 | 19 | 0 | **1092** | 4940 |
| `widened_360_640` (`n=32`) | `6I_OFF` | 80951/82313 | 1362 (32) | 112/340 | 124/122/2 | all `0` | 140 (1285.0 s) | 29 | 283 | 0 | 512 | 0 |
| `widened_360_640` (`n=32`) | **`6I_ON`** | 80062/81518 | 1456 (32) | **114/340** | 125/122/3 | all `0` | **7 (1207.0 s)** | 29 | **48** | 0 | **498** | 457 |

- **Overall (`n=128`, `6I_ON - 6I_OFF`, 95% bootstrap CIs):**
  - `endurance_violations`: `140 → 9` (`-93.6%`); `infeasible_rth_events`: `291 → 67` (`-77.0%`).
  - `scenarios_with_outage`: `88 → 73` (`-15`); `bridge_recycle_deferrals`: `0 → 5397` across `112/128` scenarios.
  - `tasks_completed`: `590 → 619` (`+0.2266`, CI `[-0.0156, +0.4922]`, `+25/=84/-19`).
  - `reports_delivered`: `626 → 649` (`+0.1797`, CI `[-0.0391, +0.4219]`); `reports_missed`: `2 → 3` (`+0.0078`, CI `[0.0, +0.0234]`).
  - `connected_ratio`: `0.9915 → 0.9895` (`-0.0020`, CI `[-0.0041, 0.0]`, `+43/=48/-37`).
  - `disconnected_ticks`: `2509 → 2770` (`+2.0391`, CI `[-2.3994, +6.6096]`, `+34/=52/-42`, med `4.0→7.5`).
  - `longest_outage_s`: mean `10.6875 → 13.125 s` (`+2.4375`, CI `[+0.125, +4.9924]`, `+30/=66/-32`, med `3.0→6.0`).
  - `recharges`: `1906 → 1590` (`-2.4688`, CI `[-3.2656, -1.6875]`).
  - `max_sortie_s`: mean `939.0156 → 967.9609 s` (`+28.9453`, CI `[-18.6666, +75.884]`).
  - `pad_only_landings`: `0 → 0` (`diff=0.0`, CI `[0.0, 0.0]`).
  - `min_swept_all_m = 20.0`, `min_swept_airborne_m = 20.0`, `swept_*_lt_20 = 0`, `grounded_active_uavs = 0`.
- **Splits (`6I_OFF → 6I_ON`):**
  - `eval` (`n=96`): `end 140→0`, `infeas 291→0`, `tasks 435→463`, `disc 1891(62)→2239(55)`, `miss 2→3`, `all_gnd 94→93`, `defers=3692`.
  - `inspected_holdout` (`n=32`): `end 0→9`, `infeas 0→67`, `tasks 155→156`, `disc 618(26)→531(18)`, `miss 0→0`, `all_gnd 30→30`, `defers=1705`.
- **By corridor paired CIs (`6I_ON - 6I_OFF`):**
  - `orig_400_600`: `tasks +0.2812 [-0.0104, +0.5938]`, `disc +1.7396 [-2.6667, +6.4065]`, `longest +2.3021 [-0.1771, +4.9583]`, `conn_ratio -0.0021 [-0.0045, +0.0001]`, `missed 0.0`.
  - `widened_360_640`: `tasks +0.0625 [-0.3125, +0.5938]`, `disc +2.9375 [-8.2508, +14.0945]`, `longest +2.8438 [-1.7812, +9.1875]`, `conn_ratio -0.0016 [-0.0061, +0.0027]`, `missed +0.0312 [0.0, +0.0938]`.
- **By fleet (`6I_OFF → 6I_ON`):** `N05` `end 0→0`, `tasks 128→147`, `disc 97→61`; `N08` `end 0→0`, `tasks 170→172`, `disc 356→492`, `all_gnd 32→31`; `N10` `end 0→2`, `tasks 180→186`, `disc 694→761`; `N13` `end 140→7`, `tasks 112→114`, `disc 1362→1456`.
- **Handoff funnel on manifest (`6I_ON`):** `0` dispatched; `285/285` rejected (`chain_not_active: 244`, `broken_chain_or_disconnected: 38`, `incumbent_off_station_or_role: 3`).

## 4. Rejected handoff inspection & persistent-task mission suite

- **`285` rejected manifest events (`38` scenarios):**
  - `chain_not_active: 244`: multi-tick bursts while chains were still `FORMING` (e.g. `s10220`: `30` ticks, `s20010`: `20` ticks).
  - `broken_chain_or_disconnected: 38`: mainly 5-UAV fully committed chains with `0` idle spares that lost link (`s10160`: `18` ticks, `s20240`: `15` ticks).
  - `incumbent_off_station_or_role: 3`: all in `full_arena_N10_hidden_s10131_eval` (`t=1371–1373`), where `uav_4` sat `1.95–2.24 m` (`> 1.0 m` tolerance) from assigned corridor-mouth station `(-1.83, 500.0)`.
- **9-scenario suite (`scripts/run_handoff_stress.py`, all `violations={}`, `min_swept_all_m = 20.0`):**

| Scenario | Kind | `status` | `prog_s` (`post`) | `surv_out` | `e2e_conn/elig` | `elig/rej/disp/comp/abort` | Rejection / abort reason | `swap` | RTH / sortie outcomes |
|---|---|---|---:|---:|---:|---|---|---|---|
| `persistent_warm` | `SYNTHETIC_PERSISTENT_TASK` | `DEFERRED` | 53.0 (`30.0`) | 0 | 163/163 | 7/6/1/1/0 | `no_connected_idle_spare: 6` | `[1128]` | D,I,P,U: `READY` |
| `persistent_two_spare` | `SYNTHETIC_PERSISTENT_TASK` | `DEFERRED` | 49.0 (`29.0`) | 0 | 159/159 | 3/2/1/1/0 | `no_connected_idle_spare: 2` | `[1125]` | D,I,P1,P2,U: `READY` |
| `persistent_planner_pad_spares` | `SYNTHETIC_PERSISTENT_TASK` | `COMPLETE` | 1050.0 (`0.0`) | 0 | 1472/1472 | 25/25/0/0/0 | `insufficient_incumbent_reserve: 25` | `[]` | u1,u4: `READY`; u2,u3,u5,u6: `RECHARGING` |
| `persistent_pad` | `SYNTHETIC_PERSISTENT_TASK` | `DEFERRED` | 34.0 (`0.0`) | 0 | 144/144 | 16/16/0/0/0 | `insufficient_incumbent_reserve: 16` | `[]` | D,I,P,U: `READY` |
| `persistent_no_spare` | `SYNTHETIC_PERSISTENT_TASK` | `DEFERRED` | 34.0 (`0.0`) | 0 | 144/144 | 16/16/0/0/0 | `no_connected_idle_spare: 16` | `[]` | D,I,U: `READY` |
| `persistent_relay_failure` | `SYNTHETIC_PERSISTENT_TASK` | `DEFERRED` | 4.0 (`0.0`) | 16 | 100/116 | 0/0/0/0/0 | `relay_losses=1, cf=1, rec=0` | `[]` | I: `ACTIVE` (failed); D,P,U: `READY` |
| `pre_aged_complete` | `SYNTHETIC_PRE_AGED` | `DEFERRED` | 275.0 (`268.0`) | 0 | 385/385 | 1/0/1/1/0 | — | `[162]` | D,I,P,U: `LANDED` |
| `pre_aged_abort` | `SYNTHETIC_PRE_AGED` | `DEFERRED` | 18.0 (`0.0`) | 0 | 130/130 | 14/13/1/0/1 | `no_connected_idle_spare: 13`; `replacement_aborted: 1` | `[]` | P: `ACTIVE` (failed); D,I,U: `LANDED` |
| `pre_aged_shared_station_reject` | `SYNTHETIC_PRE_AGED` | `DEFERRED` | 18.0 (`0.0`) | 0 | 130/376 | 16/16/0/0/0 | `shared_station: 16` | `[]` | D,I,P,U: `LANDED` |

- Key findings from the new scenarios:
  - `persistent_two_spare` executes a real un-aged swap (`I -> P1` at `t=1125`, `29.0 s` post-handoff progress, `0` outage), but idle `P2` released at `(15.0, 525.0)` (`x <= 40.0`) is immediately recalled by the optional staging recycler before `U` needs rotation.
  - `persistent_planner_pad_spares` (pure planner, no manual relay commands or aging) completes `1050/1050` with `0` outage and `25/25` `insufficient_incumbent_reserve` rejections because cold pad spares do not satisfy `HandoffGuard._reserve()`'s airborne warm-spare requirement.
  - `pre_aged_shared_station_reject` records `246` `e2e_outage_ticks` (`surveyor_outage_ticks=0`) because standby `P` remains stranded at `(105.0, 540.0)` after `U`, `I`, and `D` return at `t=212`.

## 5. Controls & historical missions

`scripts/audit_relay_handoff.py` (`violations={}`, `min_swept_all_m = 20.0`, `landing_snap_m = 0.0`):
`warm` (`survey_offline=[]`, `swap=[1128]`, `progress_s=159.0`),
`pad` (`survey_offline=[]`, `swap=[]`, `progress_s=164.0`),
`failure` (`survey_offline=[1110..1125]`, `recoveries=0`),
`random_seed_42.yaml` (`5/10`, `2088/2088`, `gap=0`, `max_s=1178.0 s`, `8/8`),
`random_seed_2026.yaml` (`4/10`, `2028/2028`, `gap=0`, `max_s=1168.0 s`, `8/8`),
`random_seed_5001.yaml` (`2/10`, `2136/2144`, `gap=8`, `max_s=1193.0 s`, `8/8`).

## 6. Bridge-rule recommendation: **REVISE**

- **Not `REVERT`:** `6I_ON` clears the `warm` post-handoff outage, lowers
  `scenarios_with_outage` (`88 → 73`), cuts `endurance_violations` (`140 → 9`),
  cuts `infeasible_rth_events` (`291 → 67`), reduces `recharges` (`1906 → 1590`,
  CI `[-3.27, -1.69]`), lifts `tasks_completed` (`590 → 619`), and achieves `0`
  endurance violations on `eval`.
- **Not unconditional `GO`:** On the same 128-scenario manifest,
  `longest_outage_s` regressed statistically (`+2.44 s`, CI `[+0.13, +4.99]`),
  `connected_ratio` dipped (`-0.0020`, CI `[-0.0041, 0.0]`),
  `disconnected_ticks` rose (`2509 → 2770`), `reports_missed` ticked `2 → 3`,
  `orig_400_600` gained `2` endurance events (`s20040`: `1202.0 s`),
  `inspected_holdout` shifted `0 → 9` endurance events (`s20040`, `s20060`), and
  the `x <= 40.0` staging recycler still pulls back non-bridge warm spares
  (`P2` in `persistent_two_spare`).
- **Recommendation: `REVISE`** — keep `preserve_idle_bridges` behind its
  reversible switch (default `True`), then revise before predictive scheduling
  to add congestion/portal-bypass-aware RTH reserves (addressing `51–65 s`
  triggers on detours like `s20060`), separate warm-spare station holding from
  returning-bridge logic, and explicitly decide cold-vs-warm handoff support.

## Limitations

Results apply only to the deterministic planar simulator and tested manifest
(diagnostic ablation, not a blind final test). No universal safety, endurance,
connectivity, or novelty claims are made. `final_test_reserved` seeds
`30000..30310` remain untouched.

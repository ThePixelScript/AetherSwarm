# AetherSwarm 2.0 predictive policy pilot | Phase 6K

Source branch `research/aetherswarm-v2-predictive-relay` at
`29690d556c4d8dc03a3f05d3dd98bb8cf43b39c3`. New branch:
`research/aetherswarm-v2-predictive-pilot`. **No `src/` algorithmic code was
modified** — both policies (`enable_predictive_handoff=False` vs `True`) and
the common Phase 6J safety core (`preserve_idle_bridges=True`, `1200 s` sortie
limit, `20 m` separation, speed, and geofence) were frozen before evaluation.
Development seeds `41001..41020` are disjoint from `10000..20310` and reserved
`final_test_reserved` seeds `30000..30310` (untouched). Raw traces remain
outside Git (`D:\workspace\pilot6k_out`). No novelty or universal safety claims.

## 1. Frozen-6J audit & separately documented defects

1. **Endpoint/midpoint sampling in `HandoffGuard._clear_path()`:**
   `ChallengeAirspace.is_segment_in_authorized_union()` already provides exact
   boundary-breakpoint checking, whereas `_clear_path()` checks only endpoints
   and midpoints. On a concave-corner segment such as `(-20, 590) -> (60, 650)`,
   endpoints and midpoint `(20, 620)` lie in the union while the `x=0` crossing
   `(0, 605)` violates `corridor_bounds_y=(400, 600)` (caught by
   `is_segment_in_authorized_union()`, missed by endpoint/midpoint sampling).
2. **Instantaneous static station (`offset_points()`):** Uses the surveyor's
   current position rather than target position, causing `rf_margin_exceeded`
   aborts when a moving surveyor advances east during a ground spare's transit.
3. **Coupled `enable_auto_rth` flag (`runner.py:543` vs `749`):** One boolean
   controls both mandatory battery/sortie/horizon safety RTH and `all_done`
   early recall on materialized tasks.
4. **Recharge-masked energy metric (`evaluation/metrics.py:277`):**
   `total_energy_consumed_wh = max(0.0, initial_energy - final_energy)`
   collapses to `0.0` once UAVs recharge to full capacity, invalidating energy
   comparisons across multi-sortie runs (so the pilot's `-92.0` mean energy
   delta is a **metric artifact**, not energy savings).
5. **Stationary-snapshot clearance check:** `_clear_path()` checks against
   stationary snapshots (`other=(0,0)`) of other aircraft, not future motion,
   causing mid-transit `approach_path_blocked` aborts under concurrent movement.
6. **Stranded idle standby UAVs (`x > 40`):** Unassigned idle standby UAVs
   outside the `x <= 40` optional staging recycle zone remain airborne until
   mission-end time RTH.

## 2. Investigation of 6J abort & `246/376` outage

- **`persistent_cold_pad` (`rf_margin_exceeded`, `t=1091 -> 1106`):**
  At dispatch (`t=1091`), `D` was moving east at `(128.34, 483.80)`, so the
  instantaneous normal through `I(105.0, 500.0)` placed `st=(101.68, 479.26)`
  (`d(st, U)=89.13 m`, `d(st, D)=27.05 m`). By `t=1105`, `D` reached
  `(195.0, 500.0)`, pushing `d(st, D)=95.60 m > 95.0 m`. `HandoffGuard` aborted
  honestly at `t=1106` (`P` at `(-18.21, 503.84)`) with `0` outage ticks.
- **`pre_aged_shared_station_reject` (`246/376` end-to-end outage):**
  Denominator `376` = ticks `100..475` with `>= 1` airborne active UAV.
  Affected UAV = **`{'P': 246}` only** across ticks **`212..457`**
  (`surveyor_outage_ticks=0`, `standby_only_outage_ticks=246`). Idle standby
  `P` hovered at `(105.0, 540.0)` after `U`, `I`, and `D` returned at `t=212`,
  staying stranded until mission-end time RTH returned `P` into direct GCS
  range at `t=458` (landing `t=476`).

## 3. Paired 20-scenario development pilot (`scripts/run_predictive_pilot.py`)

All `40` runs recorded `0` safety violations (`geofence`, `separation`,
`landing`, `endurance`), `22/22` reports delivered (`0` missed),
`min_swept_all_m = 20.0`, and `max_sortie_s <= 1183.0 s`. Outcome labels never
count swaps as improvements when reactive achieves equal mission outcome:

| Scenario | Group | `tasks` (RX→PR) | `prog_s` (RX→PR, `post`) | `surv_out` (RX→PR) | `all_out` / `stby` (RX→PR) | `swaps` / `aborts` (PR) | PR rej / abort reasons | `max_s` / `gnd` (PR) | Class |
|---|---|---:|---:|---:|---:|---:|---|---|---|
| `neg_ctrl_short_s41001` | `PLANNER_NEG_CONTROL` | 1/1→1/1 | 600→600 (`0`) | 0→0 | 0/0→0/0 | 0/0 | — | 769 / 6/6 | `EQUAL` |
| `neg_ctrl_1050_s41002` | `PLANNER_NEG_CONTROL` | 1/1→1/1 | 1050→1050 (`49`) | 0→0 | 0/0→0/0 | 1/0 | `chain_not_active: 17`, `approach_path_blocked: 8`, `insufficient_lead_time: 8` | 1175 / 6/6 | `SWAP_ONLY_EQUAL_MISSION` |
| `planner_d220_y520_s41003` | `PLANNER_UNAGED_PERSISTENT` | 1/1→1/1 | 1050→1050 (`69`) | 0→0 | 14/14→14/14 | 1/0 | `insufficient_lead_time: 39`, `approach_path_blocked: 6` | 1175 / 7/7 | `SWAP_ONLY_EQUAL_MISSION` |
| `planner_d260_s41004` | `PLANNER_UNAGED_PERSISTENT` | 1/1→1/1 | 1020→1020 (`0`) | 0→0 | 40/40→44/44 | 0/2 | `insufficient_lead_time: 111`, `approach_path_blocked: 23`; ab `approach_path_blocked: 2` | 1169 / 7/7 | `ABORT_OVERHEAD_EQUAL_MISSION` |
| `planner_diag_y580_s41005` | `PLANNER_UNAGED_PERSISTENT` | 1/1→1/1 | 1040→1040 (`0`) | 0→0 | 16/16→16/16 | 0/1 | `insufficient_lead_time: 84`, `approach_path_blocked: 45`; ab `approach_path_blocked: 1` | 1165 / 7/7 | `ABORT_OVERHEAD_EQUAL_MISSION` |
| `planner_seq_2wave_s41006` | `PLANNER_UNAGED_PERSISTENT` | **1/2→2/2** | **1157→1250** (`99`) | 10→10 | 19/9→29/19 | **1/1** | `approach_path_blocked: 11`, `incumbent_off_station_or_role: 3`, `chain_not_active: 1`; ab `incumbent_lost_or_rth: 1` | 1164 / 8/8 | **`MISSION_BETTER`** |
| `planner_congestion_dual_s41007` | `PLANNER_UNAGED_PERSISTENT` | 1/2→1/2 | 1766→1766 (`0`) | 0→0 | 0/0→0/0 | 0/0 | `insufficient_lead_time: 86`, `insufficient_spare_reserve: 39` | 1164 / 9/9 | `EQUAL` |
| `planner_n5_nospare_s41008` | `PLANNER_UNAGED_PERSISTENT` | 1/1→1/1 | 1050→1050 (`49`) | 0→0 | 0/0→0/0 | 1/0 | `chain_not_active: 17`, `no_connected_idle_spare: 8`, `approach_path_blocked: 4` | 1175 / 5/5 | `SWAP_ONLY_EQUAL_MISSION` |
| `ctrl_cold_pad_settled_s41009` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | **84→103** (`33`) | 0→0 | 0/0→0/0 | **1/0** | `no_connected_idle_spare: 6` | 1167 / 4/4 | **`MISSION_BETTER`** |
| `ctrl_cold_pad_moving_s41010` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | 34→34 (`0`) | 0→0 | 0/0→0/0 | 0/1 | `no_connected_idle_spare: 16`, `approach_path_blocked: 7`; ab `rf_margin_exceeded: 1` | 1177 / 4/4 | `ABORT_OVERHEAD_EQUAL_MISSION` |
| `ctrl_cold_pad_3hop_s41011` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | **68→93** (`39`) | 0→0 | 1/1→0/0 | **1/0** | `no_connected_idle_spare: 12` | 1172 / 5/5 | **`MISSION_BETTER`** |
| `ctrl_warm_spare_s41012` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | 53→53 (`34`) | 0→0 | 0/0→0/0 | 1/0 | `approach_path_blocked: 9`, `no_connected_idle_spare: 6` | 1167 / 4/4 | `EQUAL` |
| `ctrl_congestion_returners_s41013` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | **75→666** (`604`) | 0→0 | 0/0→0/0 | **2/0** | `rf_margin_exceeded: 53`, `insufficient_spare_reserve: 10` | 1155 / 6/6 | **`MISSION_BETTER`** |
| `ctrl_no_spare_s41014` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | 34→34 (`0`) | 0→0 | 0/0→0/0 | 0/0 | `no_connected_idle_spare: 16` | 1177 / 3/3 | `EQUAL` |
| `ctrl_insufficient_reserve_s41015` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | 84→84 (`0`) | 0→0 | 0/0→0/0 | 0/0 | `insufficient_lead_time: 45`, `insufficient_spare_reserve: 30` | 1177 / 4/4 | `EQUAL` |
| `ctrl_blocked_route_s41016` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | 76→76 (`0`) | 0→0 | 0/0→0/0 | 0/0 | `insufficient_lead_time: 45`, `approach_path_blocked: 30` | 1183 / 6/6 | `EQUAL` |
| `ctrl_relay_failure_s41017` | `SYNTHETIC_PERSISTENT_TASK` | 0/1→0/1 | 4→4 (`0`) | 0→0 | 16/16→16/16 | 0/1 | `approach_path_blocked: 7`; ab `rf_margin_exceeded: 1` | 1155 / 3/4 | `ABORT_OVERHEAD_EQUAL_MISSION` |
| `pre_aged_complete_s41018` | `SYNTHETIC_PRE_AGED` | 0/1→0/1 | 275→275 (`268`) | 0→0 | 0/0→0/0 | 1/0 | — | 1165 / 4/4 | `EQUAL` |
| `pre_aged_abort_s41019` | `SYNTHETIC_PRE_AGED` | 0/1→0/1 | 18→18 (`0`) | 0→0 | 0/0→0/0 | 0/1 | `no_connected_idle_spare: 13`; ab `replacement_aborted: 1` | 1177 / 3/4 | `EQUAL` |
| `pre_aged_shared_station_s41020` | `SYNTHETIC_PRE_AGED` | 0/1→0/1 | 18→18 (`0`) | 0→0 | 246/246→246/246 | 0/0 | `shared_station: 16` | 1177 / 4/4 | `EQUAL` |

- **Paired summary (`predictive - reactive`, 5000-resample bootstrap 95% CIs; small pilot `n=20`):**
  - Overall (`n=20`): `MISSION_BETTER=4`, `SWAP_ONLY_EQUAL_MISSION=3`, `ABORT_OVERHEAD_EQUAL_MISSION=4`, `EQUAL=9`.
    `delta_tasks=+0.05 [0.0, +0.15]`, `delta_progress_s=+36.4 [+0.95, +98.95]`,
    `delta_surveyor_outage_ticks=0.0 [0.0, 0.0]`,
    `delta_all_outage_ticks=+0.65 [-0.1, +1.75]`,
    `delta_swaps=+8 (+0.40 [+0.15, +0.65])`,
    `delta_aborts=+6 (+0.30 [+0.10, +0.55])`.
  - `PLANNER_UNAGED_PERSISTENT` (`n=6`): `delta_tasks=+0.1667 [0.0, +0.5]`, `delta_progress_s=+15.5 [0.0, +46.5]`, `delta_all_outage_ticks=+2.3333 [0.0, +5.6667]`, `delta_swaps=+3`, `delta_aborts=+4`.
  - `SYNTHETIC_PERSISTENT_TASK` (`n=9`): `delta_progress_s=+70.5556 [0.0, +202.5556]`, `delta_all_outage_ticks=-0.1111 [-0.3333, 0.0]`, `delta_swaps=+4`, `delta_aborts=+2`.
  - `PLANNER_NEG_CONTROL` (`n=2`): `delta_tasks=0.0`, `delta_progress_s=0.0`, `delta_swaps=+1`.
  - `SYNTHETIC_PRE_AGED` (`n=3`): `delta_tasks=0.0`, `delta_progress_s=0.0`, `delta_swaps=0`, `delta_aborts=0`.

## 4. Hidden-POI termination without leakage

Tested `known_1 (10, 500)` + `hidden_emerge (20, 500, t=300)` (`duration=600`):
- `A` (`enable_auto_rth=True`, current): `first_rth=18`, `disc=0`, zero leak (`hidden` never enters `snapshot.tasks`), both UAVs `READY`.
- `B` (`enable_auto_rth=False`): `first_rth=None`, `uav_1` stayed `ACTIVE` at `t=600` (`bat=4352.5`), proving the coupled-flag defect disables mandatory safety RTH.
- `C` (explicit public task `public_horizon_hold` at `(10, 520)`, `service_duration=500.0`, `enable_auto_rth=True`): keeps `all_done=False` with safety RTH active (`end_viols=0`), discovering and completing `hidden_emerge` (`disc=1`, `COMPLETE`) with zero hidden-coordinate/count leakage (`hidden_far (900, 900)` stays undiscovered with `disc=0`).

## 5. Verdict: **REVISE** & smallest next experiment

- **Not `NO-GO`:** Real zero-violation gains occurred in `4/20` scenarios
  (`planner_seq_2wave_s41006` `1/2 → 2/2`, `ctrl_congestion_returners_s41013`
  `75 → 666 s` dual swap, `ctrl_cold_pad_3hop_s41011` `68 → 93 s`,
  `ctrl_cold_pad_settled_s41009` `84 → 103 s`), with `0` surveyor outage
  regressions, `0` missed reports, and `0` safety violations.
- **Not unconditional `GO`:** Small sample (`n=20`), `6` aborts (`4/20`
  `ABORT_OVERHEAD_EQUAL_MISSION`), `3/20` `SWAP_ONLY_EQUAL_MISSION`, minor
  standby-only outage increases (`+0.65`, CI `[-0.1, +1.75]`), and the `6`
  documented frozen-6J defects (including recharge-masked energy accounting).
- **Smallest justified next experiment (Phase 6L):** Fix cumulative positive
  energy accounting (`StepPhysicsCommand.delta_energy`), switch `_clear_path()`
  to exact `ChallengeAirspace.is_segment_in_authorized_union()`, decouple
  `auto_rth_on_all_done` from mandatory safety RTH, and ablate target-projected
  vs instantaneous `offset_points()` on this same 20-scenario pilot before any
  larger unseen benchmark. Keep `30000..30310` untouched.

## Limitations

Small hand-constructed development pilot (`n=20`, deterministic planar
simulator); bootstrap CIs reflect scenario selection variance only, not
population guarantees. Energy comparisons are invalid until Defect #4 is fixed.
No universal safety, endurance, connectivity, or novelty claims are made.

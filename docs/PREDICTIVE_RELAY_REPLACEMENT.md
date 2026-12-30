# AetherSwarm 2.0 predictive relay replacement | Phase 6J

Source branch `research/aetherswarm-v2-bridge-ablation` at
`8e2011886ab19ebf57306361ad7fcdba28272bdb`. New branch:
`research/aetherswarm-v2-predictive-relay`. Same Phase 6I safety core,
`preserve_idle_bridges=True`, `1200 s` sortie limit, `20 m` separation, speed,
and geofence rules. Reserved `final_test_reserved` seeds `30000..30310` were
**not** executed or inspected, and the policy was **not** tuned to the previous
128-scenario manifest. No novelty or universal safety claims are made.

## 1. Timing contract & audit findings

Audit of Phase 6I revealed three gaps:
1. `DynamicRelayManager.step()` estimated incumbent return time with
   straight-line `dist_gcs` and triggered eligibility at
   `return_time_s + 40.0 s` — only `20 - 4*idx` seconds before
   `SafetyAssessor`'s mandatory sortie RTH, too late for a grounded spare to
   launch and transit from `(-75, y)`.
2. `HandoffGuard._reserve()` excluded grounded spares (`not rec.is_airborne`),
   and an initial `spare.id in net.connected_uav_ids` check misclassified
   staging-pad spares (`40 m` from GCS) as airborne warm spares.
3. `HandoffGuard` previously used straight-line clearance only and did not
   release in-transit replacements if the incumbent failed/entered RTH.

Single non-double-counted timing contract (`HandoffTimingBudget` in
`src/ares_swarm/autonomy/handoff.py`):

- **Incumbent time before mandatory RTH trigger** (matching
  `SafetyAssessor.evaluate_rth_triggers()` portal-routed distance, margin,
  battery buffer, and `4.0 s * sorted_index` stagger; heuristic baseline, not
  a congestion guarantee):
  `rem_before_rth = min(rem_sortie, rem_battery, rem_horizon)`.
- **Disjoint sequential handoff duration:**
  `t_approach_s = ceil(route_dist / (speed_limit * dt)) * dt` (`0.0` if
  `<= 1.0 m`), `t_verify_s = handoff_verification_ticks * dt` (default `1`),
  `t_handoff_total_s = t_approach_s + t_verify_s`.
- **Predictive dispatch window:**
  `rem_before_rth <= t_handoff_total_s + predictive_lead_margin_s` (default
  `15.0 s`). Admission strictly requires `rem_before_rth > t_handoff_total_s`.
- **Spare coverage (disjoint intervals):**
  `t_spare_total_s = t_approach_s + t_verify_s + min_operational_time_s + t_ret_spare + m_sortie_spare`.
  Grounded `READY` spares inside staging (when `enable_predictive_handoff=True`
  and single-sortie relaunch is not prohibited) start with `spare_elapsed_s=0.0`
  and route via the corridor portal `(0.0, portal_y)` when crossing `x = 0`.
  Warm airborne spares are preferred before cold grounded spares.

Mandatory `SafetyAssessor` RTH always takes priority; if an incumbent becomes
unusable mid-approach, the in-transit predictive spare is released to
`Role.IDLE` + `StartRTHCommand` (`incumbent_lost_or_rth`).

## 2. Changes

- `src/ares_swarm/autonomy/handoff.py`: added `route_via_portal()`,
  `path_length()`, `HandoffTimingBudget`, `_is_eligible_cold_spare()`,
  `compute_timing_budget()`, `_clear_path()` (authorized union + segment
  midpoints + `>= min_separation_m` swept clearance on each leg while keeping
  `offset_points` at `min_sep + handoff_clearance_m`), and
  `evaluate_predictive_admission()`. Uses `rec.is_airborne` (not
  `net.connected_uav_ids`) to distinguish airborne warm vs grounded cold spares.
- `src/ares_swarm/autonomy/relay_manager.py`: added
  `enable_predictive_handoff: bool = False`,
  `predictive_lead_margin_s: float = 15.0`,
  `handoff_verification_ticks: int = 1`, `handoff_trace` lifecycle records
  (`DISPATCH` / `ARRIVAL` / `LINK_VERIFIED` / `SWAP` / `ABORT`), portal-guided
  approach steering, and pending-spare release on `incumbent_lost_or_rth`.
- `src/ares_swarm/simulation/scenario.py` & `runner.py`: added reversible
  `enable_predictive_handoff: bool = False` flag propagated into
  `DynamicRelayManager.config`.
- `scripts/run_predictive_handoff_eval.py`: 11-scenario paired reactive vs
  predictive evaluation harness.
- `tests/integration/test_predictive_relay.py` (`6` tests) & updated
  `tests/integration/test_handoff_stress.py` (`no_connected_idle_spare` reason
  reflecting the `rec.is_airborne` fix).

## 3. Planner-driven ground-spare demonstration (un-aged, `1200 s` sorties)

`planner_ground_spare` (`PLANNER_UNAGED_PERSISTENT`, 6 UAVs at
`(-75, 460..560)`, `far_persist` at `(220.0, 500.0)`,
`service_duration=1050.0`, no manual relay commands, no pre-aging):

- **Reactive:** `COMPLETE 1050.0`, `elig/rej/disp/comp/abort = 25/25/0/0/0`
  (`no_connected_idle_spare: 25`), `e2e_outage=0`, `max_s=1175.0 s`, `6/6`
  grounded, `violations={}`.
- **Predictive:** `COMPLETE 1050.0`, `post_handoff_progress_s=49.0`,
  `elig/rej/disp/comp/abort = 34/33/1/1/0`
  (`chain_not_active: 17`, `approach_path_blocked: 8`,
  `insufficient_lead_time: 8`), `e2e_outage=0`, `min_swept_all_m=20.0`,
  `min_swept_airborne_m=20.0050`, `geofence=0`, `max_s=1175.0 s`, `6/6`
  grounded, `violations={}`.
- **Exact trace:**
  - `t=1107` `DISPATCH`: `uav_4` (`rem_before_rth_s=60.23`) ← grounded `uav_5`
    from `(-75.0, 540.0)`, `first_waypoint=(0.0, 521.0)` → station
    `(146.25, 521.0)` (`t_approach_s=45.0`, `t_verify_s=1.0`).
  - `t=1153` `ARRIVAL` → `LINK_VERIFIED` (actual Gamma + `_egress`) → `SWAP`
    (`uav_4` released to `StartRTHCommand`).
  - `t=1197` `uav_4` `UAV_LANDED` at `(-75.0, 520.0)` (`far_persist` deferred
    shortly after swap during upstream rotation; `uav_4` recharged at `t=1498`,
    re-deployed at `t=1499` to `(72.5, 500.0)`, task completed, `uav_4` landed
    `t=1726`).

## 4. Paired reactive vs predictive suite (`scripts/run_predictive_handoff_eval.py`)

All `22` runs recorded `geofence=0`, `min_swept_all_m = 20.0`,
`max_sortie_s <= 1183.0 s`, and `violations={}`:

| Scenario | Kind | Policy | `status` | `prog` (`post`) | `e2e_out/elig` | `disp/comp/abort` | Rejection / abort reasons | `swap` / `inc_land` | `gnd` |
|---|---|---|---|---:|---:|---:|---|---|---:|
| `planner_ground_spare` | `PLANNER_UNAGED_PERSISTENT` | reactive | `COMPLETE` | 1050 (`0`) | 0/1472 | 0/0/0 | `no_connected_idle_spare: 25` | — | 6/6 |
| `planner_ground_spare` | `PLANNER_UNAGED_PERSISTENT` | **predictive** | `COMPLETE` | 1050 (`49`) | 0/1472 | **1/1/0** | `chain_not_active: 17`, `approach_path_blocked: 8`, `insufficient_lead_time: 8` | `[1153]` / `1197, 1726` | 6/6 |
| `persistent_warm` | `SYNTHETIC_PERSISTENT_TASK` | reactive | `DEFERRED` | 53 (`30`) | 0/163 | 1/1/0 | `no_connected_idle_spare: 6` | `[1128]` / `1165` | 4/4 |
| `persistent_warm` | `SYNTHETIC_PERSISTENT_TASK` | **predictive** | `DEFERRED` | 53 (`34`) | 0/163 | **1/1/0** | `approach_path_blocked: 9`, `no_connected_idle_spare: 6` | `[1124]` / `1161` | 4/4 |
| `persistent_cold_pad` | `SYNTHETIC_PERSISTENT_TASK` | reactive | `DEFERRED` | 34 (`0`) | 0/144 | 0/0/0 | `no_connected_idle_spare: 16` | — | 4/4 |
| `persistent_cold_pad` | `SYNTHETIC_PERSISTENT_TASK` | predictive | `DEFERRED` | 34 (`0`) | 0/144 | 1/0/1 | `approach_path_blocked: 7`, `no_connected_idle_spare: 16`; abort `rf_margin_exceeded: 1` | — | 4/4 |
| `persistent_cold_pad_settled` | `SYNTHETIC_PERSISTENT_TASK` | reactive | `DEFERRED` | 84 (`0`) | 0/194 | 0/0/0 | `no_connected_idle_spare: 16` | — | 4/4 |
| `persistent_cold_pad_settled` | `SYNTHETIC_PERSISTENT_TASK` | **predictive** | `DEFERRED` | **103** (`33`) | 0/214 | **1/1/0** | `no_connected_idle_spare: 6` | `[1125]` / `1162` | 4/4 |
| `persistent_no_spare` | `SYNTHETIC_PERSISTENT_TASK` | reactive / pred | `DEFERRED` | 34 (`0`) | 0/144 | 0/0/0 | `no_connected_idle_spare: 16` | — | 3/3 |
| `persistent_insufficient_reserve` | `SYNTHETIC_PERSISTENT_TASK` | reactive | `DEFERRED` | 84 (`0`) | 0/194 | 0/0/0 | `no_connected_idle_spare: 16` | — | 4/4 |
| `persistent_insufficient_reserve` | `SYNTHETIC_PERSISTENT_TASK` | predictive | `DEFERRED` | 84 (`0`) | 0/194 | 0/0/0 | `insufficient_lead_time: 45`, `insufficient_spare_reserve: 30` | — | 4/4 |
| `persistent_relay_failure` | `SYNTHETIC_PERSISTENT_TASK` | reactive | `DEFERRED` | 4 (`0`) | 16/116 | 0/0/0 | — | — | 3/4 |
| `persistent_relay_failure` | `SYNTHETIC_PERSISTENT_TASK` | predictive | `DEFERRED` | 4 (`0`) | 16/116 | 1/0/1 | `approach_path_blocked: 7`; abort `rf_margin_exceeded: 1` | — | 3/4 |
| `persistent_blocked_route` | `SYNTHETIC_PERSISTENT_TASK` | reactive | `DEFERRED` | 76 (`0`) | 0/187 | 0/0/0 | `no_connected_idle_spare: 8` | — | 6/6 |
| `persistent_blocked_route` | `SYNTHETIC_PERSISTENT_TASK` | predictive | `DEFERRED` | 76 (`0`) | 0/187 | 0/0/0 | `insufficient_lead_time: 45`, `approach_path_blocked: 30` | — | 6/6 |
| `pre_aged_complete` | `SYNTHETIC_PRE_AGED` | reactive / pred | `DEFERRED` | 275 (`268`) | 0/385 | 1/1/0 | — | `[162]` / `199` | 4/4 |
| `pre_aged_abort` | `SYNTHETIC_PRE_AGED` | reactive / pred | `DEFERRED` | 18 (`0`) | 0/130 | 1/0/1 | `no_connected_idle_spare: 13`; abort `replacement_aborted: 1` | — | 3/4 |
| `pre_aged_shared_station_reject` | `SYNTHETIC_PRE_AGED` | reactive / pred | `DEFERRED` | 18 (`0`) | 246/376 | 0/0/0 | `shared_station: 16` | — | 4/4 |

- **3 historical seeds (`42`, `2026`, `5001`):** identical under `reactive` and
  `predictive` (`5/10` / `0` outage / `1178 s`, `4/10` / `0` outage / `1168 s`,
  `2/10` / `8` outage / `1193 s`, `0` violations, only `chain_not_active`
  rejections).

## 5. `all_done` with undiscovered hidden POIs

`MissionRunner.step()` computes `all_done` strictly from materialized tasks in
`snap_post_prog.tasks`. `DiscoveryManager` holds undiscovered `hidden_pois`
outside `snapshot.tasks` so neither the planner nor `auto_rth` peeks at
undiscovered POI coordinates, count, or existence. Making `all_done` wait on
`total_discoveries < total_hidden_pois` would leak oracle knowledge of hidden
POI count; keeping materialized-task `all_done` avoids leakage while Phase 6I's
fix stops grounded `READY` pad loops and airborne return sweeps can still
discover POIs encountered along the path (`test_hidden_poi_all_done_does_not_leak_undiscovered_tasks`).

## Trade-offs & unresolved risks

- **Moving downstream endpoints:** `persistent_cold_pad` shows that a ground
  spare launched while the surveyor is still moving can abort cleanly with
  `rf_margin_exceeded` (wasting a brief sortie) because the station uses
  instantaneous positions, not predicted surveyor arrival.
- **No multi-UAV congestion forecast:** `rem_before_rth` uses baseline
  `SafetyAssessor` portal-route time + margin + stagger, not dynamic queue
  delay. Correlated simultaneous RTHs or cross-corridor bypasses (Phase 6I
  `s20040`/`s20060`) remain unmodeled.
- **Default stays `False`:** `enable_predictive_handoff` defaults to `False` so
  existing reactive baselines remain reproducible; opt in explicitly.
- **Shared stations & failed relays:** multi-surveyor trunk relays remain
  honestly rejected (`shared_station`), and hardware relay loss is not masked.
- Results apply only to the deterministic planar simulator and evaluated
  scenarios — no universal safety, endurance, connectivity, or novelty claims.

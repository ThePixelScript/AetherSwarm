# AetherSwarm 2.0 research baseline | Phase 6A

**Verdict A.** The occupied-station gate prevents a safe make-before-break swap.
With a nearby spare, the swap occurred five seconds **after** the incumbent began
returning home. With a spare on the pad, the request stayed pending until teardown.
The experiment supports feasibility analysis. It does not establish an inevitable
radio outage or explain every unfinished mission.

Source `origin/main` at `61569b86af60dfe73804a059e1511450cf0ffdbe`,
tree `b3fdbb85cd65c37cfaa3a62daf90a9cba84c5091`. The isolated shallow worktree
was populated from GitHub Git objects and matching local blobs. Both object
IDs were checked. Production code, constraints and tracked inputs are unchanged.

## Reproduction

Windows, CPython 3.12.14, pytest 9.1.1, NumPy 2.5.3, NetworkX 3.6.1, PyYAML 6.0.3.
Use a fresh checkout with these dependencies. Run from the project root in PowerShell.
Use a fresh sibling output directory on each run. The research script and its
tests are on the research branch only.

```powershell
$env:PYTHONPATH = (Resolve-Path src).Path
pytest -q
python -m pytest -q
python -m compileall -q src tests scripts
git diff --check
python scripts/generate_scenario.py --seed 2026 --final-profile --no-run --output-scenario ../final2026.yaml
python scripts/audit_physical_readiness.py --scenario scenarios/random_seed_2026.yaml --ticks 1700 --output ../audit1700.json
python scripts/audit_physical_readiness.py --scenario ../final2026.yaml --ticks 1700 --output ../auditFinal1700.json
python scripts/audit_relay_handoff.py --trace-dir ../audit6a --missions scenarios/random_seed_42.yaml scenarios/random_seed_2026.yaml scenarios/random_seed_5001.yaml ../final2026.yaml
pytest -q tests/integration/test_relay_handoff_baseline.py
```

Run the following **only in a separate fresh test copy** to reproduce the
fixture-dependent suite result. The legacy generator creates an ignored file.
Some existing tests also regenerate seed 2026 in the scenarios and Webots data
directories. On Windows these rewrites changed LF to CRLF only. Verify hashes
before benchmarking and keep generated files out of commits.

```powershell
$env:PYTHONPATH = (Resolve-Path src).Path
python scripts/generate_random_scenario.py --seed 2026 --output results/random/random_seed_2026.yaml
pytest -q
```

| Suite | Clean pytest | Clean python -m pytest | pytest with legacy fixture |
|---|---:|---:|---:|
| Source | 460 pass, 3 fail | 460 pass, 3 fail | 463 pass |
| Phase 6A | 464 pass, 3 fail | 464 pass, 3 fail | 467 pass |

Compilation and whitespace checks passed. All three failures are `FileNotFoundError`
in `tests/safety/test_geofence_enforcement.py` at lines 66, 397 and 420
(tests A, K and L). The README's 463 passes require preparation here. No tests
were skipped or marked expected failures. The three new `test_known_defect_*`
tests assert observed faulty behavior and should be revisited after a fix.
The fourth checks endpoint geometry.

## Scenario provenance

SHA-256 over YAML bytes with LF line endings. The first three match the Git blobs'
contents. The generator's legacy test fixture is a different input.

| Input | SHA-256 |
|---|---|
| `scenarios/random_seed_42.yaml` | `06256c75cb8377a5eb983591738a46304d95749a19f123d21cf682f9be39fcf4` |
| `scenarios/random_seed_2026.yaml` | `9ea26f20ca946fbff42995a600301d4584ea20cf9c6d16647bbae9890044d472` |
| `scenarios/random_seed_5001.yaml` | `5dce3883e2032a082e40a898c5016d792d2960bd11ad8f8520ea09e8231ddf5f` |
| Generated `final2026.yaml` | `3f1bec75313ba0bab787563f29c453cb5bcbc8c46d0f34b7608a059d38b25c81` |
| Legacy test fixture | `e29e8ed26fbb5ee899d55e08d966b0b3c63b5b8fdf1e76a65c2dc385c3a71828` |

Every committed random scenario has ten known tasks and zero hidden POIs.
The README labels the committed 2026 file as final-profile and its example
would overwrite that file. Generating separately yielded five known and five
hidden. At tick 2700 the runner had four completions among five materialized
tasks, zero hidden discoveries, four reports, zero misses and 2700/2700 connected
ticks. This is 4/10 of the configured POIs. Both 2026 inputs independently
passed the documented **1700/1700** post-step check, with 3/10 and 4/5
materialized tasks complete respectively at that point.

## Committed missions

Each run used the YAML seed and 2700 one-second `MissionRunner.step()` calls.
Gamma was recomputed from each post-step snapshot. Following the readiness
audit, a tick passes when every active UAV outside LANDED and RECHARGING has
a GCS route. This includes READY aircraft and passes vacuously when none are
eligible. Empty ticks are disclosed below. Connectivity alone says little
about task progress. Mission metrics were aggregated with zero additional steps.

| Seed | Tasks | Connected | Empty | Longest gap | Delivered / missed | Min m | Swaps / failed dispatches | Ready / charging |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 42 | 6/10 | 2700/2700 | 135 | 0 s | 6 / 0 | 20.004999 | 0 / 0 | 3 / 5 |
| 2026 | 3/10 | 2700/2700 | 201 | 0 s | 3 / 0 | 19.999999005 | 0 / 2 | 0 / 8 |
| 5001 | 0/10 | 2679/2700 | 215 | 20 s | 0 / 0 | 20.004999 | 0 / 1 | 4 / 4 |

All eight UAVs ended grounded in staging in each mission. No report was
generated on seed 5001. Its `uav_3` lost the GCS route during RTH at post-step
tick 1426 and 1428-1447 inclusive. The other tick references below use the
zero-based decision time `t`. The matching post-step snapshot is `t + 1`.

| Seed | Geofence | Separation | Physics speed | Position speed | Peak displacement / s | Endurance | Longest sortie | Battery exhaustion |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 42 | 0 | 0 | 0 | 11 | 5.788 m/s | 0 | 698 s | 0 |
| 2026 | 0 | 0 | 0 | 4 | 5.939 m/s | 0 | 1164 s | 0 |
| 5001 | 0 | 0 | 0 | 4 | 5.664 m/s | 0 | 1164 s | 0 |

Safety counts use `SafetyAssessor`. Seed 2026 dipped about one micrometre
below 20 m within the assessor's tolerance. Speed counts use a 0.000001 m/s
tolerance. All 19 excess snapshot displacements coincided with landing events.
No applied physics velocity exceeded 5 m/s. `RTHRouter` accepts arrival within
1 m and `StateStore` snaps the UAV to its pad on `CompleteRTHCommand`.
The resulting position discontinuity matters for trace consumers.

A swap requires an applied `HandoffRelayCommand`. The manager has no failed
handoff metric. Count each distinct pending dispatch that ended without a
swap, including retries and cancellations. No dispatch was pending at the end,
no swap was rejected and the chain failure counter stayed zero. Requests that
never acquired a candidate or vanished within a single step are outside this
measure. Inspect `chains` and `events` in the corresponding JSONL files.

- 2026, `chain_poi_06` slot 1. The incumbent was already returning at 2632.
  `uav_2` started RTH at 2652, `uav_1` replaced it as the candidate and the
  surveyor returned at 2659. The closest observed station distances were
  23.40 and 83.32 m.
- 5001, `chain_poi_04` slot 0. Dispatch at 1365 ended when the chain was torn
  down at 1366. The spare was 93.60 m away after dispatch. These mission
  cancellations alone do not demonstrate the 1 m contradiction.

## Controlled handoff

`experiment()` runs the actual runner from tick zero for 1800 s. Initial
role and task commands go through `StateStore`. Chain registration at 1050
isolates relay management from allocation. No snapshot, flight clock, energy,
link or safety result is edited. The four aircraft depart from staging using
normal sequencing, kinematics, geofence, separation and automatic RTH. The
planner uses 0.95 of 100 m. Speed is 5 m/s, separation 20 m and sortie limit
1200 s. The manager checks actual Gamma links at handoff.

The established chain is GCS (-75,500), U (15,500), I (105,500) and surveyor
D (195,500), with 90 m hops. P is the only spare. JSONL records from 1050
through 1799 contain post-step coordinates, targets, distances, active links,
GCS membership, chain membership, pending requests, events, interventions,
rejections, remaining sortie time, battery and RTH. Distances use horizontal
metres. Decision logic reads the pre-motion state.

### Nearby spare, `warm.jsonl`

P flies to (105,540) at 950 and becomes idle at 1000. The incumbent's 180 m
return needs 36 s. Its battery is above 6000 at dispatch. Endurance triggers
the request at 36 + 40 s remaining, well before the battery threshold.

| t | Observation |
|---:|---|
| 1124 | Manager dispatches P with 76 s left on I. The chain enters HANDOFF. |
| 1127 | P is 20.005 m from I. Both P-U and P-D links are active at 92.197 m. |
| 1127-1139 | One truncation and 12 detours against I. Minimum P-I distance 20.004999 m. No swap. |
| 1140 | With 60 s left, safety starts RTH and releases I before relay management. P-U is 101.228 m after movement. |
| 1144-1145 | P reaches the vacated station. The next step applies the swap, then rejects a duplicate release because I is already IDLE. |
| 1153 | The upstream relay also needs rotation. The planner defers the task and tears down the chain. |

`autonomy/relay_manager.py` lines 665-707 and 775-820 require arrival within
1 m before link verification and swap. While I occupies the station, that
distance is also P-I separation. The 20 m exclusion makes acceptance impossible.
`simulation/runner.py` lines 478-528 apply safety RTH before manager decisions.
The pending branch checks for failed or inactive incumbents and allows a late
swap while I is still active in RTH. D stayed connected through this episode.
A recorded swap therefore does not certify role continuity. No physics override
was used. The separate landing displacement issue also occurs later in these
controls (warm at 1194 and 1772, pad at 1181, 1757 and 1765).

The existing `test_handoff_arrival_and_atomic_swap` in
`tests/test_relay_handoff_continuity.py` places both UAVs at the same point
using a constructed snapshot. The single-relay compatibility fixture does not
enable separation. Those tests exercise different conditions.

### Pad spare, `pad.jsonl`

With P left at (-75,540), the same trigger occurs at 1124. Even straight-line
flight needs over 36 s versus 16 s before I starts RTH. P reaches the station
at 1164, after U starts RTH at 1161. U-P is already 103.25 m. At 1181 P is
at the station without a GCS route, and D is at the corridor entrance.
HANDOFF persists through 1740, then teardown at 1741 cancels it without a swap.
Transit time and departing neighbors confound this case. The nearby-spare
experiment isolates the occupied-station contradiction.

## Endpoint feasibility

For endpoints (-s,0) and (s,0), incumbent (0,0) and spare (x,y), the larger
squared link length is `s^2 + x^2 + y^2 + 2s|x|`. With `x^2 + y^2 >= 400`
its minimum is `s^2 + 400` at (0,+/-20). Therefore `s_max = sqrt(R^2 - 400)`,
92.870878 m for R=95 and 97.979590 m for R=100.

The independent 1 cm scan on the perpendicular bisector gives the following
largest positive feasible offsets in metres. Each interval starts at 20 m.
Reflection gives the negative offsets. All ten decisions agree with the bound.

| Hop s (m) | R=95 | R=100 |
|---:|---:|---:|
| 80 | 51.23 | 60.00 |
| 90 | 30.41 | 43.58 |
| 95 | none | 31.22 |
| 98 | none | none |
| 100 | none | none |

At 98 m the best link is about 100.020 m, already outside hard range.
These are static endpoints. No continuous path, simultaneous departure,
timing, other-aircraft clearance or robust RF margin has been certified.

## Additional defects and limits

- **Ingress livelock.** In `random_seed_5001.jsonl`, filter separation events
  for `uav_1` against `uav_5`. At 572-1365 there are 794 consecutive DETOUR
  events. The target (0,500) lies only 7.60 m from the relay at (5.82,504.88).
  The surveyor keeps moving without crossing the entrance. Replanning ends
  the attempt at 1366. This implicates the actual corridor target and safety
  interaction, without assuming that a standalone ingress coordinator ran.
- **Recharge loop.** In the same trace inspect `uav_6` at 1712, 2014, 2316
  and 2618. It reaches READY at (-75,530), full battery 4200, with 1141 s
  retained from the last sortie. Each following tick starts RTH and lands
  without moving, followed by another 300 s charge. The idle recycling check
  in `simulation/runner.py` lines 708-744 uses distance from GCS above 15 m
  and remaining time below 300 s even for a grounded READY aircraft.
  `SafetyAssessor` resets the duration on takeoff. From 1700 onward at most
  five are READY together. At 1800 the planner rejected all ten tasks for
  `uav_1` for insufficient relays (minimum six relays plus a surveyor).
  Range and fleet size also constrain completion. Charging itself completes.
- **Failed relay.** In `failure.jsonl` the separate `FailUAVCommand` at 1110
  removes I with P on the pad. `relay_manager.py` lines 709-744 immediately
  credit one chain recovery and replace the ID. P is 179.51 m away and D
  is disconnected. Replanning tears down the chain at 1119 after ten missed
  checks. D lacks a route at 1110-1129 and 1136-1146. The failed airframe
  remains a static obstacle. P never comes within 20 m of the station.
  The assessor classifies the inactive airframe as landed outside staging
  (690 geofence records and one landing-location record). This explicit
  failure injection is separate from both endurance cases.

These deterministic simulation results cover three historical seeds, one
generated profile and controlled configurations. They establish a baseline
for design work only. Mission completion comparisons must account for the
independent ingress, recharge, recovery and landing issues. No Phase 6B
algorithm or production change is included in that commit.

## Phase 6B follow-up | Single relay rotation

The results above describe the historical tree. This comparison uses Phase 6A
commit `9552fa10c44bdbf55ed98f3e57b3d0375b23a634` and the same three YAML
hashes, control inputs, clocks and post-step Gamma observations on both versions.

### Reproduction

Geofence tests A, K and L now build the original five-UAV input in memory
using `scripts/generate_random_scenario.py` with seed 2026 and its defaults.
This is the generator behind the ignored fixture above. The eight-UAV
benchmark with the same seed has different semantics. Fresh-interpreter tests
now run from this checkout's src directory. With PYTHONPATH unset they had
picked up a different editable checkout and failed its telemetry import.
Each pytest command passed 478 tests in its own clean index export with
PYTHONPATH unset and without the ignored YAML.

Run the two pytest commands, compileall and diff check from the reproduction
section. For a matched comparison, run the current audit script against each
source tree in a fresh Python process from the Phase 6B root.

```powershell
git archive --format=zip -o ../source6a.zip 9552fa10c44bdbf55ed98f3e57b3d0375b23a634
python -m zipfile -e ../source6a.zip ../source6a
$missions = 'scenarios/random_seed_42.yaml','scenarios/random_seed_2026.yaml','scenarios/random_seed_5001.yaml'
$env:PYTHONPATH = (Resolve-Path ../source6a/src).Path
python scripts/audit_relay_handoff.py --trace-dir ../before6b --missions @missions
$env:PYTHONPATH = (Resolve-Path src).Path
python scripts/audit_relay_handoff.py --trace-dir ../after6b --missions @missions
```

### Admission and release

With separation enabled, consider one unshared station on a registered active
chain. Require a connected airborne idle spare inside the convex arena.
Sample the two normals through the measured incumbent perpendicular to the
line between its measured neighbours. Rank valid choices by transit distance,
ID and coordinates. In `RelayManagementConfig`, `handoff_clearance_m` adds
1 m to the 20 m minimum by default. `handoff_rf_margin_m` subtracts 5 m
from hard range, capped at 95% of hard range. Both margins are configurable.

Check a straight approach against current peers including failed airframes.
Budget transit, lane return, safety stagger and energy for both aircraft
with 60 s additional service for the spare. Recheck each tick. Require a
fresh Gamma chain and both actual replacement edges active with positive
estimated PDR at arrival within 1 m. Abort on lost required links or reserves.
Before release, replay RTH in an isolated state with separation, geofence,
kinematics and lane routing. Check both participants against moving and parked
peers through landing. Future replans, link changes and departures are unknown.
The live runner retains safety authority. A failed incumbent prompts replanning.
A dispatch earns no recovery credit. Standalone legacy mappings lack the path
needed to authorize rotation. Two samples can miss feasible alternatives.

### Measured controls

Ticks are zero-based. Offline counts cover D during ticks 1050-1799.
Service is out of 200 s. No control completed a task or enabled detection.
All produced zero detections and reports. Landing refers to I's first return.

| Control | 6A to 6B swap | RTH start / landing, 6A to 6B | D offline | Service (s) |
|---|---|---|---:|---:|
| Warm | 1145 to 1128 | 1140 / 1175 to 1128 / 1166 | 0 to 0 | 150 to 159 |
| Pad | none in either | 1140 / 1181 to 1140 / 1175 | 0 to 1 | 35 to 159 |
| Failure at 1110 | false recovery to no credit | failed in place | 31 to 36 | 5 to 4 |

Warm dispatch at 1124 moved P to (105,521). At the end of 1127 both
Gamma edges measured 92.418 m and U had its 90 m GCS link. The swap
preceded release and RTH within tick 1128. During 1124-1166 the closest
I-P distance was 21 m and the minimum across moving pairs was 20.004999 m.
The pad spare was outside the supported approach area and over 180 m away
with 16 s to the safety trigger. No dispatch occurred. In the failure case
the assessor still reports 690 geofence records and one landing-location
record for the inactive aircraft. Longer disconnection remains a cost.

### Full missions

Both versions matched on the first four result columns. Empty fleet ticks
count as connected under the existing convention. The last three columns
show Phase 6B only. All eight aircraft finished grounded in every run.

| Seed | Connected / 2700 | Longest gap (s) | Tasks / 10 | Detected / delivered / missed | Empty | Airborne minimum (m) | Including parked (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| 42 | 2700 | 0 | 6 | 6 / 6 / 0 | 135 | 19.9999990 | 19.746 |
| 2026 | 2700 | 0 | 3 | 3 / 3 / 0 | 217 | 19.9999980 | 19.480 |
| 5001 | 2679 | 20 | 0 | 0 / 0 / 0 | 0 | 20.0049990 | 14.296 |

No benchmark swapped. Dispatch counts fell from 0/2/1 to 0/0/0.
The assessor recorded zero separation, geofence, endurance or battery
violations. Applied physics velocities stayed within 5 m/s. Landing snaps
still produced 11/3/3 larger snapshot jumps. The separate warm control
showed a similar 5.09 m step. The tests use 1e-6 m and 1e-6 m/s tolerances,
with a separate 1 m landing residual. Swept minima use linear physics
segments before landing snaps. Airborne pairs include landing aircraft.
The broader check includes every moving aircraft against all peers.
Seed 2026 fell about 2e-6 m below 20 m between ticks on **both** versions,
outside the test tolerance. Stage-1 exempts parked aircraft. Seed 5001's
minimum including parked fell from 19.825 m to 14.296 m as returning
`uav_1` passed READY `uav_2` at 1384. The ingress detours at 572-1365 and
idle recharge loop (`uav_6` READY at 1715, 2017, 2319 and 2621) persist.
The controlled warm swap demonstrates a limited simulation result. It gives
no general safety assurance or full-mission completion improvement.

## Phase 6C | Baseline reliability

Source `2723ecf6ecf2377d6d9652348c4115384ca169da`. To repeat the paired
runs, use the Phase 6B reproduction block with that SHA, fresh sibling paths
and the Phase 6C audit script for both trees. The three YAML hashes above
are unchanged. Both pytest commands passed 483 tests each in separate clean index
exports without the legacy fixture or a PYTHONPATH override. Compilation
and whitespace checks passed. Traces stay outside Git.

### Measurements

Each row gives **6B to 6C**. The denominator counts post-step ticks with at
least one active aircraft marked airborne by the safety assessor. All such
aircraft must have Gamma routes to count the tick as connected. An empty
tick ends an outage and is excluded. Each run lasted 2700 one-second ticks.

| Seed | Connected / airborne | Empty | Longest outage (s) | Tasks / 10 | Detections / delivered / missed |
|---|---|---|---|---|---|
| 42 | 1936/1936 to 1941/1941 | 764 to 759 | 0 to 0 | 6 to 6 | 6/6/0 to 6/6/0 |
| 2026 | 2403/2403 to 2050/2063 | 297 to 637 | 0 to 12 | 3 to 5 | 3/3/0 to 5/5/0 |
| 5001 | 1229/1250 to 2165/2165 | 1450 to 535 | 20 to 0 | 0 to 2 | 0/0/0 to 2/2/0 |

| Seed | Swept airborne (m) | Including parked (m) | Peak landing step (m) | Steps over 5 m | Max sortie (s) |
|---|---|---|---|---|---|
| 42 | 19.9999990 to 20.0000000 | 19.746 to 20 | 5.788 to 5 | 11 to 0 | 698 to 698 |
| 2026 | 19.9999980 to 20.0000000 | 19.480 to 20 | 5.939 to 5 | 3 to 0 | 1163 to 1161 |
| 5001 | 20.0049990 to 20.0000000 | 14.296 to 20 | 5.664 to 5 | 3 to 0 | 1166 to 1168 |

Peak physics velocity was 5 m/s throughout. Consecutive-position peaks
equaled the landing peaks. No post-physics landing displacement remained.
All six runs had zero assessor violations, handoff attempts, swaps, verified
recoveries or deadline misses. All eight finished grounded at base per run.
Phase 6C READY/recharging counts were 3/5, 0/7 and 1/7. On 2026, the eighth
aircraft retained ACTIVE status on its original pad after release at 2637.
It never took off after the charge at 2513. **Connectivity regressed on
2026.** After simultaneous returns at 2181, `uav_3` lost Gamma at 2202 and
2205-2216. Guaranteeing coverage during fleet withdrawal would require
coordinating returns under competing reserves, outside this change.

### Causes and bounds

- Completion rewrote position after a 1 m arrival check. Only physics now
  moves the UAV. RTH requires arrival within 1e-9 m. Speed comparisons use
  1e-6 m/s for floating point noise. Linear relative-motion projection on
  2026 step 1219 confirms 19.99999802587 m for UAVs 4 and 5. Repeated 1e-6 m
  slack could accumulate. Slack now comes only from the existing 5 mm
  planning buffer. There is no sub-20 m acceptance for initially valid pairs.
- Sweeps include landing segments before lifecycle updates. The broader
  measure compares moving aircraft with every peer. Challenge airspace now
  treats parked peers as obstacles. Adjacent pads need the full 20 m but
  have no extra buffer. Obstacle checks alone stranded two returns in trial
  runs. Aligning laterally at the 25 m approach and separating duplicate
  clamped lanes resolved the observed cases. Narrow corridors with inadequate
  lane capacity and initially overlapping aircraft remain unsupported.
- Seed 5001's center portal was 7.60 m from a stationed relay. After 30 s
  blocked near the entrance, try the task side then the opposite side within
  corridor and RF limits. The timeout preserves a 27 s self-clearing case
  on 42. This is a benchmark-informed heuristic. UAV 1 crossed at 607 and
  completed poi_04 at 709. Interventions against UAV 5 over 572-1365 fell
  from 794 to 28. Idle recycling now requires an airborne record. UAV 6
  recharged at 1723 with 1152 s retained and flew again at 2248.
- A shared relay cannot move outside another chain's 5 m readiness radius.
  Release toward a task requires live chain edges and surveyor coverage by
  that chain or GCS. A departing unrelated relay had masked a coverage gap.

### Same controlled flights

- Warm dispatch at 1124 and verified swap at 1128 persist. D stayed online.
  Minimum swept clearance through first landing was 20.004999 m. Landing
  moved from 1166 to 1167 and displacement from 5.089 to 4.641 m. Service
  rose from 159 to 164 s. Pad dispatch remained infeasible, I landed at
  1175, D missed one tick and service rose from 159 to 170 s.
- Failure at 1110 still aborts service at 4 s. Keeping the surviving first
  hop stationary until direct contact or safety RTH cut D's outage from
  36 ticks to 16. At 180 m initial spacing with U fixed, D needs at least
  16 s at 5 m/s to reach 100 m. The failed airframe blocks the straight
  approach. Gamma restored D-U-GCS after 17 moves at 1126 and D-GCS at
  1146. U started RTH at 1147. Both landed. The aborted mission earns no
  recovery. Legacy recovery counters now require fresh active route edges.
- No control completed a task or generated detections or reports. The
  failure injection still produces 690 geofence records and one landing
  location record for the inactive airframe. These results cover the
  stated simulation cases only.

## Phase 6D | Return connectivity

Source `c663ec28c8c22ac1ec6fe472775f9a5ee0f88af0` on
`research/aetherswarm-v2-baseline-reliability`. New branch:
`research/aetherswarm-v2-return-connectivity`. Traces stay outside Git.
Scenario LF SHA-256 hashes match Phase 6A–6C. Both pytest commands passed
489 tests (`pytest -q` with `PYTHONPATH=src` and `python -m pytest -q`);
compilation and whitespace checks passed.

### Root cause (seed 2026 outage)

In Phase 6C, `chain_poi_10` was `FORMING` with surveyor `uav_1` and relays
`[uav_5, uav_6, uav_3, uav_7, uav_8]`. At tick 2181, `uav_6`
`(109.80, 505.94)` hit its mandatory sortie-limit RTH trigger (`76 s`
remaining vs `76.99 s` required including `20 s` margin and `20 s` stagger).
Three conditions combined to strand `uav_3` `(202.20, 508.90)`:

- `return_support` only activated for hardware-failed (`not active`) relays
  and only tracked the surveyor (`uav_1`, already within direct GCS range),
  not RTH-triggered teardowns or withdrawing relays (`uav_3`, `uav_6`).
- `teardown_chain` released `uav_5` `(17.40, 502.97)` — which had `790 s`
  sortie left, `93.9%` battery and a direct `92.45 m` GCS link — toward
  `(0, 500)`. Idle fleet recycling then sent `uav_3`, `uav_7` and `uav_8` to
  RTH at 2181 and `uav_5` at 2182 via `is_at_staging` (`< 15 m` from portal).
- `uav_6` and `uav_3` withdrew along diverging Y-lanes (`530` vs `470`).
  Their spacing exceeded `100 m` at post-step tick `2203` (`100.72 m`, `t=2202`)
  and ticks `2206..2217` (`100.004..105.91 m`, `t=2205..2216`) until `uav_3`
  reached direct GCS range (`99.02 m`) at `t=2217`.

Phase 6B had zero outages on seed 2026 only because it stalled at 3/10 tasks
on shorter `chain_poi_06`/`chain_poi_07` formations and never reached the
5-relay `chain_poi_10` geometry. Holding `uav_5` stationary at `(17.40, 502.97)`
was physically feasible without delaying mandatory RTH, violating separation,
or leaving the geofence.

### Changes

- `autonomy/relay_manager.py`: generalized `return_support` (with
  `_return_support_peers` and `_activate_return_support`) to hold one
  connected airborne relay outside staging when a chain degrades (including
  mandatory RTH) or exits, covering withdrawing chain peers until direct GCS
  contact or the relay's own mandatory RTH, whichever comes first.
- `core/state_store.py`: tracked `_ready_ground_positions` so releasing a
  never-departed `RELAY` (to `IDLE`) or task restores `SortieState.READY`
  instead of leaving `ACTIVE` on the pad.
- `safety/airspace.py` and `safety/safety_assessor.py`: added
  `FlightPhase.FAILED` for in-flight failed airframes (not `RTHState.COMPLETE`,
  `LANDED` or `RECHARGING`) so an in-arena failure stops sortie timing without
  recording a landing, crediting `sorties_completed`, or emitting spurious
  `GEOFENCE`/`LANDING_LOCATION` records. Union geofence exits (even for
  failed airframes) and genuine landings outside staging still violate.

### Measurements (6C to 6D)

| Seed | Connected / airborne | Empty | Outage intervals (post-step) | Tasks / 10 | Detections / delivered / missed |
|---|---|---|---|---|---|
| 42 | 1941/1941 to 1941/1941 | 759 to 759 | none to none | 6 to 6 | 6/6/0 to 6/6/0 |
| 2026 | 2050/2063 to 2070/2070 | 637 to 630 | `[2203], [2206..2217]` to none | 5 to 5 | 5/5/0 to 5/5/0 |
| 5001 | 2165/2165 to 2173/2173 | 535 to 527 | none to none | 2 to 2 | 2/2/0 to 2/2/0 |

| Seed | Swept airborne (m) | Including parked (m) | Peak speed (m/s) | Peak landing step / snap (m) | Max sortie (s) | Final states |
|---|---|---|---|---|---|---|
| 42 | 20.000000001 to 20.000000001 | 20 to 20 | 5.0 to 5.0 | 5.0 / 0.0 to 5.0 / 0.0 | 698 to 698 | `READY 3, RECHARGING 5` to `READY 3, RECHARGING 5` |
| 2026 | 20.0 to 20.0 | 20 to 20 | 5.0 to 5.0 | 5.0 / 0.0 to 5.0 / 0.0 | 1161 to 1161 | `RECHARGING 7, ACTIVE 1` to `RECHARGING 5, READY 3` |
| 5001 | 20.000000000002 to 20.000000000002 | 20 to 20 | 5.0 to 5.0 | 5.0 / 0.0 to 5.0 / 0.0 | 1168 to 1168 | `RECHARGING 7, READY 1` to `RECHARGING 8` |

All six runs had zero assessor violations and all eight aircraft grounded in
staging at tick 2700 (`uav_5` held `2181..2217` on seed 2026 and released with
`753 s` remaining; `uav_2` held `1367..1405` on seed 5001 and released with
`504 s` remaining). Seed 2026 `chain_failures` went `3 -> 2` and `recharges`
remained `17`; seed 5001 `recharges` went `9 -> 8`. Controlled flights:

- `warm`: swap at `1128`, `D` offline `0`, `progress_s` `164.0`, first `I`
  landing `1167` (second `1781 -> 1780`), swept `20.0` (airborne `20.005`),
  violations `{}`.
- `pad`: `U` held `return_support` until mandatory RTH at `1161`; `I` detoured
  around `U` and landed at `1183` (`1175 -> 1183`), `D` offline `1 -> 0`,
  `progress_s` `170.0 -> 162.0`, swept `20.0` (airborne `20.005`),
  violations `{}`.
- `failure`: `D` offline `16` (`1110..1125`), `progress_s` `4.0`, recoveries
  `0`, swept `20.0` (airborne `20.005`), violations
  `{GEOFENCE: 690, LANDING_LOCATION: 1} -> {}`.

### Limitations

- If no usable connected relay outside staging remains (e.g., all relays are
  failed or in mandatory RTH simultaneously), diverging Y-lanes during RTH can
  still sever inter-UAV links; mandatory RTH is never delayed.
- On seed 2026, `COMMUNICATION_REPLAN` still sends `StartRTHCommand` to a
  never-departed pad surveyor (`uav_1` at `t=2619`, previously also `uav_2` at
  `t=2637`), producing a zero-distance `UAV_LANDED`/`SORTIE_COMPLETED` event
  and 300 s recharge; `StartRTHCommand` semantics remain unchanged for unit
  test compatibility.
- These results cover the three tested seeds and three controlled cases only;
  they do not establish universal return connectivity or safety.

## Phase 6E | Generalization benchmark

See [GENERALIZATION_BENCHMARK.md](GENERALIZATION_BENCHMARK.md) for the
128-scenario paired Phase 6C vs 6D benchmark (4 spatial profiles x 4 fleet
sizes x 2 visibility profiles, `eval` + reserved `holdout`), exposed corridor
geofence / congestion endurance defects, and the Phase 6E pad-bound
`COMMUNICATION_REPLAN` zero-distance RTH fix (`scripts/benchmark_generalization.py`).

## Phase 6F | Safety & endurance

See [SAFETY_ENDURANCE_BENCHMARK.md](SAFETY_ENDURANCE_BENCHMARK.md) for the
exact segment geofence gating fix (`13143 -> 0` violations across the same
128-scenario manifest), `RTHRouter` backoff / urgent-RTH stall escape /
infeasibility reporting, `N=13` staging audit, and remaining endurance
deadlock trade-offs (`2149 -> 3665` across `14 -> 18` scenarios).

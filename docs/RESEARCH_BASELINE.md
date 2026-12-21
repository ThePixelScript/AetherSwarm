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
algorithm or production change is included.

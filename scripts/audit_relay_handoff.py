"""Evaluate the Phase 6A controls and unchanged mission inputs. Run from the repository root with src on PYTHONPATH."""
import argparse
import json
from collections import Counter
from hashlib import sha256
from itertools import combinations
from math import dist, sqrt
from pathlib import Path

from ares_swarm.core.commands import (
    AssignRelayRoleCommand, AssignTaskCommand, FailUAVCommand,
    HandoffRelayCommand, ReleaseRelayRoleCommand, StepPhysicsCommand,
)
from ares_swarm.core.enums import Role
from ares_swarm.safety.separation import min_continuous_separation
from ares_swarm.simulation.runner import MissionRunner


# XY metres. U is upstream, I the incumbent, D the surveyor, P the spare.
UPSTREAM, STATION, SURVEY, STANDBY = (15, 500), (105, 500), (195, 500), (105, 540)


def control_runner():
    return MissionRunner({
        "duration": 1800, "dt": 1, "speed_limit": 5, "min_separation_m": 20,
        "communication": {"max_range": 100},
        "enable_auto_rth": True, "return_by_mission_end": True,
        "arena": {"bounds_x": [0, 1000], "bounds_y": [0, 1000]},
        "challenge_profile": {
            "enabled": True, "enforce_sortie_limit": True, "max_sortie_duration_s": 1200,
            "enforce_separation": True, "enforce_geofence": True,
            "enable_relay_manager": True, "enable_connectivity_aware_planning": True,
            "airspace": {"enabled": True, "staging_pad_radius_m": 75,
                         "corridor_bounds_y": [400, 600]},
        },
        "uavs": [{"id": uid, "position": [-75, y], "battery_capacity": 7560}
                 for uid, y in zip("IUDP", [500, 520, 460, 540])],
        "tasks": [{"id": "survey", "position": SURVEY, "spawn_time": 1050, "service_duration": 200}],
    })


def experiment(case="warm", runner=None):
    """Fly from four legal pads. Script initial assignments only, never the handoff."""
    runner = runner or control_runner()
    manager = runner.relay_manager
    config = runner.connectivity_planner.config
    if config.comm_range_m * config.effective_range_factor != 95:
        raise RuntimeError("Expected a 95 m planning range")
    commands = {
        0: AssignRelayRoleCommand(0, "I", STATION, "D"),
        8: AssignRelayRoleCommand(8, "U", UPSTREAM, "D"),
        1050: AssignTaskCommand(1050, "D", "survey"),
    }
    if case == "warm":
        # Fly to standby under normal departure sequencing, then become available.
        commands[950] = AssignRelayRoleCommand(950, "P", STANDBY)
        commands[1000] = ReleaseRelayRoleCommand(1000, "P", Role.IDLE)
    elif case == "failure":  # Separate hardware-loss control with P still on its pad.
        commands[1110] = FailUAVCommand(1110, "I")
    elif case != "pad":
        raise ValueError(case)

    for t in range(runner.scenario.max_ticks):
        if t in commands:
            result = runner.state_store.apply([commands[t]])
            if result.rejected_commands:
                raise RuntimeError(result.rejected_commands)
        if t == 1050:
            manager.register_chain(
                chain_id="audit", relay_ids=["U", "I"], station_positions=[UPSTREAM, STATION],
                surveyor_id="D", task_id="survey", created_tick=t, created_time=t,
            )
        previous = runner.state_store.snapshot()
        step = runner.step()
        if t >= 1050:
            net = runner.comm_analyzer.analyze(step.snapshot)
            row = observation(runner, step, net)
            row["progress_s"] = step.snapshot.tasks["survey"].service_progress
            row["swept_m"], row["airborne_swept_m"] = swept_minimum(runner, previous, step)
            row["physics_peak_mps"] = max((dist((0, 0), c.new_velocity_xy)
                                           for c in step.applied_commands
                                           if isinstance(c, StepPhysicsCommand)), default=0)
            positions = row["xy"]
            row["links_m"] = {a + b: dist(positions[a], positions[b])
                              for a, b in ("UI", "ID", "UP", "PD", "IP")}
            row["station_m"] = {k: dist(positions[k], STATION) for k in "IP"}
            row["gcs_upstream_m"] = dist(positions["U"], step.snapshot.gcs_position)
            row["active_links"] = sorted(sorted((link.source_id, link.target_id))
                                         for link in net.network.links if link.active)
            row["recoveries"] = manager.relay_chain_recoveries
            row["violations"] = Counter(v.violation_type for v in runner.safety_assessor.report.violations)
            yield row


def swept_minimum(runner, previous, step):
    """Linear physics segments, excluding the separate landing snap and parked pairs."""
    starts = {k: u.position_xy for k, u in previous.uavs.items()}
    ends = dict(starts)
    for cmd in step.applied_commands:
        if isinstance(cmd, StepPhysicsCommand):
            ends[cmd.uav_id] = cmd.new_position_xy
    delta = {k: tuple(y - x for x, y in zip(starts[k], ends[k])) for k in starts}
    flying = {k for k, rec in runner.safety_assessor.report.uav_flight_records.items()
              if rec.is_airborne}
    flying.update(e.entity_id for e in step.events if e.event_type.name == "UAV_LANDED")
    moving, airborne = [], []
    for a, b in combinations(starts, 2):
        value = min_continuous_separation(starts[a], delta[a], starts[b], delta[b], 1)
        if any(delta[a]) or any(delta[b]):
            moving.append(value)
        if a in flying and b in flying:
            airborne.append(value)
    return min(moving, default=None), min(airborne, default=None)


def observation(runner, step, net):
    snap = step.snapshot
    records = runner.safety_assessor.report.uav_flight_records
    limit = runner.scenario.challenge_profile.max_sortie_duration_s
    return {
        "t": step.tick, "post_tick": snap.simulation_tick,
        "xy": {k: u.position_xy for k, u in snap.uavs.items()},
        "target": {k: u.target_position for k, u in snap.uavs.items()},
        "battery": {k: u.battery_energy for k, u in snap.uavs.items()},
        "remaining_s": {k: limit - rec.current_sortie_duration_s if rec.is_airborne else None
                        for k, rec in records.items()},
        "sortie_seconds": {k: rec.current_sortie_duration_s for k, rec in records.items()},
        "rth": {k: u.rth_state.name for k, u in snap.uavs.items()},
        "sortie": {k: u.sortie_state.name for k, u in snap.uavs.items()},
        "connected": sorted(net.connected_uav_ids),
        "chains": {k: {"state": c.status, "relays": list(c.relay_ids),
                       "pending": [dict(h) for h in c.pending_handoffs.values()]}
                   for k, c in runner.relay_manager.chains.items()},
        "swaps": [(cmd.uav_id, cmd.replacement_uav_id) for cmd in step.applied_commands
                  if isinstance(cmd, HandoffRelayCommand)],
        "events": [(e.event_type.name, e.entity_id, dict(e.payload)) for e in step.events],
        "rejections": [str(rej) for rej in step.rejected_commands],
    }


def benchmark(path, trace=None):
    """Run every tick, even if MissionRunner.run would stop early."""
    runner = MissionRunner(path)
    manager = runner.relay_manager
    previous = runner.initial_snapshot
    connected = longest = outage = empty = 0
    speed_errors = physics_errors = landing_jumps = swaps = 0
    peak_speed = physics_peak = landing_peak = landing_snap = 0.0
    swept = air_swept = float("inf")
    attempts = set()
    for _ in range(runner.scenario.max_ticks):
        step = runner.step()
        snap = step.snapshot
        net = runner.comm_analyzer.analyze(snap)
        eligible = {k for k, rec in runner.safety_assessor.report.uav_flight_records.items()
                    if rec.is_airborne and snap.uavs[k].active}
        missing = eligible.difference(net.connected_uav_ids)
        empty += not eligible
        connected += bool(eligible) and not missing
        outage = outage + 1 if missing else 0
        longest = max(longest, outage)
        landings = {e.entity_id for e in step.events if e.event_type.name == "UAV_LANDED"}
        ends = {}
        for cmd in step.applied_commands:
            if isinstance(cmd, StepPhysicsCommand):
                ends[cmd.uav_id] = cmd.new_position_xy
                velocity = dist((0, 0), cmd.new_velocity_xy)
                physics_peak = max(physics_peak, velocity)
                physics_errors += velocity > runner.scenario.speed_limit + 1e-6
        for uid, uav in snap.uavs.items():
            start = previous.uavs[uid].position_xy
            displacement = dist(start, uav.position_xy)
            if uid in landings:
                landing_peak = max(landing_peak, displacement)
                landing_snap = max(landing_snap, dist(ends.get(uid, start), uav.position_xy))
            speed = displacement / runner.scenario.dt
            speed_errors += speed > runner.scenario.speed_limit + 1e-6
            landing_jumps += uid in landings and speed > runner.scenario.speed_limit + 1e-6
            peak_speed = max(peak_speed, speed)
        minimum, air_minimum = swept_minimum(runner, previous, step)
        if air_minimum is not None:
            air_swept = min(air_swept, air_minimum)
        if minimum is not None:
            swept = min(swept, minimum)
        previous = snap
        swaps += sum(isinstance(cmd, HandoffRelayCommand) for cmd in step.applied_commands)
        # The manager has no failed-handoff counter. Count distinct dispatched pairs.
        for chain in manager.chains.values():
            for slot, h in chain.pending_handoffs.items():
                attempts.add((chain.chain_id, slot, h["start_tick"], h["replacement_id"]))
        for uid, h in manager._pending_single_handoffs.items():
            attempts.add((uid, h["start_time"], h["replacement_id"]))
        if trace:
            row = observation(runner, step, net)
            row.update(airborne=sorted(eligible), physics_end=ends, swept_m=minimum,
                       airborne_swept_m=air_minimum)
            print(json.dumps(row), file=trace)

    metrics = runner.run(max_ticks=0).metrics_report  # Aggregate the existing history only.
    safety = runner.safety_assessor.report
    return {
        "scenario": path.name, "sha256_lf": sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest(),
        "ticks": snap.simulation_tick, "connected": connected, "empty": empty, "longest_gap": longest,
        "complete": metrics.tasks_completed, "total": len(snap.tasks),
        "detections": metrics.total_detections, "swept_m": swept, "airborne_swept_m": air_swept,
        "delivered": metrics.reports_delivered, "misses": metrics.reports_deadline_exceeded,
        "min_m": safety.min_observed_separation_m, "separation": safety.separation_violations_count,
        "geofence": safety.geofence_violations_count, "speed": speed_errors, "peak_mps": peak_speed,
        "air_ticks": snap.simulation_tick - empty, "physics_peak_mps": physics_peak,
        "landing_peak_m": landing_peak, "landing_snap_m": landing_snap,
        "recoveries": manager.relay_chain_recoveries, "violations": Counter(v.violation_type for v in safety.violations),
        "landing_jumps": landing_jumps, "physics_speed": physics_errors,
        "endurance": safety.flight_duration_violations_count, "max_s": safety.max_observed_sortie_duration_s,
        "battery": safety.battery_exhaustions_count, "swaps": swaps, "pending_attempts": sorted(attempts),
        "open_at_end": sum(len(c.pending_handoffs) for c in manager.chains.values())
                       + len(manager._pending_single_handoffs),
        "rejected_swaps": sum(isinstance(rej.command, HandoffRelayCommand)
                              for step in runner.history for rej in step.rejected_commands),
        "chain_failures": manager.relay_chain_failures, "recharges": metrics.recharge_count,
        "final": Counter(u.sortie_state.name for u in snap.uavs.values()),
        "grounded_at_base": sum(runner.airspace.is_in_staging_area(u.position_xy)
                                and not safety.uav_flight_records[k].is_airborne
                                for k, u in snap.uavs.items()),
    }


def geometry():
    """Numerically search the perpendicular bisector at 1 cm resolution."""
    for radius in (95, 100):
        for spacing in (80, 90, 95, 98, 100):
            offsets = [cm / 100 for cm in range(2000, radius * 100 + 1)
                       if all(dist((0, cm / 100), (x, 0)) <= radius
                              for x in (-spacing, spacing))]
            yield {"radius": radius, "spacing": spacing,
                   "max_safe_offset": max(offsets, default=None),
                   "s_max": sqrt(radius**2 - 20**2)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace-dir", type=Path, help="New directory outside the repository")
    parser.add_argument("--missions", nargs="+", type=Path, help="YAML files to benchmark")
    args = parser.parse_args()
    if args.trace_dir:
        if args.trace_dir.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
            parser.error("Choose a trace directory outside the repository")
        args.trace_dir.mkdir(parents=True, exist_ok=False)
    for item in geometry():
        print(json.dumps(item))
    for case in ("warm", "pad", "failure"):
        rows = list(experiment(case))
        if args.trace_dir:
            with (args.trace_dir / f"{case}.jsonl").open("x", encoding="utf-8") as trace:
                for row in rows:
                    print(json.dumps(row), file=trace)
        print(json.dumps({
            "case": case, "progress_s": rows[-1]["progress_s"],
            "swept_m": min(r["swept_m"] for r in rows if r["swept_m"] is not None),
            "airborne_swept_m": min(r["airborne_swept_m"] for r in rows if r["airborne_swept_m"] is not None),
            "landings_I": [r["t"] for r in rows if any(e[:2] == ("UAV_LANDED", "I") for e in r["events"])],
            "reports": sum(e[0] == "TELEMETRY_DELIVERED" for r in rows for e in r["events"]),
            "detections": sum(e[0] == "POI_DETECTED" for r in rows for e in r["events"]),
            "dispatch": next((r["t"] for r in rows if r["chains"].get("audit", {}).get("pending")), None),
            "rth": next((r["t"] for r in rows if r["rth"]["I"] == "ACTIVE"), None),
            "swap": [r["t"] for r in rows if r["swaps"]],
            "survey_offline": [r["t"] for r in rows if "D" not in r["connected"]
                               and r["sortie"]["D"] not in ("LANDED", "RECHARGING")],
            "last_pending": max((r["t"] for r in rows if r["chains"].get("audit", {}).get("pending")),
                                default=None),
            "recoveries": rows[-1]["recoveries"], "violations": rows[-1]["violations"],
        }))
    for path in args.missions or []:
        if args.trace_dir:
            with (args.trace_dir / f"{path.stem}.jsonl").open("x", encoding="utf-8") as trace:
                result = benchmark(path, trace)
        else:
            result = benchmark(path)
        print(json.dumps(result))


if __name__ == "__main__":
    main()

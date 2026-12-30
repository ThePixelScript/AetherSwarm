"""Conservative two-point admission and predictive timing contract for relay rotation.

Timing contract (no double-counting; heuristic estimates, not universal guarantees):
- Incumbent remaining time before mandatory RTH trigger:
    rem_before_rth = min(
        max_sortie_s - inc_elapsed - (t_ret_inc + m_sortie_inc),
        (inc_battery - e_ret_inc_buffered) / idle_rate,
        (mission_duration - now) - (t_ret_inc + m_time_inc)   [if return_by_mission_end],
    )
  matching SafetyAssessor.evaluate_rth_triggers() portal-routed distance, margin,
  battery buffer, and deterministic UAV-index stagger. Unmodeled multi-UAV corridor
  congestion can exceed these baseline estimates.
- Replacement handoff duration (disjoint sequential intervals):
    t_approach_s = ceil(route_dist / (speed_limit * dt)) * dt   if route_dist > 1 m else 0
    t_verify_s   = verification_ticks * dt
    t_handoff_total_s = t_approach_s + t_verify_s
- Predictive dispatch window:
    rem_before_rth <= t_handoff_total_s + predictive_lead_margin_s
  Admission also strictly requires rem_before_rth > t_handoff_total_s so arrival,
  Gamma link verification, and swap are scheduled before mandatory incumbent RTH.
- Spare sortie/battery coverage (disjoint sequential intervals):
    t_spare_total_s = t_approach_s + t_verify_s + min_operational_time_s
                      + t_ret_spare + m_sortie_spare
  For a grounded READY spare (only eligible when enable_predictive_handoff=True
  and single-sortie relaunch is not prohibited), spare_elapsed_s starts at 0.0
  and its approach is routed via the corridor portal when crossing x = 0.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from math import ceil, dist, hypot, sqrt
from typing import TYPE_CHECKING

from ..core.commands import SetTargetPositionCommand
from ..core.enums import FailureState, Role, RTHState, SortieState
from ..core.simulator import SimulationEngine
from ..core.state_store import StateStore
from ..safety.geofence import GeofenceEnforcer
from ..safety.separation import SeparationEnforcer, min_continuous_separation

if TYPE_CHECKING:
    from ..core.models import StateSnapshot
    from ..interfaces.communication import NetworkAnalysis
    from ..safety.rth_router import RTHRouter
    from ..safety.safety_assessor import SafetyAssessor
    from ..simulation.scenario import ScenarioConfig
    from .relay_manager import RelayManagementConfig


def offset_points(upstream, incumbent, downstream, clearance):
    """Sample both normals through the incumbent, using measured positions."""
    dx, dy = (b - a for a, b in zip(upstream, downstream))
    length = hypot(dx, dy)
    if length > 1e-9:
        for sign in (1, -1):
            scale = sign * clearance / length
            yield incumbent[0] - scale * dy, incumbent[1] + scale * dx


def usable(uav) -> bool:
    return (uav is not None and uav.active and uav.failure_state == FailureState.NORMAL
            and uav.rth_state == RTHState.NONE
            and uav.sortie_state in (SortieState.ACTIVE, SortieState.READY))


def route_via_portal(
    start: tuple[float, float],
    goal: tuple[float, float],
    airspace,
    gcs_position: tuple[float, float],
    max_portal_range_m: float = 96.0,
) -> tuple[tuple[float, float], ...]:
    """Return 1- or 2-segment waypoint tuple routing x<0 <-> x>0 through the corridor portal."""
    if airspace is None or gcs_position[0] >= -1.0:
        return (goal,)
    crossing_out = start[0] < -0.5 and goal[0] > 0.5
    crossing_in = start[0] > 0.5 and goal[0] < -0.5
    if not (crossing_out or crossing_in):
        return (goal,)
    y_low = airspace.corridor_bounds_y[0] + 10.0
    y_high = airspace.corridor_bounds_y[1] - 10.0
    dx_g = abs(0.0 - gcs_position[0])
    if dx_g < max_portal_range_m:
        max_dy = sqrt(max_portal_range_m ** 2 - dx_g ** 2)
        y_low = max(y_low, gcs_position[1] - max_dy)
        y_high = min(y_high, gcs_position[1] + max_dy)
    pref_y = goal[1] if crossing_out else start[1]
    portal_y = max(y_low, min(y_high, pref_y)) if y_low <= y_high else gcs_position[1]
    return ((0.0, portal_y), goal)


def path_length(start: tuple[float, float], waypoints: tuple[tuple[float, float], ...]) -> float:
    total = 0.0
    prev = start
    for wp in waypoints:
        total += dist(prev, wp)
        prev = wp
    return total


@dataclass(frozen=True)
class HandoffTimingBudget:
    """Single non-double-counted timing and reserve budget for one candidate swap."""
    rem_before_rth_s: float
    rem_before_rth_sortie_s: float
    rem_before_rth_battery_s: float
    rem_before_rth_time_s: float
    waypoints: tuple[tuple[float, float], ...]
    travel_dist_m: float
    t_approach_s: float
    t_verify_s: float
    t_handoff_total_s: float
    t_lead_window_s: float
    spare_elapsed_s: float
    t_spare_return_s: float
    spare_margin_s: float
    is_cold_spare: bool
    incumbent_has_lead_time: bool
    in_dispatch_window: bool
    spare_sortie_ok: bool
    spare_battery_ok: bool
    spare_horizon_ok: bool


@dataclass(frozen=True)
class HandoffGuard:
    scenario: ScenarioConfig
    safety: SafetyAssessor
    router: RTHRouter
    config: RelayManagementConfig
    snapshot: StateSnapshot
    net: NetworkAnalysis

    def _return_distance(self, uav, position: tuple[float, float]) -> float:
        sc = self.scenario
        lane = self.router.get_rth_lane_y(uav, self.snapshot)
        pad = (sc.gcs_position[0], lane)
        wps = route_via_portal(position, pad, self.safety.airspace, sc.gcs_position)
        home = path_length(position, wps)
        # Safety also considers a route via the centre of the corridor mouth.
        return max(home, dist(position, (0.0, sc.gcs_position[1])) + abs(sc.gcs_position[0]))

    def _stagger_s(self, uav_id: str) -> float:
        return 4.0 * sorted(self.snapshot.uavs).index(uav_id)

    def _incumbent_deadlines(self, inc, position: tuple[float, float]) -> tuple[float, float, float, float]:
        """Return (min_rem, sortie_rem, battery_rem, time_rem) before mandatory RTH trigger."""
        sc, safety = self.scenario, self.safety
        home = self._return_distance(inc, position)
        t_ret = home / max(1e-6, sc.speed_limit)
        stagger = self._stagger_s(inc.id)
        rec = safety.report.uav_flight_records.get(inc.id)
        if safety.enforce_sortie_limit:
            if not rec or not rec.is_airborne:
                rem_sortie = -1.0
            else:
                m_sortie = max(20.0, safety.rth_safety_margin_s) + stagger
                rem_sortie = (safety.max_sortie_duration_s - rec.current_sortie_duration_s) - (t_ret + m_sortie)
        else:
            rem_sortie = float("inf")
        raw_e = sc.battery_idle_rate * t_ret + sc.battery_movement_rate * home
        buf_e = raw_e * safety.rth_energy_buffer
        rem_batt = (inc.battery_energy - buf_e) / max(sc.battery_idle_rate, 1e-6)
        if sc.return_by_mission_end:
            m_time = max(15.0, safety.rth_safety_margin_s) + stagger
            rem_time = (sc.duration - self.snapshot.simulation_time) - (t_ret + m_time)
        else:
            rem_time = float("inf")
        return min(rem_sortie, rem_batt, rem_time), rem_sortie, rem_batt, rem_time

    def _is_eligible_cold_spare(self, spare) -> bool:
        """True if a grounded READY spare may launch under predictive ground-to-chain replacement."""
        if not self.config.enable_predictive_handoff:
            return False
        rec = self.safety.report.uav_flight_records.get(spare.id)
        if rec is not None and rec.is_airborne:
            return False
        if self.safety.enforce_single_sortie and rec is not None and rec.landing_time is not None:
            return False
        if spare.sortie_state != SortieState.READY:
            return False
        space = self.safety.airspace
        if space is not None:
            return space.is_in_staging_area(spare.position_xy)
        return dist(spare.position_xy, self.scenario.gcs_position) <= 15.0

    def compute_timing_budget(self, inc, spare, point: tuple[float, float]) -> HandoffTimingBudget:
        """Compute non-double-counted handoff timing and reserve budget."""
        sc, safety, cfg = self.scenario, self.safety, self.config
        rec_s = safety.report.uav_flight_records.get(spare.id)
        is_cold = rec_s is None or not rec_s.is_airborne
        wps = route_via_portal(spare.position_xy, point, safety.airspace, sc.gcs_position)
        travel = path_length(spare.position_xy, wps)
        t_approach = (max(1, ceil(travel / (sc.speed_limit * sc.dt))) * sc.dt) if travel > 1.0 else 0.0
        t_verify = max(1, cfg.handoff_verification_ticks) * sc.dt
        t_handoff_total = t_approach + t_verify
        t_lead_window = t_handoff_total + cfg.predictive_lead_margin_s

        rem_min, rem_sortie, rem_batt, rem_time = self._incumbent_deadlines(inc, inc.position_xy)
        inc_has_lead = rem_min > t_handoff_total
        in_window = rem_min <= t_lead_window

        spare_elapsed = 0.0 if is_cold else rec_s.current_sortie_duration_s
        home_s = self._return_distance(spare, point)
        t_ret_s = home_s / max(1e-6, sc.speed_limit)
        m_sortie_s = max(20.0, safety.rth_safety_margin_s) + self._stagger_s(spare.id)
        active_s = t_approach + t_verify + cfg.min_operational_time_s
        required_s = active_s + t_ret_s + m_sortie_s
        energy_s = (sc.battery_idle_rate * (active_s + t_ret_s) + sc.battery_movement_rate * (travel + home_s)) * safety.rth_energy_buffer

        spare_sortie_ok = (not safety.enforce_sortie_limit) or (spare_elapsed + required_s < safety.max_sortie_duration_s)
        spare_horizon_ok = self.snapshot.simulation_time + required_s < sc.duration
        spare_battery_ok = spare.battery_energy > energy_s
        return HandoffTimingBudget(
            rem_before_rth_s=rem_min,
            rem_before_rth_sortie_s=rem_sortie,
            rem_before_rth_battery_s=rem_batt,
            rem_before_rth_time_s=rem_time,
            waypoints=wps,
            travel_dist_m=travel,
            t_approach_s=t_approach,
            t_verify_s=t_verify,
            t_handoff_total_s=t_handoff_total,
            t_lead_window_s=t_lead_window,
            spare_elapsed_s=spare_elapsed,
            t_spare_return_s=t_ret_s,
            spare_margin_s=m_sortie_s,
            is_cold_spare=is_cold,
            incumbent_has_lead_time=inc_has_lead,
            in_dispatch_window=in_window,
            spare_sortie_ok=spare_sortie_ok,
            spare_battery_ok=spare_battery_ok,
            spare_horizon_ok=spare_horizon_ok,
        )

    def _reserve(self, uav, position, travel, wait):
        """Legacy reactive reserve budget: transit, dwell, routed return, safety stagger, battery."""
        sc, safety = self.scenario, self.safety
        home = self._return_distance(uav, position)
        duration = wait + home / sc.speed_limit
        stagger = self._stagger_s(uav.id)
        required = duration + max(20, safety.rth_safety_margin_s) + stagger
        rec = safety.report.uav_flight_records.get(uav.id)
        if not rec or not rec.is_airborne:
            return False  # Warm spares only in reactive mode.
        elapsed = rec.current_sortie_duration_s
        energy = sc.battery_idle_rate * duration + sc.battery_movement_rate * (travel + home)
        return (elapsed + required < safety.max_sortie_duration_s
                and self.snapshot.simulation_time + required < sc.duration
                and uav.battery_energy > energy * safety.rth_energy_buffer)

    def _link(self, a, b):
        return any(link.active and link.estimated_pdr > 0
                   and {link.source_id, link.target_id} == {a, b}
                   for link in self.net.network.links)

    def _position(self, uid):
        return (self.snapshot.gcs_position if uid == self.net.gcs_id
                else self.snapshot.uavs[uid].position_xy)

    def _clear(self, spare, point, clearance):
        space = self.safety.airspace
        if not space or not space.is_in_arena(point) or not space.is_in_arena(spare.position_xy):
            return False
        return self._clear_segment(spare.id, self.snapshot, point, clearance)

    def _clear_path(self, spare, waypoints: tuple[tuple[float, float], ...], clearance: float, is_cold: bool) -> bool:
        """Verify authorized airspace union and continuous segment clearance on each leg."""
        space = self.safety.airspace
        if not space:
            return False
        prev = spare.position_xy
        if not space.is_in_authorized_union(prev):
            return False
        base_sep = max(20.0, self.scenario.min_separation_m)
        for wp in waypoints:
            if not space.is_in_authorized_union(wp):
                return False
            # Midpoint also checked so no diagonal cuts outside corridor U arena.
            mid = ((prev[0] + wp[0]) * 0.5, (prev[1] + wp[1]) * 0.5)
            if not space.is_in_authorized_union(mid):
                return False
            leg_clr = base_sep
            if not self._clear_segment_from(spare.id, prev, self.snapshot, wp, leg_clr):
                return False
            prev = wp
        return True

    @staticmethod
    def _clear_segment_from(uid, origin, start, point, clearance, end=None):
        """Check relative linear motion from origin to point against all other UAVs."""
        delta = (point[0] - origin[0], point[1] - origin[1])
        for k, u in start.uavs.items():
            if k == uid:
                continue
            p = u.position_xy
            q = end.uavs[k].position_xy if end else p
            other = (q[0] - p[0], q[1] - p[1])
            if min_continuous_separation(origin, delta, p, other, 1) < clearance - 1e-6:
                return False
        return True

    @staticmethod
    def _clear_segment(uid, start, point, clearance, end=None):
        """Check relative linear motion over one normalized interval, including parked peers."""
        return HandoffGuard._clear_segment_from(uid, start.uavs[uid].position_xy, start, point, clearance, end=end)

    def _egress(self, inc, spare, point):
        """Replay RTH on an isolated snapshot before committing a swap.

        Other UAVs keep their current targets. No forecast of later replans.
        """
        sc, space = self.scenario, self.safety.airspace
        store = StateStore(self.snapshot)
        engine = SimulationEngine(store, sc.dt, sc.battery_idle_rate, sc.battery_movement_rate,
                                  sc.speed_limit)
        router = deepcopy(self.router)
        separation = SeparationEnforcer(max(20, sc.min_separation_m), sc.gcs_position,
                                        space.staging_pad_radius_m)
        fence = GeofenceEnforcer(space)
        if engine.start_rth(inc.id).rejected_commands:
            return False
        target = router.get_rth_target(inc, self.snapshot)
        if store.apply([SetTargetPositionCommand(self.snapshot.simulation_tick, inc.id, target)]).rejected_commands:
            return False
        rec = self.safety.report.uav_flight_records[inc.id]
        budget = min(self.safety.max_sortie_duration_s - rec.current_sortie_duration_s,
                     sc.duration - self.snapshot.simulation_time)
        for _ in range(int(budget / sc.dt)):
            start = store.snapshot()
            result = engine.step_swarm(separation_enforcer=separation, geofence_enforcer=fence, airspace=space)
            if result.rejected_commands:
                return False
            moved = store.snapshot()
            commands, _ = router.step(moved, sc.dt)
            if store.apply(commands).rejected_commands:
                return False
            state = store.snapshot()
            for uid in (inc.id, spare.id):
                if not self._clear_segment(uid, start, moved.uavs[uid].position_xy, sc.min_separation_m, moved):
                    return False
                if not self._clear_segment(uid, moved, state.uavs[uid].position_xy, sc.min_separation_m, state):
                    return False
            old, new = state.uavs[inc.id], state.uavs[spare.id]
            if (min(old.battery_energy, new.battery_energy) <= 0
                    or dist(new.position_xy, point) > 1
                    or not space.is_in_authorized_union(old.position_xy)):
                return False
            if old.rth_state == RTHState.COMPLETE:
                return space.is_in_staging_area(old.position_xy)
            engine.advance_tick()
        return False

    def _validate_base_chain(self, chain, idx):
        snap, net, sc = self.snapshot, self.net, self.scenario
        if (sc.min_separation_m < 20 or sc.speed_limit <= 0 or not net or not net.network
                or not net.gcs_id or net.snapshot_revision != snap.state_version):
            return None, "invalid_config_or_stale_net"
        path = [net.gcs_id, *chain.relay_ids, chain.surveyor_id]
        if any(not usable(snap.uavs.get(k)) or k not in net.connected_uav_ids for k in path[1:]):
            return None, "broken_chain_or_disconnected"
        if not all(self._link(a, b) for a, b in zip(path, path[1:])):
            return None, "broken_chain_or_disconnected"
        before, current, after = path[idx:idx + 3]
        inc = snap.uavs[current]
        if (inc.role != Role.RELAY or inc.assigned_task_id
                or dist(inc.position_xy, chain.station_positions[idx]) > 1):
            return None, "incumbent_off_station_or_role"
        return (before, inc, after), None

    def choose(self, chain, idx, reserved, pending=None):
        """Return (spare ID, target) or decline. Never substitute range for Gamma."""
        plan, _ = self.choose_with_reason(chain, idx, reserved, pending=pending)
        return plan

    def choose_with_reason(self, chain, idx, reserved, pending=None):
        """Return ((spare ID, target), None) or (None, deterministic_reason)."""
        base, err = self._validate_base_chain(chain, idx)
        if err is not None:
            return None, err
        before, inc, after = base
        snap, net, sc = self.snapshot, self.net, self.scenario
        up, down = self._position(before), self._position(after)
        hard = sc.communication.max_range
        radius = min(0.95 * hard, hard - self.config.handoff_rf_margin_m)
        clearance = max(20, sc.min_separation_m) + self.config.handoff_clearance_m
        options = []
        last_reason = "no_connected_idle_spare"

        for spare in snap.uavs.values():
            if not usable(spare) or spare.assigned_task_id:
                continue
            if pending:
                if spare.id != pending["replacement_id"] or spare.role != Role.RELAY:
                    continue
                is_cold = bool(pending.get("is_cold_spare", False))
                points = [pending["station_position"]]
            else:
                if spare.id in reserved or spare.role != Role.IDLE:
                    continue
                rec_sp = self.safety.report.uav_flight_records.get(spare.id)
                if rec_sp is not None and rec_sp.is_airborne:
                    if spare.id not in net.connected_uav_ids:
                        continue
                    is_cold = False
                elif self._is_eligible_cold_spare(spare):
                    is_cold = True
                else:
                    continue
                points = offset_points(up, inc.position_xy, down, clearance)

            for point in points:
                if max(dist(point, up), dist(point, down)) > radius:
                    last_reason = "rf_margin_exceeded"
                    continue
                if self.config.enable_predictive_handoff:
                    budget = self.compute_timing_budget(inc, spare, point)
                    if pending:
                        # While in transit, incumbent must still hold before mandatory RTH.
                        if budget.travel_dist_m > 1.0 and budget.rem_before_rth_s <= budget.t_approach_s:
                            last_reason = "insufficient_lead_time"
                            continue
                        if budget.travel_dist_m <= 1.0 and budget.rem_before_rth_s <= 0.0:
                            last_reason = "insufficient_incumbent_reserve"
                            continue
                    else:
                        if not budget.incumbent_has_lead_time:
                            last_reason = "insufficient_lead_time"
                            continue
                        if not (budget.spare_sortie_ok and budget.spare_horizon_ok and budget.spare_battery_ok):
                            last_reason = "insufficient_spare_reserve"
                            continue
                    if not self._clear_path(spare, budget.waypoints, clearance, is_cold=is_cold):
                        last_reason = "approach_path_blocked"
                        continue
                    travel = budget.travel_dist_m
                else:
                    travel = dist(spare.position_xy, point)
                    wait = max(1, ceil(travel / (sc.speed_limit * sc.dt))) * sc.dt
                    if not self._reserve(inc, inc.position_xy, 0, wait):
                        last_reason = "insufficient_incumbent_reserve"
                        continue
                    if not self._reserve(spare, point, travel, wait + self.config.min_operational_time_s):
                        last_reason = "insufficient_spare_reserve"
                        continue
                    if not self._clear(spare, point, clearance):
                        last_reason = "approach_path_blocked"
                        continue

                if any(dist(spare.position_xy, self._position(k)) <= hard and not self._link(spare.id, k)
                       for k in (before, after)):
                    last_reason = "link_degraded"
                    continue
                if travel <= 1 and (max(dist(spare.position_xy, p) for p in (up, down)) > radius
                                    or not all(self._link(spare.id, k) for k in (before, after))):
                    last_reason = "link_not_verified_at_arrival"
                    continue
                if pending and travel <= 1 and not self._egress(inc, spare, point):
                    last_reason = "egress_replay_unsafe"
                    continue
                options.append((1 if is_cold else 0, travel, spare.id, point))

        if options:
            _, _, best_id, best_point = min(options)
            return (best_id, best_point), None
        return None, last_reason

    def evaluate_predictive_admission(
        self,
        chain,
        idx: int,
        reserved,
        reactive_trigger: bool,
    ) -> tuple[bool, tuple[str, tuple[float, float]] | None, str | None, HandoffTimingBudget | None]:
        """Return (should_record_eligible, plan, rejection_reason, best_timing_budget).

        Triggers eligibility if reactive_trigger is True OR any eligible warm/cold spare
        has entered its predictive dispatch window (rem_before_rth <= t_handoff_total + lead_margin).
        """
        base, err = self._validate_base_chain(chain, idx)
        if err is not None:
            return reactive_trigger, None, err, None
        before, inc, after = base
        snap, net, sc = self.snapshot, self.net, self.scenario
        up, down = self._position(before), self._position(after)
        hard = sc.communication.max_range
        radius = min(0.95 * hard, hard - self.config.handoff_rf_margin_m)
        clearance = max(20, sc.min_separation_m) + self.config.handoff_clearance_m

        any_in_window = reactive_trigger
        options: list[tuple[int, float, str, tuple[float, float], HandoffTimingBudget]] = []
        last_reason = "no_connected_idle_spare"

        for spare in snap.uavs.values():
            if not usable(spare) or spare.assigned_task_id or spare.id in reserved or spare.role != Role.IDLE:
                continue
            rec_sp = self.safety.report.uav_flight_records.get(spare.id)
            if rec_sp is not None and rec_sp.is_airborne:
                if spare.id not in net.connected_uav_ids:
                    continue
                is_cold = False
            elif self._is_eligible_cold_spare(spare):
                is_cold = True
            else:
                continue
            for point in offset_points(up, inc.position_xy, down, clearance):
                budget = self.compute_timing_budget(inc, spare, point)
                if not (reactive_trigger or budget.in_dispatch_window):
                    continue
                any_in_window = True
                if max(dist(point, up), dist(point, down)) > radius:
                    last_reason = "rf_margin_exceeded"
                    continue
                if not budget.incumbent_has_lead_time:
                    last_reason = "insufficient_lead_time"
                    continue
                if not (budget.spare_sortie_ok and budget.spare_horizon_ok and budget.spare_battery_ok):
                    last_reason = "insufficient_spare_reserve"
                    continue
                if not self._clear_path(spare, budget.waypoints, clearance, is_cold=is_cold):
                    last_reason = "approach_path_blocked"
                    continue
                if any(dist(spare.position_xy, self._position(k)) <= hard and not self._link(spare.id, k)
                       for k in (before, after)):
                    last_reason = "link_degraded"
                    continue
                if budget.travel_dist_m <= 1 and (
                    max(dist(spare.position_xy, p) for p in (up, down)) > radius
                    or not all(self._link(spare.id, k) for k in (before, after))
                ):
                    last_reason = "link_not_verified_at_arrival"
                    continue
                options.append((1 if is_cold else 0, budget.travel_dist_m, spare.id, point, budget))

        if not any_in_window:
            return False, None, None, None
        if options:
            _, _, best_id, best_point, best_budget = min(options)
            return True, (best_id, best_point), None, best_budget
        return True, None, last_reason, None

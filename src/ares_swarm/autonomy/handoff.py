"""Conservative two-point admission for a single stationary relay rotation."""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from math import ceil, dist, hypot
from typing import TYPE_CHECKING

from ..core.commands import SetTargetPositionCommand
from ..core.simulator import SimulationEngine
from ..core.state_store import StateStore
from ..core.enums import FailureState, Role, RTHState, SortieState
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


@dataclass(frozen=True)
class HandoffGuard:
    scenario: ScenarioConfig
    safety: SafetyAssessor
    router: RTHRouter
    config: RelayManagementConfig
    snapshot: StateSnapshot
    net: NetworkAnalysis

    def _reserve(self, uav, position, travel, wait):
        """Budget transit, dwell, routed return, safety stagger and battery buffer."""
        sc, safety = self.scenario, self.safety
        lane = self.router.get_rth_lane_y(uav, self.snapshot)
        pad = (sc.gcs_position[0], lane)
        portal = (0.0, min(560.0, max(440.0, lane)))
        home = dist(position, portal) + dist(portal, pad)
        # Safety also estimates a route via the centre of the corridor.
        home = max(home, dist(position, (0, sc.gcs_position[1])) + abs(sc.gcs_position[0]))
        duration = wait + home / sc.speed_limit
        stagger = 4 * sorted(self.snapshot.uavs).index(uav.id)
        required = duration + max(20, safety.rth_safety_margin_s) + stagger
        rec = safety.report.uav_flight_records.get(uav.id)
        if not rec or not rec.is_airborne:
            return False  # Warm spares only. Unknown flight history cannot establish reserves.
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
        # Both ends inside the convex arena. Screen the whole straight approach
        # against current positions, including failed airframes. Recheck each tick.
        space = self.safety.airspace
        if not space or not space.is_in_arena(point) or not space.is_in_arena(spare.position_xy):
            return False
        return self._clear_segment(spare.id, self.snapshot, point, clearance)

    @staticmethod
    def _clear_segment(uid, start, point, clearance, end=None):
        """Check relative linear motion over one normalized interval, including parked peers."""
        origin = start.uavs[uid].position_xy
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
        # The snapshot starts mid-flight. Use the runner's original lane registration.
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

    def choose(self, chain, idx, reserved, pending=None):
        """Return (spare ID, target) or decline. Never substitute range for Gamma."""
        plan, _ = self.choose_with_reason(chain, idx, reserved, pending=pending)
        return plan

    def choose_with_reason(self, chain, idx, reserved, pending=None):
        """Return ((spare ID, target), None) or (None, deterministic_reason)."""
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
        up, down = self._position(before), self._position(after)
        hard = sc.communication.max_range
        radius = min(0.95 * hard, hard - self.config.handoff_rf_margin_m)
        clearance = max(20, sc.min_separation_m) + self.config.handoff_clearance_m
        options = []
        last_reason = "no_connected_idle_spare"
        for spare in snap.uavs.values():
            if not usable(spare) or spare.assigned_task_id or spare.id not in net.connected_uav_ids:
                continue
            if pending:
                if spare.id != pending["replacement_id"] or spare.role != Role.RELAY:
                    continue
                points = [pending["station_position"]]
            else:
                if spare.id in reserved or spare.role != Role.IDLE:
                    continue
                points = offset_points(up, inc.position_xy, down, clearance)
            for point in points:
                if max(dist(point, up), dist(point, down)) > radius:
                    last_reason = "rf_margin_exceeded"
                    continue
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
                # Missing in-range links include topology degradation during approach.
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
                options.append((travel, spare.id, point))
        if options:
            return min(options)[1:], None
        return None, last_reason

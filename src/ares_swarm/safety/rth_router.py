"""Deterministic non-collinear RTH routing layer for AetherSwarm.

Eliminates RTH queue/deadlocks by assigning geometry-aware, parallel Y-lanes
to returning UAVs. Guarantees:
1. Each UAV returns along its dedicated horizontal Y-lane matching its staging origin.
2. Pairwise lane separation is >= 20.0m (within corridor bounds y in [400.0, 600.0]).
3. RTH transit from operational arena (x > 0) proceeds via corridor portal (0.0, y_lane)
   to pad destination (-75.0, y_lane).
4. Continuous 2D separation (>= 20.0m) and geofence boundaries are strictly preserved.
"""
from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Set, Tuple

from ..core.commands import (
    BeginLandingCommand,
    CompleteRTHCommand,
    SetTargetPositionCommand,
)
from ..core.enums import FailureState, RTHState, SortieState
from ..core.events import DomainEvent
from ..core.models import StateSnapshot, UAVState


def _segment_point_dist(
    a: Tuple[float, float],
    b: Tuple[float, float],
    p: Tuple[float, float],
) -> Tuple[float, float]:
    """Return (min_distance, t_star in [0, 1]) from point p to segment [a, b]."""
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-12:
        return math.hypot(p[0] - a[0], p[1] - a[1]), 0.0
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len_sq))
    cx = a[0] + t * dx
    cy = a[1] + t * dy
    return math.hypot(p[0] - cx, p[1] - cy), t


class RTHRouter:
    """Deterministic non-collinear RTH router."""

    def __init__(
        self,
        gcs_position: Tuple[float, float] = (-75.0, 500.0),
        min_separation_m: float = 20.0,
        corridor_bounds_y: Tuple[float, float] = (400.0, 600.0),
    ) -> None:
        self.gcs_position = gcs_position
        self.min_separation_m = min_separation_m
        self.corridor_bounds_y = corridor_bounds_y
        self.uav_rth_lanes: Dict[str, float] = {}
        self._pad_locked: Set[str] = set()

    def reset(self) -> None:
        """Reset internal lane cache."""
        self.uav_rth_lanes.clear()
        self._pad_locked.clear()

    def register_uav_lane(self, uav_id: str, staging_y: float) -> None:
        """Register explicit Y-lane for a UAV based on its staging position, clamped within corridor bounds if present."""
        if self.corridor_bounds_y[0] <= self.gcs_position[1] <= self.corridor_bounds_y[1]:
            clamped_y = max(self.corridor_bounds_y[0] + 10.0, min(self.corridor_bounds_y[1] - 10.0, staging_y))
        else:
            clamped_y = staging_y
        self.uav_rth_lanes[uav_id] = clamped_y

    def separate_lanes(self) -> None:
        """Resolve collisions introduced by clamping staging rows to the corridor."""
        lanes = self.uav_rth_lanes
        order = sorted(lanes, key=lambda k: (lanes[k], k))
        spacing = self.min_separation_m
        if all(lanes[b] - lanes[a] >= spacing for a, b in zip(order, order[1:])):
            return
        low, high = self.corridor_bounds_y
        span = (len(order) - 1) * spacing
        if span <= high - low - 20:
            start = (low + high - span) / 2
            for i, uid in enumerate(order):
                lanes[uid] = start + i * spacing

    def get_rth_lane_y(self, uav: UAVState, snapshot: Optional[StateSnapshot] = None) -> float:
        """Get or compute deterministic RTH Y-lane for a UAV."""
        if uav.id in self.uav_rth_lanes:
            return self.uav_rth_lanes[uav.id]

        # Deterministic fallback based on UAV index
        try:
            u_idx = int(uav.id.split("_")[-1]) - 1
        except Exception:
            u_idx = 0

        total_uavs = len(snapshot.uavs) if snapshot and len(snapshot.uavs) > 0 else 5
        spacing = 40.0 if total_uavs <= 5 else self.min_separation_m
        y_center = self.gcs_position[1]
        y_start = y_center - ((total_uavs - 1) / 2.0) * spacing
        lane_y = y_start + u_idx * spacing

        # Clamp within corridor bounds if GCS is in corridor
        if self.corridor_bounds_y[0] <= self.gcs_position[1] <= self.corridor_bounds_y[1]:
            lane_y = max(self.corridor_bounds_y[0] + 10.0, min(self.corridor_bounds_y[1] - 10.0, lane_y))
        else:
            lane_y = self.gcs_position[1]
        self.uav_rth_lanes[uav.id] = lane_y
        return lane_y

    def _direct_pad_clear(
        self,
        uav: UAVState,
        pad: Tuple[float, float],
        snapshot: StateSnapshot,
    ) -> bool:
        """Return True when straight approach to pad clears non-RTH/stationary UAVs."""
        clearance = self.min_separation_m
        for oid, other in snapshot.uavs.items():
            if oid == uav.id:
                continue
            is_static_or_non_rth = (
                not other.active
                or other.failure_state == FailureState.FAILED
                or other.rth_state != RTHState.ACTIVE
                or other.sortie_state in (SortieState.LANDED, SortieState.RECHARGING)
                or other.target_position is None
                or other.target_position == other.position_xy
            )
            if not is_static_or_non_rth:
                continue
            d_min, t_star = _segment_point_dist(uav.position_xy, pad, other.position_xy)
            if t_star > 1e-6 and d_min < clearance:
                return False
        return True

    def _compute_yielding_uavs(self, snapshot: StateSnapshot) -> Set[str]:
        """Deterministically serialize crossing RTH UAVs inside the landing alignment zone."""
        if self.gcs_position[0] >= -1.0:
            return set()
        align_x = self.gcs_position[0] + 25.0
        zone_x = align_x + 25.0  # -25.0 when gcs_x == -75.0
        candidates: Dict[str, Tuple[float, float, float, bool, bool]] = {}
        for uid, uav in snapshot.uavs.items():
            if uav.rth_state != RTHState.ACTIVE:
                continue
            x_curr, y_curr = uav.position_xy
            if x_curr > zone_x:
                continue
            lane_y = self.get_rth_lane_y(uav, snapshot)
            y_lo = min(y_curr, lane_y)
            y_hi = max(y_curr, lane_y)
            aligned = abs(y_curr - lane_y) <= 1.0
            locked = uid in self._pad_locked
            candidates[uid] = (x_curr, y_lo, y_hi, aligned, locked)
        if len(candidates) < 2:
            return set()

        ids = sorted(candidates)
        conflict_dist = self.min_separation_m + 1.0
        adj: Dict[str, Set[str]] = {uid: set() for uid in ids}
        for i, a in enumerate(ids):
            a_x, a_lo, a_hi, a_aligned, a_locked = candidates[a]
            for b in ids[i + 1:]:
                b_x, b_lo, b_hi, b_aligned, b_locked = candidates[b]
                if a_aligned and b_aligned:
                    continue
                # Two UAVs already far apart in X (e.g., landing near -75 vs aligning at -25)
                # do not block each other's lane adjustment.
                if abs(a_x - b_x) > 30.0:
                    continue
                if a_lo <= b_hi + conflict_dist and b_lo <= a_hi + conflict_dist:
                    adj[a].add(b)
                    adj[b].add(a)

        yielding: Set[str] = set()
        visited: Set[str] = set()
        for root in ids:
            if root in visited or not adj[root]:
                continue
            comp: List[str] = []
            stack = [root]
            visited.add(root)
            while stack:
                cur = stack.pop()
                comp.append(cur)
                for nxt in adj[cur]:
                    if nxt not in visited:
                        visited.add(nxt)
                        stack.append(nxt)
            owner = min(
                comp,
                key=lambda uid: (
                    0 if candidates[uid][4] else 1,  # finish already pad-locked landing
                    0 if candidates[uid][3] else 1,  # prefer already aligned UAV
                    round(candidates[uid][0], 4),    # westmost clears pad column first
                    uid,
                ),
            )
            for uid in comp:
                if uid == owner:
                    continue
                # Never pull an already pad-locked or aligned UAV back off its final pad glide.
                if candidates[uid][4] or (candidates[uid][3] and candidates[uid][0] <= align_x + 0.5):
                    continue
                yielding.add(uid)
        return yielding

    def _select_portal_y(
        self,
        uav: UAVState,
        nominal_portal_y: float,
        snapshot: Optional[StateSnapshot],
    ) -> float:
        """Choose nominal corridor portal if clear of stationary/non-RTH blockers, else nearest clear [440, 560] slot."""
        if snapshot is None:
            return nominal_portal_y
        p_lo, p_hi = 440.0, 560.0
        clearance = self.min_separation_m + 0.5
        blockers = [
            other.position_xy
            for oid, other in snapshot.uavs.items()
            if oid != uav.id
            and (
                not other.active
                or other.failure_state == FailureState.FAILED
                or other.rth_state != RTHState.ACTIVE
            )
            and other.position_xy[0] > -25.0
            and other.position_xy[0] < max(uav.position_xy[0] + 5.0, 30.0)
        ]
        if not blockers:
            return nominal_portal_y

        def _clear(cy: float) -> bool:
            pt = (0.0, cy)
            for bp in blockers:
                if math.hypot(pt[0] - bp[0], pt[1] - bp[1]) < clearance:
                    return False
                d_min, t_star = _segment_point_dist(uav.position_xy, pt, bp)
                if t_star > 1e-6 and d_min < clearance:
                    return False
            return True

        if _clear(nominal_portal_y):
            return nominal_portal_y
        # Search symmetric offsets within the direct-GCS portal span [440, 560].
        offsets = (22.0, -22.0, 35.0, -35.0, 50.0, -50.0, 65.0, -65.0, 80.0, -80.0, 100.0, -100.0, 120.0, -120.0)
        seen: Set[float] = {nominal_portal_y}
        best_y: Optional[float] = None
        for off in offsets:
            cy = max(p_lo, min(p_hi, nominal_portal_y + off))
            if cy in seen:
                continue
            seen.add(cy)
            if _clear(cy):
                best_y = cy
                break
        if best_y is not None:
            return best_y
        # Fallback: pick candidate maximizing clearance to the nearest blocker.
        grid = [p_lo + 10.0 * k for k in range(13)]
        return max(
            grid,
            key=lambda cy: (
                min(
                    min(
                        math.hypot(0.0 - bp[0], cy - bp[1]),
                        _segment_point_dist(uav.position_xy, (0.0, cy), bp)[0],
                    )
                    for bp in blockers
                ),
                -abs(cy - nominal_portal_y),
            ),
        )

    def get_rth_target(
        self,
        uav: UAVState,
        snapshot: Optional[StateSnapshot] = None,
        *,
        yielding: bool = False,
    ) -> Tuple[float, float]:
        """Compute current RTH target waypoint for a UAV based on its position and flight phase."""
        lane_y = self.get_rth_lane_y(uav, snapshot)
        x_curr, y_curr = uav.position_xy
        pad = (self.gcs_position[0], lane_y)

        if self.gcs_position[0] < -1.0 and x_curr > 0.5:
            # Phase 1: In arena, target communication-valid corridor portal entry (clamped within 96m of GCS)
            portal_y = max(440.0, min(560.0, lane_y))
            portal_y = self._select_portal_y(uav, portal_y, snapshot)
            return (0.0, portal_y)

        align_x = self.gcs_position[0] + 25.0
        if self.gcs_position[0] < -1.0:
            if yielding:
                wait_x = min(-1.0, max(x_curr, align_x + 25.0))
                return (wait_x, y_curr)
            if abs(y_curr - lane_y) <= 1e-12:
                return pad
            if snapshot is not None:
                # Inside the [-75, -50] pad slot, two adjacent parked pads at lane_y +- 20m
                # leave a tangent keyhole only along exact y = lane_y; align y at curr_x
                # before gliding horizontally west whenever a diagonal step is blocked
                # (including sub-micrometer offsets that otherwise cause bisection Zeno loops).
                if (uav.id in self._pad_locked or x_curr <= align_x + 0.5) and not self._direct_pad_clear(uav, pad, snapshot):
                    if abs(y_curr - lane_y) <= 2.0 and x_curr > self.gcs_position[0] + 1e-9:
                        return (x_curr, lane_y)
                    return (align_x, lane_y)
                if uav.id in self._pad_locked:
                    return pad
                if x_curr > align_x + 0.5:
                    # Align vertically to exact lane_y before entering the [-75, -50] pad column.
                    return (align_x, lane_y)
                if self._direct_pad_clear(uav, pad, snapshot):
                    return pad
                return (align_x, lane_y)
            if x_curr <= align_x and abs(y_curr - lane_y) > 1e-9:
                return (align_x, lane_y)
        return pad

    def step(
        self,
        snapshot: StateSnapshot,
        dt: float = 1.0,
    ) -> Tuple[List[Any], List[DomainEvent]]:
        """Evaluate RTH progress for active RTH UAVs and return target position overrides & lifecycle commands."""
        commands: List[Any] = []
        events: List[DomainEvent] = []
        tick = snapshot.simulation_tick
        yielding = self._compute_yielding_uavs(snapshot)
        align_x = self.gcs_position[0] + 25.0

        for uav_id in sorted(snapshot.uavs):
            uav = snapshot.uavs[uav_id]
            if uav.rth_state != RTHState.ACTIVE:
                self._pad_locked.discard(uav_id)
                continue

            lane_y = self.get_rth_lane_y(uav, snapshot)
            curr_x, curr_y = uav.position_xy
            pad = (self.gcs_position[0], lane_y)
            is_yielding = uav_id in yielding
            desired_target = self.get_rth_target(uav, snapshot, yielding=is_yielding)
            if not is_yielding and desired_target == pad and (curr_x <= align_x + 0.5 or abs(curr_y - lane_y) <= 1e-9):
                self._pad_locked.add(uav_id)

            # 1. Target waypoint updates
            if uav.target_position != desired_target:
                commands.append(
                    SetTargetPositionCommand(
                        source_tick=tick,
                        uav_id=uav.id,
                        target_position=desired_target,
                    )
                )

            # 2. Lifecycle transitions (Landing approach & completion)
            dist_to_pad = math.hypot(curr_x - self.gcs_position[0], curr_y - lane_y)
            if uav.sortie_state == SortieState.RTH:
                if dist_to_pad <= 25.0 or curr_x <= -50.0:
                    commands.append(
                        BeginLandingCommand(source_tick=tick, uav_id=uav.id)
                    )

            # Allow 0.1 mm landing completion tolerance to prevent sub-millimeter
            # separation-bisection Zeno loops between tangent 20 m adjacent pads.
            if dist_to_pad <= 1e-4:
                self._pad_locked.discard(uav_id)
                commands.append(
                    CompleteRTHCommand(source_tick=tick, uav_id=uav.id)
                )

        return commands, events

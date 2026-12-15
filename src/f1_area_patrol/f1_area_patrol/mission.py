"""Run the longer part of a fixed map route from its nearest waypoint."""
from collections import deque
from dataclasses import dataclass, fields
import math

import numpy as np

from .planner import mark_band
from .sweep import Leg
from .water_path import WaterConnectionError


OUTDOOR_DEFAULTS = dict(lane_spacing_m=4., arrival_m=.8, lookahead_m=1.5, slowdown_m=1.5,
                        turn_enter_deg=25., turn_exit_deg=12.)


@dataclass(frozen=True)
class Settings:
    lane_spacing_m: float = .80
    arrival_m: float = .20
    lookahead_m: float = .45
    slowdown_m: float = .35
    turn_enter_deg: float = 20.
    turn_exit_deg: float = 10.
    drive_percent: int = 18
    slow_percent: int = 14
    turn_percent: int = 15

    @classmethod
    def preset(cls, outdoor, params=None):
        params = params or {}
        values = {f.name: params.get(f.name, f.default) for f in fields(cls)}
        if outdoor:
            values.update({key: params.get("outdoor_" + key, value)
                           for key, value in OUTDOOR_DEFAULTS.items()})
        return cls(**values).validate()

    def validate(self):
        if any(not math.isfinite(getattr(self, f.name)) or getattr(self, f.name) <= 0 for f in fields(self)):
            raise ValueError("巡游参数必须是有限正数")
        if not (.10 <= self.lane_spacing_m <= 10.
                and self.arrival_m < min(self.lookahead_m, self.slowdown_m)
                and self.turn_exit_deg < self.turn_enter_deg < 90
                and self.slow_percent <= self.drive_percent
                and max(self.drive_percent, self.turn_percent) <= 100):
            raise ValueError("巡游间距、控制阈值或推力百分比无效")
        return self


@dataclass(frozen=True)
class Output:
    direction: str = "STOP"
    percent: int = 0


class Mission:
    def __init__(self, grid, route, settings, position):
        self.grid, self.route, self.settings = grid, route, settings
        self.paths = grid.paths
        if not self.paths.contains(position):
            raise WaterConnectionError("当前船位不在本次巡游连通水域内")
        # All waypoints belong to one verified component. The nearest may
        # require a detour even when it is inside the arrival tolerance.
        points = [route.legs[0].start, *(leg.end for leg in route.legs)]
        self.waypoint = min(range(len(points)), key=lambda i: math.dist(position, points[i]))
        before = route.legs[:self.waypoint]
        after = route.legs[self.waypoint:]
        backward_m = math.fsum(math.dist(s.start, s.end) for s in before)
        forward_m = math.fsum(math.dist(s.start, s.end) for s in after)
        self.reverse = backward_m > forward_m + 1e-9
        self.legs = (tuple(Leg(s.end, s.start, s.kind) for s in reversed(before))
                     if self.reverse else after)
        self.index = self.finished_lanes = 0
        self.total_lanes = sum(leg.kind == "lane" for leg in self.legs)
        self.region_cells = int(route.region.sum())
        self.observed = np.zeros_like(route.region)
        self.observed_cells = 0
        first = self.legs[0]
        self.entries = deque()
        if (math.dist(position, first.start) > self.tolerance(first)
                or not self.paths.visible(position, first.start)):
            self._join(position, first.start)
        self.resume()

    @property
    def entry(self):
        return self.entries[0] if self.entries else None

    def _join(self, position, end):
        path = self.paths.connect(position, end)
        self.entries.extendleft(reversed([Leg(a, b, "entry") for a, b in zip(path, path[1:])]))

    def tolerance(self, leg):
        return min(self.settings.arrival_m, .40 * math.dist(leg.start, leg.end))

    def resume(self, position=None):
        # Reacquire the unfinished leg from fresh pose without reselecting a route
        # or crediting the distance drifted while paused.
        if position is not None and not self.paths.contains(position):
            raise WaterConnectionError("当前船位不在本次巡游连通水域内")
        self.previous = None
        self.aligning = True
        self.drive_from = None
        self.correcting_drift = False

    def _course_leaves_water(self, position, distance):
        # Measure motion over a short baseline. A single RTK update or the
        # motion during a turn is too noisy to predict sideways drift.
        if self.drive_from is None:
            self.drive_from = position
            return False
        travel = math.dist(position, self.drive_from)
        if travel < min(.25, self.settings.lookahead_m*.25):
            return False
        dx = (position[0] - self.drive_from[0])/travel
        dy = (position[1] - self.drive_from[1])/travel
        self.drive_from = position
        projected = position[0]+distance*dx, position[1]+distance*dy
        return not self.paths.visible(position, projected)

    def _aim(self, position, leg):
        dx, dy = leg.end[0]-leg.start[0], leg.end[1]-leg.start[1]
        length = math.hypot(dx, dy)
        x, y = position[0]-leg.start[0], position[1]-leg.start[1]
        along = (x*dx + y*dy)/length
        cross = (y*dx - x*dy)/length
        t = min(1., (max(0., along) + self.settings.lookahead_m)/length)
        return (leg.start[0]+t*dx, leg.start[1]+t*dy), along >= length, cross

    def _can_advance(self, position, leg):
        """The arrival tolerance must not let a lookahead cut across a corner."""
        if not self.paths.visible(position, leg.end):
            return False
        if self.entries:
            following = self.entries[1] if len(self.entries) > 1 else self.legs[self.index]
        elif self.index+1 < len(self.legs):
            following = self.legs[self.index+1]
        else:
            return True
        # A rejoin after drifting may end partway along the unfinished leg.
        aim, _, _ = self._aim(position, following)
        return self.paths.visible(position, aim)

    def update(self, pose):
        position, yaw = pose[:2], pose[2]
        if not self.paths.contains(position):
            raise WaterConnectionError("当前船位不在本次巡游连通水域内")
        leg = self.entry or self.legs[self.index]
        c = self.settings
        aim, beyond, cross = self._aim(position, leg)
        remaining = math.dist(position, leg.end)
        passed = leg.kind == "lane" and beyond
        if passed and abs(cross) > self.route.spacing / 2:
            raise ValueError("船已越过本趟终点且横偏超过半个航线间距")
        advance = (remaining <= self.tolerance(leg) or passed) and self._can_advance(position, leg)
        if not advance and not self.paths.visible(position, aim):
            # Drift or a pause can invalidate a previously clear shortcut.
            # Rejoin the same leg through mapped water, without counting entry.
            self._join(position, aim)
            self.resume()
            return Output()
        if leg.kind == "lane":
            start = self.previous if (self.previous is not None and
                                      self.paths.visible(self.previous, position)) else position
            self.observed_cells += mark_band(self.observed, self.grid, start, position,
                                             self.route.spacing, self.route.region)
        self.previous = position
        if advance:
            if self.entry:
                self.entries.popleft()
            else:
                self.index += 1
                self.finished_lanes += leg.kind == "lane"
            self.resume()
            return Output()
        bearing = math.atan2(aim[1] - position[1], aim[0] - position[0])
        error = math.degrees(math.atan2(math.sin(bearing-yaw), math.cos(bearing-yaw)))
        if self.correcting_drift and abs(error) <= .25*c.turn_exit_deg:
            self.correcting_drift = False
        self.aligning = self.correcting_drift or abs(error) > (c.turn_exit_deg if self.aligning else c.turn_enter_deg)
        if not self.aligning:
            # A visible aim alone is insufficient at an island corner: the
            # heading hysteresis could allow forward motion into the island.
            distance = min(c.lookahead_m, math.dist(position, aim))
            forward = (position[0] + distance*math.cos(yaw), position[1] + distance*math.sin(yaw))
            self.aligning = not self.paths.visible(position, forward)
            # Current can push the boat outside the mapped strip despite a
            # valid bow heading. Tighten steering briefly toward the existing
            # aim. Ground motion never replaces the measured bow heading.
            if (self.grid.outdoor and not self.aligning and self._course_leaves_water(position, distance)
                    and abs(error) > .25*c.turn_exit_deg):
                self.correcting_drift = self.aligning = True
        if self.aligning:
            self.drive_from = None
            return Output("LEFT" if error > 0 else "RIGHT", c.turn_percent)
        return Output("FORWARD", c.slow_percent if remaining < c.slowdown_m else c.drive_percent)

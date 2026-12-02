"""Run the longer part of a fixed map route from its nearest waypoint."""
from dataclasses import dataclass, fields
import math

import numpy as np

from .planner import mark_band
from .sweep import Leg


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
        self.entry = (Leg(position, first.start, "entry")
                      if math.dist(position, first.start) > self.tolerance(first) else None)
        self.resume()

    def tolerance(self, leg):
        return min(self.settings.arrival_m, .40 * math.dist(leg.start, leg.end))

    def resume(self):
        # Reacquire the unfinished leg from fresh pose without reselecting a route
        # or crediting the distance drifted while paused.
        self.previous = None
        self.aligning = True

    def update(self, pose):
        position, yaw = pose[:2], pose[2]
        leg = self.entry or self.legs[self.index]
        c = self.settings
        dx, dy = leg.end[0] - leg.start[0], leg.end[1] - leg.start[1]
        length = math.hypot(dx, dy)
        ux, uy = dx/length, dy/length
        x, y = position[0] - leg.start[0], position[1] - leg.start[1]
        along, cross = x*ux + y*uy, y*ux - x*uy
        remaining = math.dist(position, leg.end)
        passed = leg.kind == "lane" and along >= length
        if passed and abs(cross) > self.route.spacing / 2:
            raise ValueError("船已越过本趟终点且横偏超过半个航线间距")
        if leg.kind == "lane":
            self.observed_cells += mark_band(self.observed, self.grid, self.previous or position,
                                             position, self.route.spacing, self.route.region)
        self.previous = position
        if remaining <= self.tolerance(leg) or passed:
            if self.entry:
                self.entry = None
            else:
                self.index += 1
                self.finished_lanes += leg.kind == "lane"
            self.aligning = True
            return Output()
        target = min(length, max(0., along) + c.lookahead_m)
        bearing = math.atan2(leg.start[1] + target*uy - position[1],
                             leg.start[0] + target*ux - position[0])
        error = math.degrees(math.atan2(math.sin(bearing-yaw), math.cos(bearing-yaw)))
        self.aligning = abs(error) > (c.turn_exit_deg if self.aligning else c.turn_enter_deg)
        if self.aligning:
            return Output("LEFT" if error > 0 else "RIGHT", c.turn_percent)
        return Output("FORWARD", c.slow_percent if remaining < c.slowdown_m else c.drive_percent)

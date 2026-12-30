"""Continuous four-phase follower for the selected water-surface sweep."""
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
    drive_percent: int = 15
    slow_percent: int = 10
    turn_percent: int = 30

    @classmethod
    def preset(cls, outdoor, params=None):
        params = params or {}
        values = {f.name: params.get(f.name, f.default) for f in fields(cls)}
        if outdoor:
            values.update({key: params.get("outdoor_" + key, value)
                           for key, value in OUTDOOR_DEFAULTS.items()})
        return cls(**values).validate()

    def validate(self):
        if any(not math.isfinite(getattr(self, f.name)) or getattr(self, f.name) <= 0
               for f in fields(self)):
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
    """Follow entry -> align/track -> done, advancing at most one leg per tick."""

    def __init__(self, grid, route, settings, position):
        self.grid, self.route, self.settings = grid, route, settings
        self.paths = grid.paths
        if not self.paths.contains(position):
            raise WaterConnectionError("当前船位不在本次巡游连通水域内")
        points = [route.legs[0].start, *(leg.end for leg in route.legs)]
        self.waypoint = min(range(len(points)), key=lambda i: math.dist(position, points[i]))
        before, after = route.legs[:self.waypoint], route.legs[self.waypoint:]
        backward_m = math.fsum(math.dist(s.start, s.end) for s in before)
        forward_m = math.fsum(math.dist(s.start, s.end) for s in after)
        self.reverse = backward_m > forward_m + 1e-9
        self.legs = (tuple(Leg(s.end, s.start, s.kind) for s in reversed(before))
                     if self.reverse else after)
        self.index = self.finished_lanes = 0
        # Kept for status/API compatibility; this follower never skips a lane.
        self.skipped_lanes = 0
        self.total_lanes = sum(leg.kind == "lane" for leg in self.legs)
        self.region_cells = int(route.region.sum())
        self.observed = np.zeros_like(route.region)
        self.observed_cells = 0
        self.entries = deque()
        first = self.legs[0]
        if (math.dist(position, first.start) > self.tolerance(first)
                or not self.paths.visible(position, first.start)):
            path = self.paths.connect(position, first.start)
            self.entries.extend(Leg(a, b, "entry") for a, b in zip(path, path[1:]))
        self.phase = "entry" if self.entries else "align"
        self.aligning = True
        self.previous = None

    @property
    def entry(self):
        return self.entries[0] if self.entries else None

    @property
    def current(self):
        if self.entries:
            return self.entries[0]
        if self.index < len(self.legs):
            return self.legs[self.index]
        return None

    def tolerance(self, leg):
        return min(self.settings.arrival_m, .40 * math.dist(leg.start, leg.end))

    def resume(self, position=None):
        if position is not None:
            if not self.paths.contains(position):
                raise WaterConnectionError("当前船位不在本次巡游连通水域内")
            leg = self.current
            if leg is not None:
                if self.entries:
                    # Rejoin the end of the whole entry chain, not just its
                    # first raster segment, so resume cannot discard a detour.
                    target = self.entries[-1].end
                else:
                    along, _, _ = self._projection(position, leg)
                    length = math.dist(leg.start, leg.end)
                    t = min(1., max(0., along / length)) if length > 1e-9 else 0.
                    target = (leg.start[0] + t*(leg.end[0]-leg.start[0]),
                              leg.start[1] + t*(leg.end[1]-leg.start[1]))
                self.entries.clear()
                if (math.dist(position, target) > self.tolerance(leg)
                        or not self.paths.visible(position, target)):
                    path = self.paths.connect(position, target)
                    self.entries.extend(Leg(a, b, "entry") for a, b in zip(path, path[1:]))
        self.previous = None
        self.aligning = True
        self.phase = "entry" if self.entries else ("done" if self.index >= len(self.legs) else "align")

    def _projection(self, position, leg):
        dx, dy = leg.end[0]-leg.start[0], leg.end[1]-leg.start[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            return 0., 0., leg.end
        x, y = position[0]-leg.start[0], position[1]-leg.start[1]
        along = (x*dx + y*dy)/length
        cross = (y*dx - x*dy)/length
        projected = min(length, max(0., along))
        return along, cross, (leg.start[0]+projected*dx/length,
                              leg.start[1]+projected*dy/length)

    def _lookahead(self, position, leg, along):
        length = math.dist(leg.start, leg.end)
        distance = min(length, max(0., along) + self.settings.lookahead_m)
        yaw = math.atan2(leg.end[1]-leg.start[1], leg.end[0]-leg.start[0])
        return leg.start[0]+distance*math.cos(yaw), leg.start[1]+distance*math.sin(yaw)

    def update(self, pose, *, now=None):
        del now  # transitions are tick-based; no dwell or stationary timer
        position, yaw = pose[:2], pose[2]
        if not self.paths.contains(position):
            raise WaterConnectionError("当前船位不在本次巡游连通水域内")
        leg = self.current
        if leg is None:
            self.phase = "done"
            return Output()
        length = math.dist(leg.start, leg.end)
        along, cross, _ = self._projection(position, leg)
        distance = math.dist(position, leg.end)
        passed = leg.kind == "lane" and along >= length
        if distance <= self.tolerance(leg) + 1e-9:
            passed = True
        if passed:
            if leg.kind == "lane" and abs(cross) > .5*self.route.spacing + 1e-9:
                raise WaterConnectionError("越过主线终点且横偏超过半个航线间距，已安全暂停")
            if self.entries:
                self.entries.popleft()
                self.phase = "entry" if self.entries else "align"
            else:
                self.index += 1
                self.finished_lanes += int(leg.kind == "lane")
                self.phase = "done" if self.index >= len(self.legs) else "align"
            self.aligning = True
            self.previous = None
            return Output()  # exactly one STOP tick, next tick follows the next leg

        aim = self._lookahead(position, leg, along)
        if not self.paths.visible(position, aim):
            raise WaterConnectionError("当前航段前视路径经过非可通行水域，已停车")
        bearing = math.atan2(aim[1]-position[1], aim[0]-position[0])
        error = math.degrees(math.atan2(math.sin(bearing-yaw), math.cos(bearing-yaw)))
        self.aligning = abs(error) > (self.settings.turn_exit_deg if self.aligning
                                      else self.settings.turn_enter_deg)
        self.phase = "align" if self.aligning else ("entry" if leg.kind == "entry" else "track")
        if self.aligning:
            return Output("LEFT" if error > 0 else "RIGHT", self.settings.turn_percent)

        if leg.kind == "lane":
            start = self.previous if self.previous is not None else position
            self.observed_cells += mark_band(self.observed, self.grid, start, position,
                                             self.route.spacing, self.route.region)
            self.previous = position
        slow = distance < self.settings.slowdown_m
        return Output("FORWARD", self.settings.slow_percent if slow else self.settings.drive_percent)

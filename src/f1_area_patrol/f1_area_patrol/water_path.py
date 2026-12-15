"""Line clipping and connections on the original, four-connected water raster."""
import heapq
import math

import numpy as np


# In cell units. A point on a grid edge belongs to both adjacent cells.
_EPS = 1e-8


class WaterConnectionError(ValueError):
    """The boat cannot reach a target within the selected water component."""


class WaterPath:
    def __init__(self, mask, origin, resolution):
        self.mask = mask  # ROS order, [y, x], cell (0, 0) is at the lower left.
        self.origin = np.asarray(origin, dtype=float)
        self.res = resolution
        self.height, self.width = mask.shape
        self._rows = {}

    def world(self, xy):
        return tuple(self.origin + np.asarray(xy) * self.res)

    def _local(self, xy):
        return (xy - self.origin) / self.res

    def _trace(self, a, b):
        """Test every crossing and every open interval between crossings.

        Coordinates are continuous cell units, including fractional endpoints.
        Sampling only centres (or even a dense fixed step) misses grazed corners.
        """
        delta = b - a
        cuts = [[0., 1.]]
        for start, end, step in zip(a, b, delta):
            if abs(step) > _EPS:
                edges = np.arange(math.floor(min(start, end))+1, math.ceil(max(start, end)))
                cuts.append((edges-start)/step)
        cuts = np.sort(np.concatenate(cuts))
        samples = np.empty(2*len(cuts)-1)
        samples[::2] = cuts
        samples[1::2] = (cuts[:-1] + cuts[1:]) * .5
        x, y = (start + samples * step for start, step in zip(a, delta))
        left, right = np.floor(x-_EPS).astype(np.int32), np.floor(x+_EPS).astype(np.int32)
        bottom, top = np.floor(y-_EPS).astype(np.int32), np.floor(y+_EPS).astype(np.int32)
        ok = (left >= 0) & (bottom >= 0) & (right < self.width) & (top < self.height)
        inside = np.flatnonzero(ok)
        lo, hi, low, high = (v[inside] for v in (left, right, bottom, top))
        ok[inside] = (self.mask[low, lo] & self.mask[low, hi] &
                      self.mask[high, lo] & self.mask[high, hi])
        return cuts, ok

    def intervals(self, a, b):
        """Return fractions of a scan line in water, split at any blocked corner."""
        cuts, ok = self._trace(a, b)
        spans, joints = ok[1::2], ok[::2]
        starts = spans & ~(joints[:-1] & np.r_[False, spans[:-1]])
        ends = spans & ~(joints[1:] & np.r_[spans[1:], False])
        return zip(cuts[:-1][starts], cuts[1:][ends])

    def contains(self, xy):
        x, y = self._local(xy)
        if not (_EPS <= x < self.width-_EPS and _EPS <= y < self.height-_EPS):
            return False
        return bool(self.mask[int(y-_EPS):int(y+_EPS)+1, int(x-_EPS):int(x+_EPS)+1].all())

    def visible(self, start, end):
        a, b = self._local(start), self._local(end)
        x0, y0 = np.floor(np.minimum(a, b)-_EPS).astype(int)
        x1, y1 = np.floor(np.maximum(a, b)+_EPS).astype(int)
        if x0 < 0 or y0 < 0 or x1 >= self.width or y1 >= self.height:
            return False
        if self.mask[y0:y1+1, x0:x1+1].all():
            return True
        return bool(self._trace(a, b)[1].all())

    def _runs(self, y):
        """Each maximal horizontal run is a connected node, cached on demand."""
        if y not in self._rows:
            edges = np.flatnonzero(np.diff(np.r_[False, self.mask[y], False]))
            self._rows[y] = [(y, int(lo), int(hi)-1) for lo, hi in edges.reshape(-1, 2)]
        return self._rows[y]

    def _cell_path(self, a, b):
        # Overlap of two neighbouring rows is exactly the four-connectivity
        # condition. Searching runs avoids a Python heap entry per lake pixel.
        ax, ay = a
        bx, by = b
        source = next(r for r in self._runs(ay) if r[1] <= ax <= r[2])
        frontier = [(0, 0, source, ax)]
        costs, parents = {source: 0}, {}
        while frontier:
            _, cost, run, x = heapq.heappop(frontier)
            if cost > costs[run]:
                continue
            y, left, right = run
            if y == by and left <= bx <= right:
                break
            for row in (y-1, y+1):
                if not 0 <= row < self.height:
                    continue
                for neighbor in self._runs(row):
                    lo, hi = max(left, neighbor[1]), min(right, neighbor[2])
                    if lo > hi:
                        continue
                    towards_goal = x + round((bx-x)/max(1, abs(by-y)))
                    cross = max(lo, min(hi, towards_goal))
                    step = cost + abs(x-cross) + 1
                    if step < costs.get(neighbor, math.inf):
                        costs[neighbor], parents[neighbor] = step, (run, cross)
                        remaining = abs(bx-cross) + abs(by-row)
                        heapq.heappush(frontier, (step+remaining, step, neighbor, cross))
        else:
            raise WaterConnectionError("航点之间没有连通水域")
        # Walk horizontally within a run, then vertically at a shared column.
        path = [b]
        while run != source:
            previous, cross = parents[run]
            if path[-1][0] != cross:
                path.append((cross, run[0]))
            path.append((cross, previous[0]))
            run = previous
        if path[-1] != a:
            path.append(a)
        return [self.world((x+.5, y+.5)) for x, y in reversed(path)]

    def connect(self, start, end):
        start, end = tuple(start), tuple(end)
        if self.visible(start, end):
            return [start, end]
        if not self.contains(start) or not self.contains(end):
            raise WaterConnectionError("船位或航点不在本次巡游连通水域内")
        a, b = (tuple(map(int, self._local(p))) for p in (start, end))
        path = [start, *self._cell_path(a, b), end]
        # The adjacent cell-centre step is always valid. Extend each step only
        # when the full shortcut, including its endpoints, passes the same test.
        corners = [start]
        anchor = 0
        while anchor < len(path)-1:
            lo, hi = anchor+1, len(path)-1
            while lo < hi:
                mid = (lo+hi+1)//2
                if self.visible(path[anchor], path[mid]):
                    lo = mid
                else:
                    hi = mid-1
            anchor = lo
            if corners[-1] != path[anchor]:
                corners.append(path[anchor])
        return corners

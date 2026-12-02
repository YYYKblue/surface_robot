"""Bank-relative sweep geometry shared in behavior with Robot B's h7_surface_coverage."""
from dataclasses import dataclass
import heapq
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class Leg:
    start: tuple
    end: tuple
    kind: str  # lane, transfer, entry


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, s], [-s, c]])


def label_water(mask):
    """Label four-connected water in row order for deterministic tie breaking."""
    count, labels = cv2.connectedComponentsWithAlgorithm(
        np.ascontiguousarray(mask, dtype=np.uint8), 4, cv2.CV_32S, cv2.CCL_WU)
    return labels, count - 1


def water_mask(cells, track, boundary):
    """Find enclosed survey water; in an open projection use the survey footprint."""
    free = (cells == 0).astype('uint8')
    if boundary is not None:
        extent = np.zeros_like(free)
        cv2.fillPoly(extent, [boundary], 1)
        return free & extent, 'boundary'
    # Join one-cell breaks only for deciding which side of measured walls is water.
    interior = cv2.morphologyEx(free, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    components, _ = label_water(interior)
    exterior = np.unique(np.concatenate((components[0], components[-1],
                                         components[:, 0], components[:, -1], [0])))
    votes = components[track[:, 1], track[:, 0]]
    enclosed = votes[~np.isin(votes, exterior)]
    if len(enclosed) > len(votes)//2:
        return components == np.bincount(enclosed).argmax(), 'enclosed'
    extent = np.zeros_like(free)
    cv2.fillConvexPoly(extent, cv2.convexHull(track), 1)
    return free & extent, 'survey_hull'


def across_heading(cells, reference, resolution, track):
    """Use the inward normal of the measured bank nearest the survey reference."""
    radius = int(math.ceil(18/resolution))
    x, y = reference
    left, bottom = max(0, x-radius), max(0, y-radius)
    wall = cells[bottom:y+radius+1, left:x+radius+1] == 100
    lines = cv2.HoughLinesP(wall.astype('uint8'), 1, np.pi/180,
                            threshold=max(4, int(.45/resolution)),
                            minLineLength=max(4, int(.55/resolution)),
                            maxLineGap=max(1, int(.12/resolution)))
    if lines is None:
        axis = np.linalg.svd(track-track.mean(axis=0), full_matrices=False)[2][0]
        return math.atan2(axis[1], axis[0])
    starts = lines[:, 0, :2]+[left, bottom]
    vectors = lines[:, 0, 2:]-lines[:, 0, :2]
    lengths = np.linalg.norm(vectors, axis=1)
    tangents = vectors/lengths[:, None]
    offsets = reference-starts
    feet = starts+tangents*np.clip((offsets*tangents).sum(1), 0, lengths)[:, None]
    distances = np.linalg.norm(reference-feet, axis=1)
    nearby = np.flatnonzero(distances <= distances.min()+.20/resolution)
    i = nearby[np.argmax(lengths[nearby])]
    normal = np.array([-tangents[i, 1], tangents[i, 0]])
    if (track.mean(axis=0)-feet[i]) @ normal < 0:
        normal = -normal
    # Test a bundle crossing the water. Reward continuous support on a
    # facing, non-adjacent wall; prefer a long crossing at comparable support.
    bank_yaw = math.atan2(normal[1], normal[0])
    samples = feet[i]+np.linspace(-.35,.35,5)[:,None]*tangents[i]/resolution
    candidates = np.flatnonzero((np.abs(tangents @ tangents[i]) > .55)
                                & (np.linalg.norm(feet-feet[i],axis=1)*resolution > .8))
    best_score = (0,0.,0.)
    best_yaw = bank_yaw
    for angle in (0,-8,8,-16,16,-24,24):
        yaw = bank_yaw+math.radians(angle)
        ray = np.array([math.cos(yaw), math.sin(yaw)])
        denominator = ray[0]*vectors[:,1]-ray[1]*vectors[:,0]
        usable = candidates[np.abs(denominator[candidates])>1e-8]
        hits = []
        for point in samples:
            offset = starts[usable]-point
            along = (offset[:,0]*vectors[usable,1]-offset[:,1]*vectors[usable,0])/denominator[usable]
            fraction = (offset[:,0]*ray[1]-offset[:,1]*ray[0])/denominator[usable]
            found = along[(along*resolution>.8)&(fraction>=0)&(fraction<=1)]
            if len(found):
                distance = float(found.min())
                # Inspect the interior of the crossing; allow raster thickness
                # at the two fitted wall faces but never see through an island.
                trim = min(distance/3, .20/resolution)
                samples_along = np.arange(trim, distance-trim, .5)
                pixels = np.rint(point + samples_along[:,None]*ray).astype(int)
                if ((pixels >= 0) & (pixels < cells.shape[::-1])).all() and (
                        cells[pixels[:,1], pixels[:,0]] == 0).all():
                    hits.append(distance*resolution)
        if len(hits)>=3:
            score = len(hits), round(float(np.median(hits)),1), -abs(angle)
            if score>best_score:
                best_score,best_yaw = score,yaw
    return best_yaw


class SweepGrid:
    """Integer grid with X along the work lines and Y across them."""
    def __init__(self, mask, origin, basis, pitch):
        self.mask, self.origin, self.basis, self.pitch = mask, origin, basis, pitch

    def world(self, cell):
        return tuple((np.asarray(cell)*self.pitch+self.origin) @ self.basis)

    def contains(self, p):
        x, y = p
        return 0 <= x < self.mask.shape[1] and 0 <= y < self.mask.shape[0] and self.mask[y, x]

    def visible(self, a, b):
        # Supercover: include both side cells at a diagonal corner crossing.
        if not self.contains(a) or not self.contains(b):
            return False
        dx, dy = b[0]-a[0], b[1]-a[1]
        nx, ny = abs(dx), abs(dy)
        sx, sy = int(np.sign(dx)), int(np.sign(dy))
        x, y = a
        ix = iy = 0
        while ix < nx or iy < ny:
            balance = (1+2*ix)*ny - (1+2*iy)*nx
            if balance == 0 and not (self.mask[y,x+sx] and self.mask[y+sy,x]):
                return False
            if balance <= 0:
                x += sx
                ix += 1
            if balance >= 0:
                y += sy
                iy += 1
            if not self.mask[y,x]:
                return False
        return True

    def connect(self, a, b):
        if self.visible(a, b):
            return [a, b]
        if not self.contains(a) or not self.contains(b):
            raise ValueError('entry lies outside navigable water')
        frontier = [(math.dist(a,b), 0., a)]
        costs, parents = {a: 0.}, {}
        while frontier:
            _, cost, p = heapq.heappop(frontier)
            if p == b:
                break
            if cost > costs[p]:
                continue
            x, y = p
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,-1),(1,-1),(-1,1)):
                q = x+dx, y+dy
                if not self.contains(q) or (dx and dy and not (self.mask[y,x+dx] and self.mask[y+dy,x])):
                    continue
                step = cost+math.hypot(dx,dy)
                if step < costs.get(q, math.inf):
                    costs[q], parents[q] = step, p
                    heapq.heappush(frontier,(step+math.dist(q,b),step,q))
        else:
            raise ValueError('no water connection between route segments')
        path = [b]
        while path[-1] != a:
            path.append(parents[path[-1]])
        path.reverse()
        corners = [a]
        anchor = 0
        while anchor < len(path)-1:
            end = anchor+1
            while end+1 < len(path) and self.visible(path[anchor],path[end+1]):
                end += 1
            corners.append(path[end])
            anchor = end
        return corners


def scan_zones(grid, stride):
    # Continue a sweep cell while neighbouring rows overlap one-to-one.
    zones = []
    previous = []
    occupied_rows = np.flatnonzero(grid.mask.any(axis=1))
    width = int(occupied_rows[-1] - occupied_rows[0] + 1)
    count = max(1, width // stride)
    start = occupied_rows[0] + (width-1 - (count-1)*stride)//2
    for y in range(occupied_rows[0], occupied_rows[-1]+1):
        edges = np.diff(np.r_[False,grid.mask[y],False].astype(int))
        spans = list(zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)-1))
        overlaps = [[idx for idx,(a,b,_) in enumerate(previous) if max(a,l)<=min(b,h)]
                    for l,h in spans]
        links = [idx for matches in overlaps for idx in matches]
        current = []
        for (l,h), matches in zip(spans,overlaps):
            if len(matches)==1 and links.count(matches[0])==1:
                zone = previous[matches[0]][2]
            else:
                zone = len(zones)
                zones.append([])
            current.append((l,h,zone))
            if h>l:
                zones[zone].append(((int(l),int(y)),(int(h),int(y))))
        previous = current
    # Centre the lanes in the pool. Bank notches can split a marginal row
    # into tiny intervals; they are not useful work passes for coarse patrol.
    sampled = [[(a,b) for a,b in zone if start <= a[1] < start + count*stride
                and (a[1]-start) % stride == 0] for zone in zones]
    candidates = [b[0]-a[0] for zone in sampled for a,b in zone]
    if not candidates:
        longest = max((line for zone in zones for line in zone),
                      key=lambda line: line[1][0]-line[0][0], default=None)
        if longest is None:
            return []
        sampled = [[longest]]
        candidates = [longest[1][0]-longest[0][0]]
    def turn_inset(span):
        return min(round(.35/grid.pitch), span//4)

    longest_span = max(candidates)
    minimum = min(.45/grid.pitch, longest_span - 2*turn_inset(longest_span))
    result = []
    for zone in sampled:
        lines = []
        for (left,y),(right,_) in zone:
            span = right-left
            # Move only the turn points along each work pass. A short pass
            # keeps at least half its length, even in a small pool.
            trim = turn_inset(span)
            if span - 2*trim < minimum:
                continue
            lines.append(((left+trim, y), (right-trim, y)))
        if lines:
            result.append(lines)
    return result


def order_route(grid, zones, reference):
    # Select a reachable end of each remaining zone; finish all its rows before changing zone.
    segments = []
    here = reference
    pending = list(zones)
    while pending:
        options = []
        for i,zone in enumerate(pending):
            for reverse in (False,True):
                line = zone[-1] if reverse else zone[0]
                for flip,point in enumerate(line):
                    options.append((math.dist(here,point),i,reverse,flip,point))
        best_length = math.inf
        for bound,i,reverse,flip,point in sorted(options):
            if bound >= best_length:
                break
            path = grid.connect(here,point)
            distance = sum(math.dist(a,b) for a,b in zip(path,path[1:]))
            if distance < best_length:
                best_length, choice = distance,(i,reverse,flip,path)
        i,reverse,flip,arrival = choice
        lines = pending.pop(i)
        for j,line in enumerate(reversed(lines) if reverse else lines):
            a,b = line[::-1] if (j+flip)%2 else line
            if segments:
                path = arrival if j==0 else grid.connect(here,a)
                segments.extend(Leg(grid.world(p), grid.world(q), "transfer")
                                for p,q in zip(path,path[1:]) if p!=q)
            segments.append(Leg(grid.world(a), grid.world(b), "lane"))
            here = b
    if not segments:
        raise ValueError('selected water area has no work line')
    return tuple(segments)

"""Candidate sweep directions and boustrophedon ordering on original map cells."""
from dataclasses import dataclass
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


def envelope(mask):
    """Convex hull of cell centres. Only used for bounds and trial directions."""
    # Two extrema per row suffice, even for a large lake with many islands.
    rows = np.flatnonzero(mask.any(axis=1)).astype(np.int32)
    left = mask.argmax(axis=1)[rows]
    right = mask.shape[1]-1-mask[:, ::-1].argmax(axis=1)[rows]
    ends = np.vstack((np.column_stack((left, rows)), np.column_stack((right, rows))))
    return cv2.convexHull(ends.astype(np.float32)).reshape(-1, 2) + .5


def directions(grid, hull, heading_deg):
    if heading_deg is not None:
        yield math.radians(heading_deg)
        return
    # Raster axes, minimum-area rectangle, second moments of the actual
    # component and the historical survey-bank estimate. Test both axes.
    moments = cv2.moments(grid.paths.mask.view(np.uint8), binaryImage=True)
    angles = [0., math.radians(cv2.minAreaRect(hull)[2]),
              .5*math.atan2(2*moments['mu11'], moments['mu20']-moments['mu02'])]
    if grid.track is not None:
        angles.append(across_heading(grid.cells, grid.track[0], grid.res, grid.track))
    seen = []
    for angle in angles:
        if any(abs(math.remainder(angle-old, math.pi/2)) < math.radians(.5) for old in seen):
            continue
        seen.append(angle)
        yield angle
        yield angle + math.pi/2


def scan_zones(paths, hull, spacing, yaw, inset_m):
    """Clip centred, equally spaced lines directly against the water mask.

    Connectivity is independent of heading. Never rasterize an entire rotated
    lake or use rotated pixels as evidence that a line is navigable.
    """
    basis = rotation(yaw)
    limits = hull @ basis.T
    padding = np.abs(basis).sum(axis=1)*.5
    left, bottom = limits.min(axis=0)-padding
    right, top = limits.max(axis=0)+padding
    step = spacing/paths.res
    count = max(1, math.floor((top-bottom)/step + .5))
    start = (bottom+top-(count-1)*step)*.5
    zones, previous = [], []
    longest = 0.
    for row in range(count):
        y = start + row*step
        a, b = np.array(((left, y), (right, y))) @ basis
        spans = []
        for lo, hi in paths.intervals(a, b):
            length = (hi-lo)*(right-left)*paths.res
            if length <= 1e-7:
                continue
            trim = min(inset_m, length*.25)
            x0 = left+lo*(right-left)+trim/paths.res
            x1 = left+hi*(right-left)-trim/paths.res
            spans.append((x0, x1, length-2*trim))
            longest = max(longest, length-2*trim)
        # A zone continues only through a one-to-one overlap. A split at an
        # island starts new zones so the route needn't cross it on each row.
        matches = [[i for i, (l, h, _) in enumerate(previous) if max(l, x0) <= min(h, x1)]
                   for x0, x1, _ in spans]
        links = [i for indices in matches for i in indices]
        current = []
        for (x0, x1, length), indices in zip(spans, matches):
            if len(indices) == 1 and links.count(indices[0]) == 1:
                zone = previous[indices[0]][2]
            else:
                zone = len(zones)
                zones.append([])
            current.append((x0, x1, zone))
            ends = np.array(((x0, y), (x1, y))) @ basis
            zones[zone].append((length, tuple(paths.world(p) for p in ends)))
        previous = current
    minimum = min(.45, longest)
    return [lines for zone in zones
            if (lines := [line for length, line in zone if length >= minimum-1e-9])]


def order_route(paths, zones, reference):
    """Finish each zone before moving to the nearest reachable end of another."""
    segments = []
    here = reference
    pending = list(zones)
    while pending:
        options = []
        for i, zone in enumerate(pending):
            for reverse in (False, True):
                if reverse and len(zone) == 1:
                    continue
                line = zone[-1] if reverse else zone[0]
                for flip, point in enumerate(line):
                    options.append((math.dist(here, point), i, reverse, flip, point))
        best_length = math.inf
        for bound, i, reverse, flip, point in sorted(options):
            if bound >= best_length:
                break
            # The first reference only orients the fixed plan. Entry from the
            # current boat position is computed when the lease is granted.
            path = paths.connect(here, point) if segments else [here, point]
            distance = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            if distance < best_length:
                best_length, choice = distance, (i, reverse, flip, path)
        i, reverse, flip, arrival = choice
        lines = pending.pop(i)
        for j, line in enumerate(reversed(lines) if reverse else lines):
            a, b = line[::-1] if (j+flip)%2 else line
            if segments:
                path = arrival if j == 0 else paths.connect(here, a)
                segments.extend(Leg(p, q, "transfer") for p, q in zip(path, path[1:]) if p != q)
            segments.append(Leg(a, b, "lane"))
            here = b
    if not segments:
        raise ValueError('selected water area has no work line')
    return tuple(segments)

"""Adapt Cartographer maps and survey trajectories to the fixed sweep planner."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import subprocess

import cv2
import numpy as np

from ament_index_python.packages import get_package_prefix
from f1_localization.map_io import MapProfileError, load_occupancy, resolve_patrol_map
from .sweep import directions, envelope, label_water, order_route, scan_zones, water_mask
from .water_path import WaterPath


def read_survey(path):
    """Use the map-frame track saved by the gateway, or the optimized pbstream nodes."""
    path = Path(path).expanduser()
    track = path.with_suffix(".track.json")
    if track.is_file():
        try:
            data = json.loads(track.read_text())
            if data.get("frame_id") != "map":
                raise ValueError("frame_id must be map")
            indices = [data["fields"].index(axis) for axis in ("x", "y")]
            points = [[float(sample[i]) for i in indices] for sample in data["samples"]]
            if points and np.isfinite(points).all():
                return np.array(points)
            if points:
                raise ValueError("non-finite survey point")
        except (AttributeError, KeyError, IndexError, TypeError, ValueError) as exc:
            raise MapProfileError(f"地图轨迹 {track.name} 无效: {exc}") from exc

    pbstream = path.with_suffix(".pbstream")
    if not pbstream.is_file():
        return None
    binary = Path(get_package_prefix("f1_area_patrol")) / "lib/f1_area_patrol/patrol_survey"
    try:
        result = subprocess.run([str(binary), str(pbstream)], capture_output=True, text=True, check=True)
    except (OSError, subprocess.CalledProcessError) as exc:
        raise MapProfileError(f"无法读取 {pbstream.name} 的建图轨迹: {exc}") from exc
    points = np.fromstring(result.stdout, sep=" ").reshape(-1, 2)
    if not len(points) or not np.isfinite(points).all():
        raise MapProfileError(f"{pbstream.name} 缺少有效建图轨迹")
    return points


class WaterGrid:
    def __init__(self, occupancy, polygon=(), survey=None, *, outdoor=False):
        self.outdoor = outdoor
        self.map = occupancy
        self.res = occupancy.resolution_m
        self.origin = np.array([occupancy.origin_x_m, occupancy.origin_y_m])
        # Sweep planning uses ROS cells with y increasing upward. The map and display
        # masks use image rows with y increasing downward.
        cells = np.full((occupancy.height, occupancy.width), -1, np.int8)
        cells[np.flipud(occupancy.free).astype(bool)] = 0
        cells[np.flipud(occupancy.occupied).astype(bool)] = 100
        self.cells = cells
        boundary = None
        if polygon is not None and len(polygon):
            if len(polygon) < 6 or len(polygon) % 2 or not np.isfinite(polygon).all():
                raise MapProfileError("work_polygon_xy requires at least three finite map-frame vertices")
            boundary = self.pixels(np.asarray(polygon).reshape(-1, 2))
        track = None
        if survey is not None:
            track = self.pixels(survey)
            track = track[((track >= 0) & (track < cells.shape[::-1])).all(axis=1)]
            if not len(track):
                raise MapProfileError("建图轨迹与所选栅格地图没有交集")
        if track is not None and not outdoor:
            water, self.source = water_mask(cells, track, boundary)
        else:
            # A dedicated water map already defines its measured and inferred
            # extent. A survey hull would discard valid water beyond the track.
            water = cells == 0
            self.source = "water_map" if outdoor else "free_grid"
            if boundary is not None:
                extent = np.zeros_like(cells, dtype=np.uint8)
                cv2.fillPoly(extent, [boundary], 1)
                water &= extent.astype(bool)
                self.source = "boundary"
        self.water = np.asarray(water, dtype=bool)
        self.track = track
        # Select once, before projecting any candidate direction. Survey votes
        # take precedence, with area breaking ties or supplying the fallback.
        labels, count = label_water(self.water)
        if not count:
            raise MapProfileError("所选水域没有已知空闲栅格")
        region = self.water
        if count > 1:
            votes = (np.bincount(labels[track[:, 1], track[:, 0]], minlength=count+1)
                     if track is not None else np.zeros(count+1, dtype=int))
            sizes = np.bincount(labels.ravel())
            selected = max(range(1, count+1), key=lambda i: (votes[i], sizes[i]))
            region = labels == selected
        self.paths = WaterPath(region, self.origin, self.res)
        self.reference = self.paths.world(track[0] + .5) if track is not None else (0., 0.)

    @classmethod
    def load(cls, path, polygon=()):
        selected = resolve_patrol_map(path)
        return cls(load_occupancy(selected), polygon, read_survey(path),
                   outdoor=selected.name.endswith(".water.yaml"))

    def pixels(self, points):
        return np.floor((points - self.origin) / self.res + 1e-9).astype(np.int32)

    def cell(self, x, y):
        col = math.floor((x - self.map.origin_x_m) / self.res)
        row = self.map.height - 1 - math.floor((y - self.map.origin_y_m) / self.res)
        return row, col


@dataclass
class Plan:
    legs: tuple
    region: np.ndarray
    band: np.ndarray
    disconnected_m2: float
    skipped_m2: float
    spacing: float


def mark_band(mask, grid, start, end, width, region=None):
    a, b = grid.cell(*start), grid.cell(*end)
    # Disk in metres around the observed segment, sampled at cell centres.
    radius = width/(2*grid.res)
    # Clip against the bounding box before computing segment distances.
    lo = np.maximum(np.minimum(a, b)-math.ceil(radius), 0)
    hi = np.minimum(np.maximum(a, b)+math.ceil(radius)+1, mask.shape)
    if np.any(hi <= lo):
        return 0
    rr, cc = np.ogrid[lo[0]:hi[0], lo[1]:hi[1]]
    x, y = grid.map.xy(cc, rr)
    dx, dy = end[0]-start[0], end[1]-start[1]
    t = np.clip(((x-start[0])*dx+(y-start[1])*dy)/(dx*dx+dy*dy), 0, 1) if dx or dy else 0
    view = np.s_[lo[0]:hi[0], lo[1]:hi[1]]
    before = np.count_nonzero(mask[view])
    covered = (x-start[0]-t*dx)**2+(y-start[1]-t*dy)**2 <= (width/2)**2+1e-12
    mask[view] |= covered if region is None else covered & region[view]
    return int(np.count_nonzero(mask[view])-before)


def _coverage(grid, region, spacing, zones):
    band = np.zeros_like(region)
    for zone in zones:
        for a, b in zone:
            # Bound the temporary distance arrays for a long diagonal by
            # splitting it into collinear pieces. Their capsule union is exact.
            dx, dy = b[0]-a[0], b[1]-a[1]
            parts = max(1, math.ceil(min(abs(dx), abs(dy))/max(spacing, 64*grid.res)))
            start = a
            for i in range(1, parts+1):
                end = a[0] + dx*i/parts, a[1] + dy*i/parts
                mark_band(band, grid, start, end, spacing, region)
                start = end
    return band


def plan(grid, spacing, heading_deg=None):
    if not math.isfinite(spacing) or spacing < grid.res:
        raise MapProfileError("航线间距必须至少为一个地图栅格")
    if heading_deg is not None and not math.isfinite(heading_deg):
        raise MapProfileError("无效的作业航向")
    region = np.flipud(grid.paths.mask)
    hull = envelope(grid.paths.mask)
    candidates = []
    inset_m = .35 if grid.outdoor else .50
    for yaw in directions(grid, hull, heading_deg):
        zones = scan_zones(grid.paths, hull, spacing, yaw, inset_m)
        if not zones:
            continue
        lines = [line for zone in zones for line in zone]
        covered = np.count_nonzero(_coverage(grid, region, spacing, zones))
        length = math.fsum(math.dist(a, b) for a, b in lines)
        candidates.append((covered, len(lines), length/len(lines), zones))
    if not candidates:
        raise MapProfileError("所选水域没有可航的作业线栅格")

    # Use the union on the same original region for every candidate. A short
    # plan that omits part of the lake cannot win on turn count. Allow only
    # 1% of the best area for rasterisation differences between directions.
    best_area = max(c[0] for c in candidates)
    eligible = [c for c in candidates if c[0] >= .99*best_area]
    # Compare mean usable pass length before turns. Do not prefer a few
    # millimetres of extra length over a simpler connection on a coarse grid.
    longest_mean = max(c[2] for c in eligible)
    eligible = [c for c in eligible if c[2] >= longest_mean-grid.res]
    fewest = min(c[1] for c in eligible)
    best = None
    for covered, count, mean_length, zones in eligible:
        if count != fewest:
            continue
        legs = order_route(grid.paths, zones, grid.reference)
        transfers = [math.dist(leg.start, leg.end) for leg in legs if leg.kind == "transfer"]
        score = len(transfers), math.fsum(transfers), -mean_length, -covered
        if best is None or score < best[0]:
            best = score, legs, zones
    _, legs, zones = best
    if not all(grid.paths.visible(leg.start, leg.end) for leg in legs):
        raise MapProfileError("规划航段经过未知、占用或不连通水域")
    band = _coverage(grid, region, spacing, zones)
    area = grid.res**2
    water_cells = np.count_nonzero(grid.water)
    disconnected = (water_cells - np.count_nonzero(region)) * area
    skipped = (np.count_nonzero(grid.map.free) - water_cells) * area
    return Plan(legs, region, band, float(disconnected), float(skipped), spacing)

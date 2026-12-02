"""Adapt Cartographer maps and survey trajectories to the fixed sweep planner."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import subprocess

import cv2
import numpy as np

from ament_index_python.packages import get_package_prefix
from f1_localization.map_io import MapProfileError, load_occupancy
from .sweep import SweepGrid, across_heading, label_water, order_route, rotation, scan_zones, water_mask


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
    def __init__(self, occupancy, polygon=(), survey=None):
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
        if survey is not None:
            track = self.pixels(survey)
            track = track[((track >= 0) & (track < cells.shape[::-1])).all(axis=1)]
            if not len(track):
                raise MapProfileError("建图轨迹与所选栅格地图没有交集")
            water, self.source = water_mask(cells, track, boundary)
        else:
            # Standalone YAML/PGM maps have no survey. Use the declared polygon or
            # known free raster and a map-fixed reference, including for CLI preview.
            water = cells == 0
            if boundary is not None:
                extent = np.zeros_like(cells, dtype=np.uint8)
                cv2.fillPoly(extent, [boundary], 1)
                water &= extent.astype(bool)
            components, count = label_water(water)
            if not count:
                raise MapProfileError("所选水域没有已知空闲栅格")
            sizes = np.bincount(components.ravel())
            rows, cols = np.nonzero(components == 1 + sizes[1:].argmax())
            coords = np.column_stack((cols, rows))
            ref = coords[np.argmin(np.sum(((coords + .5)*self.res + self.origin)**2, axis=1))]
            # These points supply orientation and component votes for raster-only maps.
            track = np.vstack((ref, coords))
            self.source = "boundary" if boundary is not None else "free_grid"
        self.water = np.asarray(water, dtype=bool)
        self.track = track

    @classmethod
    def load(cls, path, polygon=()):
        return cls(load_occupancy(path), polygon, read_survey(path))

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


def plan(grid, spacing, heading_deg=None):
    if not math.isfinite(spacing) or spacing < grid.res:
        raise MapProfileError("航线间距必须至少为一个地图栅格")
    y, x = np.nonzero(grid.water)
    if not len(x):
        raise MapProfileError("所选水域没有已知空闲栅格")
    stride = max(1, math.ceil(spacing / grid.res))
    pitch = spacing / stride
    yaw = (across_heading(grid.cells, grid.track[0], grid.res, grid.track)
           if heading_deg is None else math.radians(heading_deg))
    if not math.isfinite(yaw):
        raise MapProfileError("无效的作业航向")
    basis = rotation(yaw)
    corners = np.array([(x.min(), y.min()), (x.max()+1, y.min()),
                        (x.min(), y.max()+1), (x.max()+1, y.max()+1)])
    limits = (corners * grid.res + grid.origin) @ basis.T
    origin = limits.min(axis=0)
    cols, rows = np.ceil(np.ptp(limits, axis=0)/pitch).astype(int) + 1
    yy, xx = np.indices((rows, cols))
    world = (np.stack((xx, yy), axis=-1)*pitch + origin) @ basis
    ij = grid.pixels(world)
    valid = ((ij >= 0) & (ij < grid.cells.shape[::-1])).all(axis=-1)
    valid[valid] = grid.water[ij[..., 1][valid], ij[..., 0][valid]]
    labels, count = label_water(valid)
    if not count:
        raise MapProfileError("所选水域没有可航的作业线栅格")
    survey_xy = (grid.track + .5) * grid.res + grid.origin
    survey = (survey_xy @ basis.T - origin) / pitch
    samples = np.rint(survey).astype(int)
    samples = samples[((samples >= 0) & (samples < [cols, rows])).all(axis=1)]
    visits = np.bincount(labels[samples[:, 1], samples[:, 0]], minlength=count+1)
    sizes = np.bincount(labels.ravel(), minlength=count+1)
    selected = max(range(1, count+1), key=lambda i: (visits[i], sizes[i]))
    mask = labels == selected
    yy, xx = np.nonzero(mask)
    nearest = np.argmin((xx - survey[0, 0])**2 + (yy - survey[0, 1])**2)
    sweep = SweepGrid(mask, origin, basis, pitch)
    legs = order_route(sweep, scan_zones(sweep, stride), (int(xx[nearest]), int(yy[nearest])))

    # Recover the selected water component on the original map for the ROS region
    # and measured coverage. Rotated samples can represent the same map cell.
    water_labels, _ = label_water(grid.water)
    votes = water_labels[ij[..., 1][mask], ij[..., 0][mask]]
    component = np.bincount(votes).argmax()
    region = np.flipud(water_labels == component)
    band = np.zeros_like(region)
    for leg in legs:
        if leg.kind == "lane":
            mark_band(band, grid, leg.start, leg.end, spacing, region)
    area = grid.res**2
    disconnected = (grid.water.sum() - region.sum()) * area
    skipped = (grid.map.free.sum() - grid.water.sum()) * area
    return Plan(legs, region, band, float(disconnected), float(skipped), spacing)

"""Route quality, original-grid connectivity, outdoor selection and CLI checks."""
import json
import math
import sys

import cv2
import numpy as np
import pytest

from f1_area_patrol import preview
from f1_area_patrol.mission import Mission, Output, Settings
from f1_area_patrol.planner import Plan, WaterGrid, plan
from f1_area_patrol.sweep import Leg
from f1_area_patrol.water_path import WaterConnectionError
from f1_localization.map_io import MapProfileError, Occupancy


def grid_from_mask(mask, resolution=.1, **kwargs):
    free = np.flipud(mask).astype(np.uint8)
    return WaterGrid(Occupancy(resolution, 0., 0., free.shape[1], free.shape[0],
                               free, np.zeros_like(free), free), **kwargs)


def lanes(route):
    return [leg for leg in route.legs if leg.kind == "lane"]


@pytest.mark.parametrize("angle", [0., 23., 30., 45., 90.])
def test_long_axis_of_120_by_40_lake(angle):
    raster = np.zeros((1400, 1400), np.uint8)
    box = cv2.boxPoints(((700, 700), (1200, 400), angle))
    cv2.fillConvexPoly(raster, box.astype(np.int32), 1)
    grid = grid_from_mask(raster, outdoor=True)
    route = plan(grid, 4.)
    assert len(lanes(route)) == 10 and len(route.legs) == 19
    assert all(math.dist(s.start, s.end) > 118 for s in lanes(route))
    assert route.band.sum() > .99*route.region.sum()
    if angle == 0:
        assert len(lanes(plan(grid, 4., heading_deg=90.))) == 30


def test_coverage_has_priority_over_omitting_a_long_narrow_branch():
    mask = np.zeros((80, 240), bool)
    mask[:12, :] = True
    mask[:, :40] = True
    grid = grid_from_mask(mask)
    short = plan(grid, 4., heading_deg=0.)
    chosen = plan(grid, 4.)
    assert len(lanes(short)) == 2 and short.band.sum() < .6*short.region.sum()
    assert len(lanes(chosen)) == 6 and chosen.band.sum() > .99*chosen.region.sum()


def test_original_component_votes_and_one_cell_neck_survive_rotation():
    free = np.ones((70, 130), bool)
    free[:, 53] = False
    free[:, 24:26] = False
    free[9, 24:26] = True
    grid = grid_from_mask(free, survey=np.array([[1., 2.], [4., 2.]]), outdoor=True)
    route = plan(grid, 1., heading_deg=37.)
    assert np.array_equal(route.region[:, :53], np.flipud(free[:, :53]))
    assert not route.region[:, 53:].any()
    assert route.disconnected_m2 == pytest.approx(70*76*.01)
    assert all(grid.paths.visible(s.start, s.end) for s in route.legs)
    assert any(s.kind == "transfer" and min(s.start[0], s.end[0]) < 2.5 <
               max(s.start[0], s.end[0]) for s in route.legs)
    with pytest.raises(WaterConnectionError):
        Mission(grid, route, Settings(), (8., 2.))


def test_supercover_corner_edge_and_subcell_graze():
    free = np.ones((10, 10), bool)
    free[4, 5] = False
    grid = grid_from_mask(free, 1.)
    paths = grid.paths
    # Both endpoints and both diagonal cells are free. The fourth cell at
    # (5, 5) is blocked, including a crossing just below this exact corner.
    assert not paths.visible((2.5, 2.5), (7.5, 7.5))
    assert not paths.visible((2.5, 2.5), (7.5, 7.49999))
    assert not paths.visible((2.5, 5.), (7.5, 5.))
    assert not paths.visible((5., 2.5), (5., 7.5))
    assert paths.visible((2.5, 2.5), (7.5, 7.50001))
    assert paths.visible((2.5, 5.001), (7.5, 5.001))
    assert not paths.contains((5., 5.))
    for a, b in [((2.5, 2.5), (7.5, 7.5)), ((2.5, 5.), (7.5, 5.))]:
        points = paths.connect(a, b)
        assert len(points) >= 3
        assert all(paths.visible(p, q) for p, q in zip(points, points[1:]))
    route = plan(grid, 10., heading_deg=45.)
    assert len(lanes(route)) == 2  # the diagonal must split at the touched corner
    assert all(paths.visible(s.start, s.end) for s in route.legs)


def test_entry_around_wall_even_within_arrival_tolerance_and_after_drift():
    free = np.ones((60, 100), bool)
    free[:55, 50] = False
    grid = grid_from_mask(free, .05)
    leg = Leg((2.6, 1.5), (4.7, 1.5), "lane")
    route = Plan((leg,), np.flipud(free), np.zeros_like(free), 0., 0., .8)
    start = (2.45, 1.5)
    mission = Mission(grid, route, Settings(), start)
    assert math.dist(start, leg.start) < mission.tolerance(leg)
    assert len(mission.entries) > 1 and any(s.end[1] > 2.75 for s in mission.entries)
    for step in list(mission.entries):
        assert grid.paths.visible(step.start, step.end)
        assert mission.update((*step.end, 0.)) == Output()
    assert not mission.entry and not mission.observed_cells
    mission.resume(start)
    assert mission.update((*start, 0.)) == Output() and mission.entry
    assert not mission.observed_cells
    assert all(grid.paths.visible(s.start, s.end) for s in mission.entries)
    with pytest.raises(WaterConnectionError):
        mission.update((2.52, 1.5, 0.))


def test_steering_hysteresis_does_not_take_a_shortcut_through_the_wall():
    free = np.ones((60, 100), bool)
    free[:55, 50] = False
    grid = grid_from_mask(free, .05)
    leg = Leg((2.6, 1.5), (4.7, 1.5), "lane")
    route = Plan((leg,), np.flipud(free), np.zeros_like(free), 0., 0., .8)
    pose, yaw = (2.45, 1.5), 0.
    mission = Mission(grid, route, Settings(), pose)
    for _ in range(1200):
        demand = mission.update((*pose, yaw))
        if mission.index == len(mission.legs):
            break
        if demand.direction in ("LEFT", "RIGHT"):
            yaw += .04 if demand.direction == "LEFT" else -.04
        if demand.direction == "FORWARD":
            next_pose = pose[0]+.012*math.cos(yaw), pose[1]+.012*math.sin(yaw)
            assert grid.paths.visible(pose, next_pose)
            pose = next_pose
    assert mission.finished_lanes == 1


def test_outdoor_drift_toward_unknown_corrects_early_and_pause_resets_course():
    free = np.ones((60, 300), bool)
    grid = grid_from_mask(free, .1, outdoor=True)
    leg = Leg((.5, 5.5), (29., 5.5), "lane")
    route = Plan((leg,), np.flipud(free), np.zeros_like(free), 0., 0., 4.)
    mission = Mission(grid, route, Settings.preset(True), leg.start)
    assert mission.update((*leg.start, 0.)) == Output("FORWARD", 25)
    # Bow still parallel to the lane. The last displacement predicts a
    # crossing of the water edge before the nominal lookahead point.
    assert mission.update((.8, 5.68, 0.)) == Output("RIGHT", 15)
    assert mission.update((.8, 5.68, -.04)) == Output("RIGHT", 15)
    assert mission.update((.8, 5.68, -.12)) == Output("FORWARD", 25)
    mission.resume((1.1, 5.85))
    assert mission.update((1.1, 5.85, -.1)) == Output("FORWARD", 25)
    with pytest.raises(WaterConnectionError):
        mission.update((1.5, 6.01, 0.))


@pytest.mark.parametrize("outdoor,length,width,current,expected", [
    (True, 40, 12, -.025, 3),
    (True, 40, 12, .025, 3),
    (True, 120, 40, .015, 10),
    (False, 12, 4, .015, 5),
])
def test_long_lanes_with_cross_current_and_delayed_turn_response(outdoor, length, width, current, expected):
    res = .2 if outdoor else .05
    free = np.ones((round(width/res), round(length/res)), bool)
    grid = grid_from_mask(free, res, outdoor=outdoor)
    settings = Settings.preset(outdoor)
    route = plan(grid, settings.lane_spacing_m)
    mission = Mission(grid, route, settings, route.legs[0].start)
    x, y = route.legs[0].start
    yaw = speed = yaw_rate = 0.
    # Synthetic 10 Hz kinematic feedback with inertial lag. These values
    # only exercise the follower and are not calibrated vessel dynamics.
    # Keep the model gain fixed when changing the patrol drive setting.
    metres_per_second_per_percent = .5 / 18
    for _ in range(40000):
        demand = mission.update((x, y, yaw))
        if mission.index == len(mission.legs):
            break
        target = metres_per_second_per_percent*demand.percent if demand.direction == "FORWARD" else 0.
        speed += (target-speed)*.1/.45
        yaw_rate += (dict(LEFT=.52, RIGHT=-.52).get(demand.direction, 0.)-yaw_rate)*.1/.25
        yaw += .1*yaw_rate
        x += .1*speed*math.cos(yaw)
        y += .1*(speed*math.sin(yaw)+current)
    assert mission.index == len(mission.legs)
    assert mission.finished_lanes == mission.total_lanes == expected
    assert mission.observed_cells / mission.region_cells > .85


def test_water_layer_uses_original_track_without_hull_and_honours_polygon(outdoor_map):
    grid = WaterGrid.load(outdoor_map)
    assert grid.outdoor and grid.source == "water_map"
    assert np.array_equal(grid.track[0], [80, 30])
    assert (grid.res, grid.map.width, grid.map.height) == (.1, 240, 100)
    route = plan(grid, 4.)
    assert route.region[grid.cell(1., 1.)] and route.region[grid.cell(-5., 1.)]
    assert not route.region[grid.cell(6., 2.)]  # island
    assert not route.region[grid.cell(12.05, 2.)]  # unknown
    assert not route.region[grid.cell(14., 2.)]  # disconnected
    assert route.disconnected_m2 == pytest.approx(39.)
    box = [-1., -1., 3., -1., 3., 3., -1., 3.]
    clipped = WaterGrid.load(outdoor_map, polygon=box)
    assert clipped.outdoor and clipped.source == "boundary"
    assert not plan(clipped, 4.).region[grid.cell(-5., 1.)]
    outdoor_map.with_suffix(".water.meta.json").unlink()
    with pytest.raises(MapProfileError, match="水域地图无效"):
        WaterGrid.load(outdoor_map)


def test_preview_uses_outdoor_preset_and_allows_manual_spacing(outdoor_map, monkeypatch, capsys):
    png = outdoor_map.with_suffix(".png")
    for args, expected in [([], 4.), (["--spacing", "1.5"], 1.5)]:
        monkeypatch.setattr(sys, "argv", ["patrol_preview", str(outdoor_map),
                            "--start", "1", "1", "--png", str(png), *args])
        preview.main()
        report = json.loads(capsys.readouterr().out)
        assert report["outdoor"] and report["lane_spacing_m"] == expected
        assert report["lanes"] >= 2 and cv2.imread(str(png)) is not None

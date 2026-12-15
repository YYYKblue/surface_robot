import json
import math

import numpy as np
import pytest

from f1_localization.map_io import Occupancy
from f1_area_patrol.mission import Mission, Output, Settings
from f1_area_patrol.planner import Plan, WaterGrid, plan, read_survey
from f1_area_patrol.sweep import Leg


def water(free, **kwargs):
    return WaterGrid(Occupancy(.05, 0., 0., free.shape[1], free.shape[0], free, 1-free, free), **kwargs)


def rectangular_route():
    g = water(np.ones((60, 100), np.uint8))
    legs = (Leg((.5, .5), (4.5, .5), "lane"), Leg((4.5, .5), (4.5, 1.3), "transfer"),
            Leg((4.5, 1.3), (.5, 1.3), "lane"))
    mask = np.ones(g.map.free.shape, bool)
    return g, Plan(legs, mask, np.zeros_like(mask), 0., 0., .8)


def test_centered_lines_and_bank_inset():
    g = water(np.ones((48, 96), np.uint8))
    p = plan(g, .80, heading_deg=0.)
    lanes = [leg for leg in p.legs if leg.kind == "lane"]
    assert len(lanes) == 3
    ys = sorted(leg.start[1] for leg in lanes)
    assert np.diff(ys) == pytest.approx([.8, .8])
    # The continuous water boundary is at 48 * res, including the last cell.
    assert ys[0] == pytest.approx(48*g.res - ys[-1])
    for leg in lanes:
        assert sorted((leg.start[0], leg.end[0])) == pytest.approx([.35, 4.45])
    assert all(a.end == b.start for a, b in zip(p.legs, p.legs[1:]))
    assert np.all(p.region) and p.band.any()


def test_island_links_and_disconnected_water():
    free = np.ones((100, 210), np.uint8)
    free[:, 110:120] = 0
    free[30:56, 40:55] = 0
    free[76:, :17] = 0
    g = water(free)
    p = plan(g, .4, heading_deg=0.)
    assert p.disconnected_m2 == pytest.approx(free[:, 120:].sum() * g.res**2)
    assert np.array_equal(p.region[:, :110], free[:, :110]) and not p.region[:, 110:].any()
    for leg in p.legs:
        for xy in np.linspace(leg.start, leg.end, 100):
            assert p.region[g.cell(*xy)]
    assert all(a.end == b.start for a, b in zip(p.legs, p.legs[1:]))


def test_survey_hull_boundary_and_standalone_track_file(tmp_path):
    track = np.array([[.5, .5], [4., .5], [4., 2.], [.5, 2.]])
    path = tmp_path / "lake.yaml"
    path.with_suffix(".track.json").write_text(json.dumps(dict(frame_id="map", fields=["y", "x"],
        samples=[[y, x] for x, y in track])))
    assert np.array_equal(read_survey(path), track)
    free = np.ones((80, 120), np.uint8)
    grid = water(free, survey=track)
    assert grid.source == "survey_hull"
    route = plan(grid, .80, heading_deg=0.)
    assert route.region[grid.cell(1., 1.)] and not route.region[grid.cell(4.5, 2.5)]
    grid = water(free, survey=track, polygon=[.3, .3, 5., .3, 5., 3., .3, 3.])
    assert grid.source == "boundary" and plan(grid, .8).region[grid.cell(4.5, 2.5)]


@pytest.mark.parametrize("point,waypoint,reverse,segment_count", [
    ((.55, .52), 0, False, 3),
    ((4.45, .49), 1, False, 2),
    ((4.46, 1.31), 2, True, 2),
    ((.51, 1.3), 3, True, 3)])
def test_start_at_nearest_waypoint_then_longer_distance(point, waypoint, reverse, segment_count):
    g, route = rectangular_route()
    m = Mission(g, route, Settings(), point)
    assert (m.waypoint, m.reverse, len(m.legs)) == (waypoint, reverse, segment_count)
    assert not m.entry
    assert m.legs[0].start == ([route.legs[0].start] + [s.end for s in route.legs])[waypoint]
    assert m.legs[-1].end == (route.legs[0].start if reverse else route.legs[-1].end)


def test_tie_forward_and_no_entry_from_outside_map():
    g, p = rectangular_route()
    p.legs = (Leg((.5, .5), (2.5, .5), "lane"), Leg((2.5, .5), (4.5, .5), "lane"))
    with pytest.raises(ValueError, match="连通水域"):
        Mission(g, p, Settings(), (2.5, -1.))
    m = Mission(g, p, Settings(), (2.5, .1))
    assert m.waypoint == 1 and not m.reverse
    assert m.entry == Leg((2.5, .1), (2.5, .5), "entry")
    assert m.update((2.5, .1, math.pi/2)) == Output("FORWARD", 18)
    assert m.update((2.5, .5, math.pi/2)) == Output()
    assert m.entry is None and m.index == m.observed_cells == 0


def test_hysteresis_slowdown_end_tolerance_and_excess_overshoot():
    g, p = rectangular_route()
    m = Mission(g, p, Settings(), p.legs[0].start)
    assert m.update((.5, .5, math.radians(16))) == Output("RIGHT", 15)
    assert m.update((.5, .5, math.radians(9))) == Output("FORWARD", 18)
    assert m.update((.5, .5, math.radians(19))) == Output("FORWARD", 18)
    assert m.update((.5, .5, math.radians(-21))) == Output("LEFT", 15)
    assert m.update((4.2, .5, 0.)) == Output("FORWARD", 14)
    assert m.update((4.53, .88, 0.)) == Output()
    assert m.index == m.finished_lanes == 1
    assert m.update((4.5, .6, 0.)) == Output("LEFT", 15)
    assert m.update((4.5, 1.11, math.pi/2)) == Output()
    assert m.index == 2
    with pytest.raises(ValueError, match="越过"):
        m.update((.49, 1.71, math.pi))


def test_short_leg_and_stationary_feedback():
    g, p = rectangular_route()
    p.legs = (Leg((2., 1.), (2.25, 1.), "lane"),)
    m = Mission(g, p, Settings(), (2., 1.))
    for _ in range(1100):
        assert m.update((2., 1., math.pi/2)) == Output("RIGHT", 15)
        assert m.update((2., 1., 0.)) == Output("FORWARD", 14)
    assert m.update((2.14, 1., 0.)) == Output("FORWARD", 14)
    assert m.update((2.16, 1., 0.)) == Output()


@pytest.mark.parametrize("xy", [(.7, .3), (4.56, 1.27), (.3, 1.7)])
def test_drive_sequence_and_coverage(xy):
    g, route = rectangular_route()
    m = Mission(g, route, Settings(), xy)
    x, y = xy
    yaw = 0.
    for _ in range(4000):
        demand = m.update((x, y, yaw))
        if m.index == len(m.legs):
            break
        if demand.direction in ("LEFT", "RIGHT"):
            yaw += .04 if demand.direction == "LEFT" else -.04
        if demand.direction == "FORWARD":
            x += .012*math.cos(yaw)
            y += .012*math.sin(yaw)
    assert m.index == len(m.legs) and m.finished_lanes == m.total_lanes
    assert 0 < m.observed_cells <= m.region_cells

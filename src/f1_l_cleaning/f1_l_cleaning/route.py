"""Validate a directed open wall chain for the single left brush."""
import math

from f1_pool_cleaning.geometry import PoolModel, wrap


def build_l_route(route_xy, config):
    values = list(route_xy)
    if len(values) < 4 or len(values) % 2 or not all(math.isfinite(v) for v in values):
        raise ValueError("route_xy must contain at least two finite map points: [x0, y0, x1, y1, ...]")
    route = PoolModel.from_polyline(
        list(zip(values[::2], values[1::2])), frame=config.map_frame,
        wall_target_m=config.wall_target_m, corner_exclusion_m=config.corner_exclusion_m,
        endpoint_margin_m=config.endpoint_margin_m)
    for first, second in zip(route.edges, route.edges[1:]):
        turn = wrap(second.yaw_rad - first.yaw_rad)
        if abs(abs(turn) - math.pi) < 1e-6:
            raise ValueError("open route must not reverse along the same wall")
    for edge in route.edges:
        if config.front_stop_m >= edge.length_m - edge.entry_s_m:
            raise ValueError(f"墙段 {edge.id} 长 {edge.length_m:.3f} m，须大于 "
                             f"{edge.entry_s_m + config.front_stop_m:.3f} m"
                             f"（入口余量 {edge.entry_s_m:.3f} m，front_stop_m {config.front_stop_m:.3f} m）")
    return route

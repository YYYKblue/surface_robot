"""Map-dependent eligibility for the operator's on-demand task processes."""
from dataclasses import fields
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml


TASK_CONFIGS = {
    "rectangle": ("rectangle_config", "f1_pool_cleaning", "pool_cleaning.yaml"),
    "l": ("l_config", "f1_l_cleaning", "l_cleaning.yaml"),
    "area_patrol": ("patrol_config", "f1_area_patrol", "area_patrol.yaml"),
}


def config_path(kind, configured):
    argument, package, filename = TASK_CONFIGS[kind]
    path = (Path(configured).expanduser() if configured else
            Path(get_package_share_directory(package)) / "config" / filename)
    if not path.is_file():
        raise ValueError(f"{argument} parameter file does not exist or is not a file: {path}")
    return str(path)


def controller_parameters(config_file, node):
    document = yaml.safe_load(Path(config_file).read_text())
    params = {}
    for scope, values in document.items():
        if scope in ("/**", node, "/" + node):
            params.update(values["ros__parameters"])
    return params


def check_open_route(occupancy, params):
    from f1_l_cleaning.route import build_l_route
    from f1_pool_cleaning.config import Config
    from f1_pool_cleaning.map_profile import route_profile

    index = params.get("route_chain_index", 0)
    route = route_profile(occupancy, chain_index=index)
    effective = {**route.overrides(), **params}
    config = Config(**{f.name: effective[f.name] for f in fields(Config) if f.name in effective}).validate()
    build_l_route(effective["route_xy"], config)


def task_catalog(path, configs):
    from f1_localization.map_io import load_occupancy
    from f1_pool_cleaning.map_profile import rectangle_profile

    occupancy = load_occupancy(path, allow_empty_water=True)
    errors = {}
    for kind in TASK_CONFIGS:
        try:
            filename = config_path(kind, configs[kind])
            if kind != "area_patrol" and not occupancy.region.any():
                raise ValueError("地图尚无达到自由阈值的水域")
            if kind == "rectangle":
                rectangle_profile(occupancy)
            elif kind == "l":
                check_open_route(occupancy, controller_parameters(filename, "l_controller"))
            else:
                from f1_area_patrol.planner import WaterGrid
                from f1_area_patrol.mission import Settings
                params = controller_parameters(filename, "area_patrol")
                grid = WaterGrid.load(path, params.get("work_polygon_xy", ()))
                Settings.preset(grid.outdoor, params)
                if not grid.water.any():
                    raise ValueError("建图轨迹或作业区内没有可巡游的水域")
        except Exception as exc:
            errors[kind] = str(exc)
    return errors

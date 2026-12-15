"""Co-registered survey and navigation rasters with distinct extents."""
import json

import numpy as np
import pytest

from f1_localization.map_io import INFERRED_PIXEL


@pytest.fixture
def outdoor_map(tmp_path):
    path = tmp_path / "lake.yaml"
    path.with_suffix(".pgm").write_bytes(b"P5\n8 8\n255\n" + bytes([205])*64)
    path.write_text("image: lake.pgm\nresolution: 0.05\norigin: [-1,-1,0]\n"
                    "free_thresh: 0.196\noccupied_thresh: 0.65\nwater_mode: outdoor\n")
    path.with_suffix(".track.json").write_text(json.dumps(dict(
        frame_id="map", fields=["x", "y"], samples=[[0, 0], [2, 0], [2, 2], [0, 2]])))
    pixels = np.full((100, 240), INFERRED_PIXEL, np.uint8)
    pixels[40:80, 70:110] = 254  # measured water
    pixels[:, 200] = 205        # unknown strip splits the lake
    pixels[35:60, 130:150] = 0  # island
    path.with_suffix(".water.pgm").write_bytes(b"P5\n240 100\n255\n"+pixels.tobytes())
    path.with_suffix(".water.yaml").write_text(
        "image: lake.water.pgm\nresolution: 0.1\norigin: [-8,-3,0]\n"
        "free_thresh: 0.196\noccupied_thresh: 0.65\nnegate: 0\n")
    path.with_suffix(".water.meta.json").write_text(json.dumps(dict(
        version=1, frame_id="map", mode="outdoor", inferred_pixel=INFERRED_PIXEL,
        resolution=.1, origin=[-8,-3,0], observations=25, map_from_enu=[0., 0., 0.],
        datum="f1_gga_v2:23.25000000:114.25000000",
        no_echo_radius_m=10., height=pixels.shape[0], width=pixels.shape[1])))
    return path

from pathlib import Path
import base64
import json
import re
import zlib

import cv2
import numpy as np
import pytest
import yaml

from operator_gateway.map_store import MapStore


def triplet(directory, name):
    directory = Path(directory)
    (directory / (name + '.pbstream')).write_bytes(b'fixture-state')
    cv2.imwrite(str(directory / (name + '.pgm')), np.array([[0, 255], [205, 255]], dtype=np.uint8))
    (directory / (name + '.yaml')).write_text(yaml.safe_dump(dict(
        image=str(directory / (name + '.pgm')), resolution=.05, origin=[1., 2., 0.],
        negate=0, occupied_thresh=.65, free_thresh=.196)))


def write_water(directory, name, **extra):
    root = Path(directory)
    pixels = np.array([[0, 254, 230], [205, 230, 254]], np.uint8)
    cv2.imwrite(str(root / (name + ".water.pgm")), pixels)
    geom = dict(resolution=.2, origin=[-8., -3., 0.])
    (root / (name + ".water.yaml")).write_text(yaml.safe_dump(dict(
        image=name + ".water.pgm", **geom, free_thresh=.196, occupied_thresh=.65, negate=0)))
    (root / (name + ".water.meta.json")).write_text(json.dumps(dict(**geom,
        version=1, frame_id="map", mode="outdoor", inferred_pixel=230,
        map_from_enu=[1., 2., .1], datum="f1_gga_v2:23.25000000:114.25000000",
        observations=42, width=3, height=2, no_echo_radius_m=4.5, **extra)))


def test_outdoor_snapshot_is_one_catalog_entry_kept_across_retry_and_deleted_together(tmp_path):
    store = MapStore(tmp_path)
    transaction = store.reserve("湖区", [(1, 1., 2., 0., "gnss_imu", 0)], "outdoor")
    triplet(transaction["directory"], "湖区")
    with pytest.raises(ValueError, match="水域地图"):
        store.publish(transaction)
    assert not store.catalog()
    assert store.recovered() == [transaction]
    write_water(transaction["directory"], "湖区", water_capacity_exceeded=True)
    assert store.export_resolution(store.recovered()[0], .05) == .2
    saved = store.publish(store.recovered()[0])
    assert len(saved["paths"]) == 7
    assert len(store.catalog()) == 1
    entry = store.catalog()[0]
    assert entry["water_mode"] == "outdoor" and entry["no_echo_radius_m"] == 4.5
    assert entry["water_resolution_m"] == .2
    assert entry["water_capacity_exceeded"]
    assert store.preview("湖区")["data"] == [-1, 10, 0, 100, 0, 10]
    m = store.display_map("湖区")
    assert m["origin"] == dict(x=-8., y=-3., yaw=0.)
    assert zlib.decompress(base64.b64decode(m["data_zlib_base64"])) == bytes([0, 3, 1, 2, 1, 3])
    store.delete("湖区")
    assert not store.catalog()
    assert not any(Path(p).exists() for p in saved["paths"])


@pytest.mark.parametrize("damage", ["missing", "dimensions", "origin", "color", "bad_yaml", "indoor"])
def test_outdoor_corruption_never_falls_back_to_raw(tmp_path, damage):
    store = MapStore(tmp_path)
    triplet(store.root, "lake")
    write_water(store.root, "lake")
    if damage == "missing":
        store.path("lake", ".water.pgm").unlink()
    if damage in ("dimensions", "origin"):
        path = store.path("lake", ".water.meta.json")
        info = json.loads(path.read_text())
        info.update(dict(width=4) if damage == "dimensions" else dict(origin=[1., 2., 0.]))
        path.write_text(json.dumps(info))
    if damage == "color":
        cv2.imwrite(str(store.path("lake", ".water.pgm")), np.full((2, 3), 244, np.uint8))
    if damage == "bad_yaml":
        store.path("lake", ".water.yaml").write_text("origin: [")
    if damage == "indoor":
        path = store.path("lake", ".yaml")
        path.write_text(path.read_text()+"water_mode: indoor\n")
    assert not store.catalog()[0]["valid"]
    with pytest.raises(ValueError, match="水域地图"):
        store.display_map("lake")


@pytest.mark.parametrize('name', ['../escape', '/tmp/map', 'a/b', 'a\\b', '..', 'a.yaml', 'CON', 'bad:name', 'x'*81])
def test_name_rejects_paths_and_windows_reserved_names(name):
    with pytest.raises(ValueError):
        MapStore.name(name)


def test_publication_timestamp_collision_relative_yaml_and_preview(tmp_path):
    store = MapStore(tmp_path)
    first = store.reserve(' 一号池 ')
    triplet(first['directory'], first['name'])
    saved = store.publish(first)
    assert saved['name'] == '一号池'
    assert all(Path(path).is_file() for path in saved['paths'])
    assert yaml.safe_load(store.path('一号池', '.yaml').read_text())['image'] == '一号池.pgm'
    assert store.reserve('一号池')['name'] == '一号池_01'
    assert re.fullmatch(r'\d{8}_\d{6}', store.reserve('  ')['name'])
    entry = store.catalog()[0]
    assert entry['name'] == '一号池' and entry['valid']
    preview = store.preview('一号池')
    assert preview['data'] == [-1, 0, 100, 0]
    assert preview['origin'] == dict(x=1., y=2., yaw=0.)


def test_incomplete_snapshot_recovery_and_existing_map_never_overwritten(tmp_path):
    store = MapStore(tmp_path)
    transaction = store.reserve('恢复')
    Path(transaction['stem'] + '.pbstream').write_bytes(b'saved-before-export')
    assert not store.catalog()  # Hidden until export succeeds.
    reopened = MapStore(tmp_path)
    assert reopened.recovered() == [transaction]
    triplet(transaction['directory'], transaction['name'])
    store.path('恢复', '.pgm').write_bytes(b'existing')
    with pytest.raises(ValueError, match='未覆盖'):
        reopened.publish(transaction)
    assert store.path('恢复', '.pgm').read_bytes() == b'existing'
    assert not store.catalog()[0]['valid']
    assert Path(transaction['stem'] + '.pbstream').exists()


def test_symlinks_cannot_escape_maps(tmp_path):
    store = MapStore(tmp_path)
    external = tmp_path / 'external'
    external.write_bytes(b'not-a-map')
    (store.root / 'outside.pbstream').symlink_to(external)
    assert not store.catalog()[0]['valid']
    with pytest.raises(ValueError):
        store.validate('outside')
    other = tmp_path / 'other'
    other.mkdir()
    (other / 'maps').symlink_to(store.root)
    with pytest.raises(ValueError):
        MapStore(other)


def test_bad_yaml_and_missing_image_are_reported_per_map(tmp_path):
    store = MapStore(tmp_path)
    triplet(store.root, 'good')
    triplet(store.root, 'bad')
    store.path('bad', '.yaml').write_text('image: ../../private.pgm')
    entries = {e['name']: e for e in store.catalog()}
    assert entries['good']['valid']
    assert not entries['bad']['valid'] and entries['bad']['reason']


def test_delete_incomplete_map_and_exact_snapshot(tmp_path):
    store = MapStore(tmp_path)
    triplet(store.root, 'keep')
    store.path('broken').write_bytes(b'partial')
    assert store.delete('broken')['name'] == 'broken'
    assert store.delete('broken')['already_absent']
    txn = store.reserve('keep')
    Path(txn['stem']+'.pbstream').write_bytes(b'snapshot')
    sid = Path(txn['directory']).name.removeprefix('.snapshot-')
    store.delete(txn['name'], sid)
    assert not store.recovered() and not Path(txn['marker']).exists()
    assert store.validate('keep')
    store.delete('keep')
    assert not store.catalog()


def test_delete_rolls_back_on_staging_failure(tmp_path, monkeypatch):
    store = MapStore(tmp_path)
    triplet(store.root, 'keep')
    original = Path.rename
    def fail_second(path, target):
        if path == store.path('keep', '.pgm'):
            raise OSError('injected rename failure')
        return original(path, target)
    monkeypatch.setattr(Path, 'rename', fail_second)
    with pytest.raises(OSError):
        store.delete('keep')
    assert store.validate('keep')
    assert not list(store.root.glob('.delete-*'))


def test_delete_rejects_symlinks_and_snapshot_path_escape(tmp_path):
    store = MapStore(tmp_path)
    outside = tmp_path / 'outside'
    outside.write_bytes(b'private')
    (store.root / 'bad.pbstream').symlink_to(outside)
    with pytest.raises(ValueError):
        store.delete('bad')
    with pytest.raises(ValueError):
        store.delete('bad', '../outside')
    assert outside.read_bytes() == b'private'


def test_unwritable_track_releases_reservation(tmp_path, monkeypatch):
    store = MapStore(tmp_path)
    original = Path.write_text
    def fail(path, *args, **kwargs):
        if path.name.endswith('.track.json'):
            raise OSError('disk full')
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, 'write_text', fail)
    with pytest.raises(OSError, match='disk full'):
        store.reserve('survey', [(1, 0., 0., .1, 'lidar', 0)])
    assert not list(store.root.iterdir())
    assert store.reserve('survey')['name'] == 'survey'


def test_display_uses_full_saved_extent_and_ros_row_order(tmp_path):
    import base64
    import zlib
    store = MapStore(tmp_path)
    triplet(store.root, "orient")
    packet = store.display_map("orient")
    assert (packet["width"], packet["height"], packet["resolution"]) == (2, 2, .05)
    assert packet["origin"] == dict(x=1., y=2., yaw=0.) and packet["frame_id"] == "map"
    assert list(zlib.decompress(base64.b64decode(packet["data_zlib_base64"]))) == [0, 1, 2, 1]

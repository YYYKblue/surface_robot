"""Local map catalogue and recoverable snapshot publication (no ROS dependency)."""
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo
import json
import math
import os
import shutil
import uuid

import yaml

from .tracks import survey_segments

WATER_FILES = (".water.yaml", ".water.pgm", ".water.meta.json")
MAP_FILES = (".pbstream", ".pgm", ".yaml", ".track.json", *WATER_FILES)


class MapStore:
    def __init__(self, workspace, timezone="Asia/Shanghai"):
        workspace = Path(workspace).expanduser()
        if not workspace.is_absolute():
            raise ValueError("workspace_root 必须是工作空间绝对路径")
        self.root = workspace.resolve() / "maps"
        if self.root.is_symlink():
            raise ValueError("maps 不能是工作空间外的符号链接")
        self.root.mkdir(parents=True, exist_ok=True)
        self.timezone = ZoneInfo(timezone)

    @staticmethod
    def name(value):
        if not isinstance(value, str):
            raise ValueError("地图名称必须是文本")
        value = value.strip()
        if len(value) > 80 or (value and not all(c.isalnum() or c in "_-" for c in value)):
            raise ValueError("地图名称限 80 字符，使用中文、字母、数字、下划线或短横线")
        if value.upper() in {"CON", "PRN", "AUX", "NUL", *[f"COM{i}" for i in range(1, 10)], *[f"LPT{i}" for i in range(1, 10)]}:
            raise ValueError("地图名称是 Windows 保留名称")
        return value

    def path(self, name, suffix=".pbstream"):
        if not name or self.name(name) != name:
            raise ValueError("无效地图名称")
        path = self.root / (name + suffix)
        if path.is_symlink() or path.resolve().parent != self.root.resolve():
            raise ValueError("地图文件不能是符号链接或位于 maps 外")
        return path

    def validate(self, name):
        import cv2
        for suffix in (".pbstream", ".yaml", ".pgm"):
            path = self.path(name, suffix)
            if not path.is_file() or path.stat().st_size == 0:
                raise ValueError(f"缺失或空文件：{path.name}")
        meta = yaml.safe_load(self.path(name, ".yaml").read_text(encoding="utf-8"))
        if not isinstance(meta, dict):
            raise ValueError("地图 YAML 格式无效")
        resolution = float(meta["resolution"])
        origin = [float(v) for v in meta["origin"]]
        free, occupied = float(meta["free_thresh"]), float(meta["occupied_thresh"])
        if (not math.isfinite(resolution) or resolution <= 0 or len(origin) != 3
                or not all(math.isfinite(v) for v in origin) or not 0 <= free < occupied <= 1
                or meta.get("negate", 0) not in (0, 1)):
            raise ValueError("地图分辨率、原点或占据阈值无效")
        # Legacy exports may contain an old absolute path. Only read the sibling.
        if Path(str(meta.get("image", ""))).name != name + ".pgm":
            raise ValueError("YAML image 必须对应同名 PGM")
        pixels = cv2.imread(str(self.path(name, ".pgm")), cv2.IMREAD_GRAYSCALE)
        if pixels is None or not pixels.size:
            raise ValueError("地图 PGM 无法解析")
        if meta.get("water_mode") is not None or any(self.path(name, s).exists() for s in WATER_FILES):
            from f1_localization.map_io import read_water_layer
            layer = read_water_layer(self.path(name, ".yaml"))
            if layer:
                _, meta, info, pixels = layer
                meta.update(water_mode="outdoor", no_echo_radius_m=info["no_echo_radius_m"],
                            water_capacity_exceeded=info.get("water_capacity_exceeded", False))
            elif meta.get("water_mode") == "indoor":
                minimum = pixels.min()/255. if meta.get("negate", 0) else 1. - pixels.max()/255.
                if minimum >= free:
                    raise ValueError("室内地图还没有确认的空闲栅格，请继续建图")
        return meta, pixels

    def display_map(self, name):
        """Load the saved raster for the App before starting any ROS mode."""
        import base64
        import zlib
        import numpy as np

        meta, pixels = self.validate(name)
        probability = np.arange(256, dtype=float) / 255.
        if not meta.get("negate", 0):
            probability = 1. - probability
        palette = np.zeros(256, dtype=np.uint8)
        palette[probability < float(meta["free_thresh"])] = 1
        palette[probability > float(meta["occupied_thresh"])] = 2
        if meta.get("water_mode") == "outdoor":
            palette[230] = 3
        data = palette[np.flipud(pixels)].tobytes()
        height, width = pixels.shape
        return dict(frame_id="map", width=width, height=height, resolution=float(meta["resolution"]),
                    water_mode=meta.get("water_mode", "legacy"), no_echo_radius_m=meta.get("no_echo_radius_m"),
                    origin=dict(zip(("x", "y", "yaw"), map(float, meta["origin"]))), encoding="indexed8_zlib",
                    data_zlib_base64=base64.b64encode(zlib.compress(data, 1)).decode("ascii"))

    def catalog(self):
        names = sorted({p.stem.removesuffix(".water") for p in self.root.iterdir()
                        if not p.name.startswith(".") and p.suffix in (".pbstream", ".yaml", ".pgm")})
        result = []
        for name in names:
            entry = dict(name=name, valid=False, reason="", saved_at="", modified_ns=0)
            try:
                files = [self.path(name, suffix) for suffix in MAP_FILES]
                modified = max(p.stat().st_mtime_ns for p in files if p.exists())
                entry.update(modified_ns=modified, saved_at=datetime.fromtimestamp(
                    modified / 1e9, self.timezone).isoformat(timespec="seconds"))
                meta, _ = self.validate(name)
                entry.update(valid=True, water_mode=meta.get("water_mode", "legacy"),
                             no_echo_radius_m=meta.get("no_echo_radius_m"))
                if entry["water_mode"] == "outdoor":
                    entry["water_resolution_m"] = float(meta["resolution"])
                    entry["water_capacity_exceeded"] = meta["water_capacity_exceeded"]
            except Exception as exc:
                entry["reason"] = str(exc)
            result.append(entry)
        return sorted(result, key=lambda x: (-x["modified_ns"], x["name"]))

    def preview(self, name):
        import cv2
        import numpy as np
        meta, pixels = self.validate(name)
        height, width = pixels.shape
        # Limit wire payload and preserve square pixels / extent by integer subsampling.
        stride = max(1, math.ceil(max(width, height) / 512))
        pixels = pixels[::stride, ::stride]
        probability = pixels.astype(np.float32) / 255.
        if not meta.get("negate", 0):
            probability = 1. - probability
        cells = np.full(pixels.shape, -1, dtype=np.int8)
        cells[probability < float(meta["free_thresh"])] = 0
        cells[probability > float(meta["occupied_thresh"])] = 100
        if meta.get("water_mode") == "outdoor":
            cells[pixels == 230] = 10
        track_path = self.path(name, ".track.json")
        track = json.loads(track_path.read_text()) if track_path.is_file() else {}
        return dict(survey=survey_segments(track.get("samples", [])), frame_id="map", revision=name + ":" + str(self.path(name, ".pgm").stat().st_mtime_ns),
                    resolution=float(meta["resolution"]) * stride,
                    water_mode=meta.get("water_mode", "legacy"),
                    width=cells.shape[1], height=cells.shape[0],
                    origin=dict(zip(("x", "y", "yaw"), meta["origin"])),
                    data=np.flipud(cells).reshape(-1).tolist())

    def reserve(self, requested, track=(), water_mode="legacy"):
        if water_mode not in ("indoor", "outdoor", "legacy"):
            raise ValueError("未知建图模式")
        base = self.name(requested) or datetime.now(self.timezone).strftime("%Y%m%d_%H%M%S")
        for index in range(10000):
            name = base if index == 0 else f"{base[:74]}_{index:02d}"
            # Reserve across processes; unfinished exports stay hidden/recoverable.
            marker = self.root / ("." + name + ".reserved")
            try:
                fd = os.open(marker, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
            except FileExistsError:
                continue
            os.close(fd)
            if any((self.root / (name + s)).exists() for s in MAP_FILES):
                marker.unlink()
                continue
            directory = self.root / (".snapshot-" + uuid.uuid4().hex)
            try:
                directory.mkdir()
            except OSError:
                marker.unlink()
                raise
            try:
                transaction = dict(name=name, directory=str(directory), marker=str(marker),
                                   stem=str(directory / name), water_mode=water_mode)
                if track:
                    track_path = directory / (name + ".track.json")
                    track_path.write_text(json.dumps(dict(frame_id="map", fields=[
                        "stamp_ns", "x", "y", "yaw_rad", "source", "segment"], samples=track),
                        separators=(",", ":"), allow_nan=False), encoding="utf-8")
                (directory / "snapshot.json").write_text(json.dumps(transaction, ensure_ascii=False), encoding="utf-8")
            except Exception:
                shutil.rmtree(directory)
                marker.unlink()
                raise
            return transaction
        raise ValueError("地图重名过多，请换一个名称")

    @staticmethod
    def export_resolution(transaction, default):
        """Use the frozen water grid's pitch even after a gateway restart."""
        if transaction.get("water_mode") != "outdoor":
            return default
        path = Path(transaction["stem"] + ".water.yaml")
        if not path.is_file() or path.is_symlink():
            raise ValueError("缺少室外快照水域栅格参数")
        resolution = float(yaml.safe_load(path.read_text(encoding="utf-8"))["resolution"])
        if not .01 - 1e-8 <= resolution <= .5:
            raise ValueError("室外快照栅格尺寸无效")
        return resolution

    def publish(self, transaction):
        name = transaction["name"]
        directory = Path(transaction["directory"])
        # Validate in place before publishing. Rewrite temporary/absolute image path.
        yaml_path = directory / (name + ".yaml")
        meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        meta["image"] = name + ".pgm"
        mode = transaction.get("water_mode", "legacy")
        if mode in ("indoor", "outdoor"):
            meta["water_mode"] = mode
        yaml_path.write_text(yaml.safe_dump(meta, allow_unicode=True), encoding="utf-8")
        staged = object.__new__(MapStore)
        staged.root, staged.timezone = directory, self.timezone
        displayed, _ = staged.validate(name)
        destinations = [self.path(name, s) for s in (".pbstream", ".pgm", ".yaml")]
        if displayed.get("water_mode") == "outdoor":
            destinations[-1:-1] = [self.path(name, s) for s in WATER_FILES]
        if (directory / (name + ".track.json")).is_file():
            destinations.insert(-1, self.path(name, ".track.json"))
        if any(self.path(name, suffix).exists() for suffix in MAP_FILES):
            raise ValueError("目标地图已存在，未覆盖；快照保留在 " + str(directory))
        linked = []
        try:
            # Hard links do not overwrite. YAML last; incomplete triplets are never loadable.
            for target in destinations:
                os.link(directory / target.name, target)
                linked.append(target)
        except Exception:
            for target in linked:
                target.unlink()
            raise
        for child in directory.iterdir():
            child.unlink()
        directory.rmdir()
        Path(transaction["marker"]).unlink()
        return dict(name=name, paths=[str(p) for p in destinations])

    def delete(self, name, snapshot_id=""):
        """Quarantine an exact file set; a manifest survives interrupted removal.

        Failed staging rolls back. After a crash, the manifest and retained files
        are left for recovery rather than silently deleting more files at startup.
        """
        self.path(name)  # Validate even if the map is incomplete or absent.
        if snapshot_id:
            if len(snapshot_id) != 32 or any(c not in "0123456789abcdef" for c in snapshot_id):
                raise ValueError("无效快照编号")
            candidates = [t for t in self.recovered()
                          if t["name"] == name and Path(t["directory"]).name == ".snapshot-" + snapshot_id]
            if len(candidates) != 1:
                raise ValueError("待导出快照不存在或已变化")
            directory = Path(candidates[0]["directory"])
            sources = list(directory.iterdir())
            marker = self.path_marker(name)
            if marker.exists() or marker.is_symlink():
                sources.append(marker)
        else:
            directory = None
            sources = [self.path(name, suffix) for suffix in MAP_FILES]
            sources = [p for p in sources if p.exists()]
        if any(p.is_symlink() or not p.is_file() for p in sources):
            raise ValueError("删除对象必须是普通文件，不能含符号链接或目录")
        if not sources:
            return dict(name=name, snapshot_id=snapshot_id, already_absent=True)
        staging = self.root / (".delete-" + uuid.uuid4().hex)
        staging.mkdir()
        manifest = dict(name=name, snapshot_id=snapshot_id, state="staging",
                        files=[str(p.relative_to(self.root)) for p in sources])
        manifest_path = staging / "delete.json"
        manifest_path.write_text(json.dumps(manifest, ensure_ascii=False), encoding="utf-8")
        moved = []
        try:
            for index, source in enumerate(sources):
                target = staging / str(index)
                source.rename(target)
                moved.append((source, target))
        except OSError as exc:
            try:
                for source, target in reversed(moved):
                    target.rename(source)
                shutil.rmtree(staging)
            except OSError:
                raise OSError("删除未完成，恢复清单保留于 " + str(staging)) from exc
            raise
        manifest["state"] = "removed"
        manifest_path.write_text(json.dumps(manifest, ensure_ascii=False), encoding="utf-8")
        try:
            if directory:
                directory.rmdir()
            # Keep the manifest until the last retained file has been removed.
            for _, target in moved:
                target.unlink()
            manifest_path.unlink()
            staging.rmdir()
        except OSError as exc:
            raise OSError("地图已移出列表，但文件清理未完成：" + str(staging)) from exc
        return dict(name=name, snapshot_id=snapshot_id, already_absent=False)

    def path_marker(self, name):
        self.path(name)
        path = self.root / ("." + name + ".reserved")
        if path.is_symlink():
            raise ValueError("快照占位文件不能是符号链接")
        return path

    def recovered(self):
        """Expose retained snapshots after an export failure or gateway restart."""
        result = []
        for path in self.root.glob(".snapshot-*/snapshot.json"):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                directory = path.parent
                name = self.name(data["name"])
                if (directory.is_symlink() or directory.resolve().parent != self.root.resolve()
                        or not name):
                    continue
                pbstream = directory / (name + ".pbstream")
                if pbstream.is_file() and not pbstream.is_symlink() and pbstream.stat().st_size:
                    result.append(dict(name=name, directory=str(directory), water_mode=data.get("water_mode", "legacy"),
                        stem=str(directory / name), marker=str(self.root / ("." + name + ".reserved"))))
            except (OSError, ValueError, KeyError):
                continue
        return result

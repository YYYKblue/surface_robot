"""Managed mapping -> snapshot -> reload -> seed -> patrol without hardware."""
import asyncio
import base64
from concurrent.futures import ThreadPoolExecutor
from functools import reduce
import json
import math
from operator import xor
from pathlib import Path
import time
import zlib

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
import websockets
import yaml
from nav_msgs.msg import OccupancyGrid

from f1_interfaces.msg import RawSentence, Wt102Sample
from operator_gateway.node import OperatorGateway


class Scene:
    """A walled pool or a U-shaped quay whose open end faces east."""
    def __init__(self, node, outdoor):
        self.node, self.outdoor = node, outdoor
        self.lidar = node.create_publisher(LaserScan, "/pavo2_scan", qos_profile_sensor_data)
        self.water = node.create_publisher(LaserScan, "/pavo2_scan/water", qos_profile_sensor_data)
        self.gga = node.create_publisher(RawSentence, "/f1/rtk/raw", 10) if outdoor else None
        self.rates = node.create_publisher(Wt102Sample, "/f1/wt102/sample", qos_profile_sensor_data)
        self.tick = 0
        self.x = self.destination = 0.
        self.rays = [(math.cos(math.radians(i)), math.sin(math.radians(i))) for i in range(360)]
        node.create_timer(.01, self.publish)

    def publish(self):
        self.tick += 1
        self.x = min(self.destination, self.x + (.01 if self.outdoor else .004))
        now = self.node.get_clock().now()
        self.rates.publish(Wt102Sample(header=Header(stamp=now.to_msg(), frame_id="wt102_link"),
                                      stream_id=1, kind=Wt102Sample.YAW_RATE, value=0.))
        if self.gga and self.tick % 10 == 0:
            utc = f"12{self.tick//6000%60:02}{self.tick//100%60:02}.{self.tick%100:02}"
            body = (f"GNGGA,{utc},23{15+60*.213/110750:09.6f},N,"
                    f"114{15+60*(self.x-.191)/102523:09.6f},E,4,12,1.1,0,M,0,M,,")
            self.gga.publish(RawSentence(header=Header(stamp=now.to_msg(), frame_id="gnss_ant1"),
                                         sentence=f"${body}*{reduce(xor, body.encode()):02X}"))
        if self.tick % 2:
            return
        sx = self.x - .2143195
        ranges = []
        for c, s in self.rays:
            dx = ((5 if c > 0 else -3) - sx) / c if abs(c) > 1e-8 else math.inf
            dy = (4 if s > 0 else -2) / s if abs(s) > 1e-8 else math.inf
            if self.outdoor and (self.x > 4.5 or (c > 0 and dx <= dy)):
                ranges.append(math.inf)
            else:
                ranges.append(min(dx, dy))
        scan = LaserScan(angle_min=-math.pi, angle_max=math.pi-math.tau/360,
                         angle_increment=math.tau/360, range_min=.1, range_max=15.,
                         scan_time=.02, ranges=ranges)
        scan.header = Header(stamp=(now-rclpy.duration.Duration(seconds=.01)).to_msg(), frame_id="pavo2s_frame")
        if self.outdoor:
            self.water.publish(scan)
            scan.ranges = [r if math.isfinite(r) else 0. for r in ranges]
        self.lidar.publish(scan)


@pytest.mark.parametrize("mode", ["indoor", "outdoor"])
def test_water_runtime(mode, tmp_path, monkeypatch):
    outdoor = mode == "outdoor"
    monkeypatch.setenv("ROS_DOMAIN_ID", "166" if outdoor else "165")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    rclpy.init(args=["--ros-args", "-p", "port:=0", "-p", "managed_runtime:=true",
                     "-p", "start_wt102_driver:=false", "-p", "output_enabled:=false",
                     "-p", "workspace_root:=" + str(tmp_path), "-p", "localization_prefix:=/f1_localization"])
    gateway = OperatorGateway()
    peer = rclpy.create_node("water_runtime_test")
    scene = Scene(peer, outdoor)
    shore_resolution = []
    peer.create_subscription(OccupancyGrid, "/map", lambda g: shore_resolution.append(g.info.resolution), 1)
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    executor.add_node(peer)
    port = gateway.hub.server.sockets[0].getsockname()[1]

    async def scenario(ws):
        async def until(check, seconds=35):
            deadline = time.monotonic() + seconds
            last = {}
            while time.monotonic() < deadline:
                packet = json.loads(await asyncio.wait_for(ws.recv(), 8))
                if packet.get("type") == "telemetry":
                    last = packet
                if check(packet):
                    return packet
            raise AssertionError((last.get("runtime"), last.get("localization"),
                                  last.get("tasks", {}).get("area_patrol")))

        async def request(request_id, op="mapping", **fields):
            await ws.send(json.dumps(dict(op=op, request_id=request_id, **fields)))
            p = await until(lambda p: p.get("request_id") == request_id and not p.get("pending"))
            assert p["success"], p
            return p

        await ws.send(json.dumps(dict(op="hello", client="water-test")))
        hello = await until(lambda p: p.get("type") == "hello")
        assert "water_map_v1" in hello["capabilities"]
        await until(lambda p: p.get("runtime", {}).get("scan_fresh"))
        options = dict(no_echo_radius_m=3.5, water_resolution_m=.2) if outdoor else {}
        await request("map", action="start", water_mode=mode, **options)
        await until(lambda p: p.get("pose") and p.get("runtime", {}).get("map_available"))
        if outdoor:
            await asyncio.sleep(2.)
        else:
            await until(lambda p: p.get("runtime", {}).get("has_measured_free"))
        scene.destination = 4.25 if outdoor else 2.
        if outdoor:
            await until(lambda p: p.get("runtime", {}).get("survey", {}).get("water_updating"))
            scene.destination = 13.
            await until(lambda p: scene.x >= 13. and p.get("runtime", {}).get("survey", {}).get("source") == "gnss_imu")
        else:
            await until(lambda p: scene.x >= 2. and p.get("pose"))
        await asyncio.sleep(1.)
        seed = (await until(lambda p: p.get("pose")))["pose"]
        saved = await request("save", action="save_end", name="测试水域")
        assert all(Path(p).is_file() for p in saved["saved"]["paths"])
        entry = (await request("list", action="list"))["maps"][0]
        assert entry["valid"] and entry["water_mode"] == mode
        if outdoor:
            assert entry["no_echo_radius_m"] == 3.5
            assert entry["water_resolution_m"] == pytest.approx(.2)
            assert not entry["water_capacity_exceeded"]
            raw = yaml.safe_load((tmp_path / "maps" / "测试水域.yaml").read_text())
            assert raw["resolution"] == pytest.approx(.2)
        preview = (await request("preview", action="preview", name=entry["name"]))["preview"]
        assert (10 in preview["data"]) == outdoor
        await request("load", action="load", name=entry["name"])
        loaded = await until(lambda p: p.get("runtime", {}).get("phase") == "MAP_LOADED")
        session = loaded["runtime"]["session_id"]
        shore_resolution.clear()
        await request("locate", action="locate", session_id=session)
        await until(lambda p: p.get("can_set_initial_pose"))
        if outdoor:
            await until(lambda p: bool(shore_resolution))
            assert shore_resolution[-1] == pytest.approx(.2)
            layer = gateway.map_data
            assert layer["water_mode"] == "outdoor"
            assert 3 in zlib.decompress(base64.b64decode(layer["data_zlib_base64"]))
        await request("seed", "initial_pose", map_revision=gateway.map_revision,
                      x=seed["x"] + (1. if outdoor else 0.), y=seed["y"], yaw=seed["yaw"])
        eligible = await until(lambda p: "area_patrol" in p.get("runtime", {}).get("available_tasks", []))
        loc = eligible["localization"]
        assert loc["patrol_ready"] and loc["ready"] != outdoor
        if outdoor:
            assert loc["pose_source"] == "gnss_imu"
            assert abs(eligible["pose"]["x"] - seed["x"]) < .5
        await request("enable", action="enable_task", task_type="area_patrol", session_id=session)

        async def patrol(check):
            packet = await until(lambda p: check(p.get("tasks", {}).get("area_patrol", {})))
            return packet["tasks"]["area_patrol"]

        task = await patrol(lambda t: t.get("can_start"))
        assert task["lane_spacing_m"] == (4. if outdoor else .8)
        assert not task["output_enabled"]
        await request("start", "task", action="start", task_type="area_patrol")
        running = await patrol(lambda t: t.get("phase") == "PATROLLING")
        await request("pause", "task", action="pause", task_type="area_patrol")
        await patrol(lambda t: t.get("can_resume"))
        await request("resume", "task", action="resume", task_type="area_patrol", run_id=running["run_id"])
        await patrol(lambda t: t.get("phase") == "PATROLLING")
        await request("cancel", "task", action="cancel", task_type="area_patrol")
        await patrol(lambda t: t.get("phase") == "CANCELLED")
        await request("unload", action="unload")
        idle = await until(lambda p: p.get("runtime", {}).get("phase") == "IDLE")
        assert "water_mode" not in idle["runtime"]

    async def connect():
        async with websockets.connect(f"ws://127.0.0.1:{port}", max_size=16*1024*1024) as ws:
            await scenario(ws)

    pool = ThreadPoolExecutor(max_workers=1)
    try:
        result = pool.submit(asyncio.run, connect())
        deadline = time.monotonic()+130
        while not result.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)
        assert result.done(), gateway.runtime
        result.result()
    finally:
        gateway.destroy_node()
        peer.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()
        pool.shutdown()

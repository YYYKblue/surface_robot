"""Real SLAM -> write_state -> raster export -> app map selection, synthetic scans only."""
import asyncio
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import time
import zlib

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
import websockets

from operator_gateway.node import OperatorGateway


def test_real_mapping_save_reconnect_and_load_without_hardware(tmp_path, monkeypatch):
    monkeypatch.setenv("F1_MAPPING_BACKEND", "open_water")  # Old deployment override.
    rclpy.init(args=['--ros-args', '-p', 'port:=0', '-p', 'managed_runtime:=true',
                     '-p', 'workspace_root:=' + str(tmp_path), '-p', 'localization_prefix:=/f1_localization'])
    gateway = OperatorGateway()
    peer = Node('operator_synthetic_lidar')
    free_cells = [0]
    peer.create_subscription(OccupancyGrid, '/map',
        lambda grid: free_cells.__setitem__(0, sum(0 <= v < 20 for v in grid.data)),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher = peer.create_publisher(LaserScan, '/pavo2_scan', qos_profile_sensor_data)
    scan = LaserScan()
    scan.header.frame_id = 'pavo2s_frame'
    scan.angle_min = -math.pi
    scan.angle_increment = 2 * math.pi / 360
    scan.angle_max = scan.angle_min + 359 * scan.angle_increment
    scan.range_min, scan.range_max, scan.scan_time = .1, 15., .02
    started = time.monotonic()
    fixed_yaw = []
    def publish():
        # Rotate the sensor in a fixed rectangular room. Identical stationary
        # scans are intentionally rejected by Cartographer's motion filter.
        yaw = fixed_yaw[0] if fixed_yaw else (time.monotonic() - started) * .5
        scan.ranges = [min(3/max(abs(math.cos(scan.angle_min+i*scan.angle_increment+yaw)), 1e-6),
                           2/max(abs(math.sin(scan.angle_min+i*scan.angle_increment+yaw)), 1e-6)) for i in range(360)]
        scan.header.stamp = peer.get_clock().now().to_msg()
        publisher.publish(scan)
    peer.create_timer(.02, publish)
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    executor.add_node(peer)
    pool = ThreadPoolExecutor(max_workers=1)
    port = gateway.hub.server.sockets[0].getsockname()[1]

    async def scenario():
        async def until(ws, predicate, seconds=45):
            deadline = time.monotonic()+seconds
            last = None
            while time.monotonic() < deadline:
                last = json.loads(await asyncio.wait_for(ws.recv(), 10))
                if predicate(last):
                    return last
            logs = {p.name: p.read_text(errors='replace')[-4000:] for p in (tmp_path/'log/operator_runtime').glob('*.log')}
            raise AssertionError((last, logs))
        async def send(ws, packet):
            await ws.send(json.dumps(packet))
        async with websockets.connect(f'ws://127.0.0.1:{port}', max_size=16*1024*1024) as ws:
            await send(ws, dict(op='hello', client='mapping-test'))
            hello = await until(ws, lambda p: p.get('type') == 'hello')
            assert 'mapping' in hello['capabilities']
            await until(ws, lambda p: p.get('runtime', {}).get('scan_fresh'))
            await send(ws, dict(op='mapping', action='start', request_id='start'))
            reply = await until(ws, lambda p: p.get('request_id') == 'start')
            assert reply['success'], reply
            ready = await until(ws, lambda p: p.get('runtime', {}).get('map_available') and p.get('pose'))
            session = ready['runtime']['session_id']
            assert not ready['can_set_initial_pose']
            # First grid can contain only weak/unknown probabilities. Accumulate
            # repeated rays before expecting an export usable for localization.
            def usable_map(packet):
                mapping = packet.get('map') or {}
                if packet.get('type') != 'map' or not mapping:
                    return False
                assert mapping['encoding'] == 'indexed8_zlib'
                pixels = zlib.decompress(base64.b64decode(mapping['data_zlib_base64']))
                assert len(pixels) == mapping['width'] * mapping['height']
                assert packet['runtime_session_id'] == session
                # Export readiness still comes from full-resolution ROS values;
                # the display palette deliberately does not carry probabilities.
                return pixels.count(1) > 100 and free_cells[0] > 100
            await until(ws, usable_map)
            await send(ws, dict(op='task', action='start', task_type='rectangle', request_id='blocked'))
            assert not (await until(ws, lambda p: p.get('request_id') == 'blocked'))['success']
        # Disconnect stops manual intent but keeps the SLAM session alive.
        await asyncio.sleep(.3)
        async with websockets.connect(f'ws://127.0.0.1:{port}', max_size=16*1024*1024) as ws:
            await send(ws, dict(op='hello', client='mapping-reconnect'))
            reconnected = await until(ws, lambda p: p.get('runtime', {}).get('session_id') == session)
            assert reconnected['runtime']['mode'] == 'mapping'
            fixed_yaw.append((time.monotonic() - started) * .5)
            await asyncio.sleep(.5)
            seed = (await until(ws, lambda p: p.get("pose") is not None))["pose"]
            await send(ws, dict(op='mapping', action='save_end', name='测试池', request_id='save'))
            saved = await until(ws, lambda p: p.get('request_id') == 'save' and not p.get('pending'), seconds=60)
            assert saved['success'], saved
            assert all(Path(path).is_file() for path in saved['saved']['paths'])
            await send(ws, dict(op='mapping', action='list', request_id='list'))
            listing = await until(ws, lambda p: p.get('request_id') == 'list')
            assert listing['maps'][0]['name'] == '测试池' and listing['maps'][0]['valid']
            await send(ws, dict(op='mapping', action='load', name='测试池', request_id='load'))
            loaded = await until(ws, lambda p: p.get('request_id') == 'load', seconds=45)
            assert loaded['success'], loaded
            loaded_map = await until(ws, lambda p: p.get('runtime', {}).get('phase') == 'MAP_LOADED')
            assert loaded_map['runtime']['map_available'] and not loaded_map['can_set_initial_pose']
            names = peer.get_node_names()
            assert not {'pool_localization_manager', 'l_controller', 'pool_controller', 'area_patrol'}.intersection(names)
            await send(ws, dict(op='mapping', action='locate', session_id=loaded_map['runtime']['session_id'],
                                request_id='locate'))
            locating = await until(ws, lambda p: p.get('request_id') == 'locate')
            assert locating['success'], locating
            status = await until(ws, lambda p: p.get('runtime', {}).get('phase') == 'LOCALIZATION')
            assert not {'l_controller', 'pool_controller', 'area_patrol'}.intersection(peer.get_node_names())
            assert status['runtime']['current_map'] == '测试池'
            assert not status['localization']['ready'] and status['can_set_initial_pose']
            assert status['runtime']['session_id'] != session
            assert all(not t['can_start'] for t in status['tasks'].values())
            await send(ws, dict(op="initial_pose", request_id="seed", map_revision=gateway.map_revision,
                                x=seed["x"], y=seed["y"], yaw=seed["yaw"]))
            assert (await until(ws, lambda p: p.get("request_id") == "seed"))["success"]
            eligible = await until(ws, lambda p: "area_patrol" in p.get("runtime", {}).get("available_tasks", []))
            assert eligible["localization"]["ready"] and not eligible["tasks"]["area_patrol"]["fresh"]
            await send(ws, dict(op="mapping", action="enable_task", task_type="area_patrol",
                                session_id=eligible["runtime"]["session_id"], request_id="enable"))
            enabled = await until(ws, lambda p: p.get("request_id") == "enable")
            assert enabled["success"], enabled
            patrol = await until(ws, lambda p: p.get("tasks", {}).get("area_patrol", {}).get("fresh"))
            assert patrol["tasks"]["area_patrol"]["phase"] == "IDLE"
            assert set(patrol["runtime"]["task_kinds"]) == {"area_patrol"}
            assert not {"l_controller", "pool_controller"}.intersection(peer.get_node_names())
            # Re-enter SLAM from a loaded map; retire old TF/controllers first.
            await send(ws, dict(op='mapping', action='start', request_id='second-start'))
            restarted = await until(ws, lambda p: p.get('request_id') == 'second-start')
            assert restarted['success'], restarted
            fresh = await until(ws, lambda p: p.get('runtime', {}).get('phase') == 'MAPPING')
            assert fresh['runtime']['session_id'] not in (session, status['runtime']['session_id'])
            assert not fresh['localization']['ready'] and not fresh['can_set_initial_pose']
            await send(ws, dict(op='mapping', action='discard', confirm=True, request_id='discard'))
            assert (await until(ws, lambda p: p.get('request_id') == 'discard'))['success']
            idle = await until(ws, lambda p: p.get('runtime', {}).get('phase') == 'IDLE')
            assert not idle['runtime']['map_available'] and not idle['pose']
    future = pool.submit(asyncio.run, scenario())
    try:
        deadline = time.monotonic()+155
        while not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)
        assert future.done(), gateway.runtime
        future.result()
        assert peer.get_node_names().count('f1_operator_gateway') == 1
    finally:
        gateway.destroy_node()
        peer.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        pool.shutdown(wait=True)

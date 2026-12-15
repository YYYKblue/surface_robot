"""Small, application-owned protocol used by the new Qt operator app.

There is deliberately no acquire/release operation here. Ownership and the
watchdog are local to the Nano gateway; the Windows app sends intent only.
"""
from dataclasses import dataclass
import json
import math

PROTOCOL = "f1-operator-v1"
MAX_PAYLOAD = 128 * 1024
OPERATIONS = {"hello", "manual_input", "manual_stop", "task", "initial_pose", "mapping"}
DIRECTIONS = {"STOP", "FORWARD", "REVERSE", "LEFT", "RIGHT"}
MODES = {"FRONT", "BOTH", "BACK"}
TASKS = {"start", "pause", "resume", "stop", "cancel", "set_lane_spacing", "set_forward_boost", "set_cleaning_speed"}


@dataclass(frozen=True)
class ManualInput:
    sequence: int
    direction: str
    speed_percent: int
    mode: str
    brush_enabled: bool
    brush_percent: float
    thrust_enabled: bool
    thrust_percent: float


def _pairs(items):
    result = {}
    for key, value in items:
        if key in result:
            raise ValueError("duplicate JSON key")
        result[key] = value
    return result


def _number(value, name, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    if not minimum <= value <= maximum:
        raise ValueError(f"{name} outside allowed range")
    return value


def decode(raw):
    if isinstance(raw, str):
        raw = raw.encode("utf-8")
    if not isinstance(raw, bytes) or len(raw) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    packet = json.loads(raw, object_pairs_hook=_pairs)
    if type(packet) is not dict or packet.get("protocol", PROTOCOL) != PROTOCOL:
        raise ValueError("invalid protocol")
    op = packet.get("op")
    if op not in OPERATIONS:
        raise ValueError("invalid operation")
    if op == "hello":
        client = packet.get("client", "")
        if type(client) is not str or not 1 <= len(client) <= 80:
            raise ValueError("invalid client")
        return {"op": op, "client": client, "version": packet.get("version", 1)}
    if op == "manual_stop":
        reason = packet.get("reason", "operator")
        if type(reason) is not str or not 1 <= len(reason) <= 80:
            raise ValueError("invalid stop reason")
        return {"op": op, "reason": reason}
    if op == "mapping":
        action = packet.get("action")
        if action not in {"start", "save", "save_end", "discard", "list", "preview", "load", "retry_export", "delete", "unload", "locate", "enable_task"}:
            raise ValueError("invalid mapping action")
        request_id = packet.get("request_id")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 80:
            raise ValueError("mapping requires request_id")
        result = dict(op=op, action=action, request_id=request_id)
        if action == "start" and {"water_mode", "no_echo_radius_m", "water_resolution_m"}.intersection(packet):
            mode = packet.get("water_mode")
            if mode not in ("indoor", "outdoor"):
                raise ValueError("choose indoor or outdoor water mode")
            result["water_mode"] = mode
            if mode == "outdoor":
                result["no_echo_radius_m"] = float(_number(
                    packet.get("no_echo_radius_m", 3.), "no_echo_radius_m", .1, 30.))
                if "water_resolution_m" in packet:
                    result["water_resolution_m"] = float(_number(
                        packet["water_resolution_m"], "water_resolution_m", .01, .5))
                    if result["no_echo_radius_m"] < result["water_resolution_m"]:
                        raise ValueError("推定半径至少需要一个栅格")
            elif "no_echo_radius_m" in packet or "water_resolution_m" in packet:
                raise ValueError("indoor mapping does not infer free water")
        if action in ("locate", "enable_task"):
            session = packet.get("session_id")
            if not isinstance(session, str) or not 1 <= len(session) <= 80:
                raise ValueError("current map session_id required")
            result["session_id"] = session
        if action == "enable_task":
            kind = packet.get("task_type")
            if kind not in ("rectangle", "l", "area_patrol"):
                raise ValueError("enable_task requires task_type and current session_id")
            result["task_type"] = kind
        if action in {"save", "save_end", "preview", "load", "retry_export", "delete"}:
            from .map_store import MapStore
            result["name"] = MapStore.name(packet.get("name", ""))
            if action in {"preview", "load", "retry_export", "delete"} and not result["name"]:
                raise ValueError("map name is required")
        if action == "delete":
            snapshot = packet.get("snapshot_id", "")
            if not isinstance(snapshot, str) or (snapshot and (len(snapshot) != 32 or any(c not in "0123456789abcdef" for c in snapshot))):
                raise ValueError("invalid snapshot_id")
            result["snapshot_id"] = snapshot
        if action in ("discard", "delete"):
            result["confirm"] = packet.get("confirm") is True
        return result
    if op in ("task", "initial_pose"):
        request_id = packet.get("request_id", "")
        if type(request_id) is not str or len(request_id) > 80:
            raise ValueError("invalid request_id")
    if op == "initial_pose":
        revision = packet.get("map_revision")
        if type(revision) is not int or revision < 1:
            raise ValueError("initial pose requires current map_revision")
        return dict(op=op, request_id=request_id, map_revision=revision,
                    x=float(_number(packet.get("x"), "x", -1e6, 1e6)),
                    y=float(_number(packet.get("y"), "y", -1e6, 1e6)),
                    yaw=float(_number(packet.get("yaw"), "yaw", -math.pi, math.pi)))
    if op == "task":
        action = packet.get("action")
        if action not in TASKS:
            raise ValueError("invalid task action")
        task_type = packet.get("task_type", "rectangle")
        if task_type not in ("rectangle", "l", "area_patrol"):
            raise ValueError("invalid task_type")
        result = dict(op=op, action=action, task_type=task_type, request_id=request_id)
        if action == "set_lane_spacing":
            if task_type != "area_patrol" or not request_id:
                raise ValueError("set_lane_spacing requires area_patrol and request_id")
            result["spacing_m"] = float(_number(packet.get("spacing_m"), "spacing_m", .10, 10.))
        if task_type == "area_patrol" and action in ("set_forward_boost", "set_cleaning_speed"):
            raise ValueError("cleaning speed is unavailable for area_patrol")
        if action == "resume":
            run_id = packet.get("run_id")
            if not request_id or not isinstance(run_id, str) or not 1 <= len(run_id) <= 80:
                raise ValueError("resume requires request_id and run_id")
            result["run_id"] = run_id
        if action == "set_forward_boost":
            if not request_id or type(packet.get("enabled")) is not bool:
                raise ValueError("set_forward_boost requires request_id and boolean enabled")
            result["enabled"] = packet["enabled"]
        if action == "set_cleaning_speed":
            value = packet.get("value")
            if not request_id or type(value) is not int or not 0 <= value <= 100:
                raise ValueError("set_cleaning_speed requires request_id and integer value in [0,100]")
            result["value"] = value
        return result
    sequence = packet.get("seq")
    if type(sequence) is not int or not 0 <= sequence < 2**64:
        raise ValueError("seq must be uint64")
    direction = packet.get("direction")
    mode = packet.get("mode")
    if direction not in DIRECTIONS or mode not in MODES:
        raise ValueError("invalid direction or wheel mode")
    speed = packet.get("speed_percent")
    if type(speed) is not int or not 0 <= speed <= 100:
        raise ValueError("speed_percent must be an integer from 0 to 100")
    fields = {}
    for name in ("brush_enabled", "thrust_enabled"):
        if type(packet.get(name)) is not bool:
            raise ValueError(f"{name} must be bool")
        fields[name] = packet[name]
    fields["brush_percent"] = float(_number(packet.get("brush_percent", 0), "brush_percent", -100, 100))
    fields["thrust_percent"] = float(_number(packet.get("thrust_percent", 0), "thrust_percent", -100, 100))
    return {"op": op, "input": ManualInput(sequence, direction, speed, mode, **fields)}

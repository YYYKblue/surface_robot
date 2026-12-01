import ctypes
from pathlib import Path
import shutil
import subprocess

import pytest


@pytest.fixture(scope="session", params=["black", "blue"])
def h7_library(request, tmp_path_factory):
    root = Path(__file__).resolve().parents[2] / "under"
    fw = root / {"black": "black/H7_under", "blue": "blue/H7_under_blue"}[request.param]
    if not (fw / "Communication/Src/bus_app.c").is_file():
        pytest.skip(f"missing firmware sources: {fw}")
    directory = tmp_path_factory.mktemp("h7-" + request.param)
    (directory / "stm32h7xx_hal.h").write_text("#include <stdint.h>\ntypedef struct {int x;} UART_HandleTypeDef;\n")
    sources = [fw / "Communication/Src" / (name + ".c") for name in
               ("bus_protocol", "bus_app", "host_control", "node_service", "remote_control",
                "rc_input", "sbus_protocol")]
    out = directory / "board.so"
    subprocess.run(["gcc", "-shared", "-fPIC", "-std=c99", "-Wall", "-Wl,-z,defs",
                    "-DBUS_NODE=2", "-I" + str(directory),
                    *["-I" + str(fw / d) for d in ("Motor/Inc", "Sensors/Inc", "Communication/Inc")],
                    *sources, fw / "Motor/Src/motor.c", fw / "Motor/Src/heading_hold.c",
                    fw / "Sensors/Src/imu.c", Path(__file__).with_name("h7_harness.c"),
                    "-lm", "-o", out], check=True)
    return out


@pytest.fixture
def h7(h7_library, tmp_path):
    path = tmp_path / "h7.so"
    shutil.copyfile(h7_library, path)
    lib = ctypes.CDLL(str(path))
    lib.test_init()
    return lib

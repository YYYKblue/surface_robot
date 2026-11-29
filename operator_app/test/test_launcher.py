import pytest

from operator_app.main import QApplication, ENTRY_POINTS, QProcess, QPushButton, RobotSelectionDialog


@pytest.fixture
def selector():
    app = QApplication.instance() or QApplication([])
    dialog = RobotSelectionDialog()
    dialog.show()
    app.processEvents()
    yield dialog
    dialog.close()


def click(dialog, label):
    button = next(b for b in dialog.findChildren(QPushButton)
                  if b.isVisible() and b.text().startswith(label))
    button.click()


@pytest.mark.parametrize("address,host", [
    ("192.168.1.188", "192.168.1.188"),
    ("2001:db8::12", "[2001:db8::12]"),
])
def test_select_a_then_enter_ip(selector, address, host, monkeypatch):
    calls = []
    monkeypatch.setattr(selector.process, "start", lambda program, args: calls.append(args))
    click(selector, "机器人A")
    assert selector.address.text() == "192.168.1.188"
    for invalid in ("", "192.168.1.188:8765", "ws://192.168.1.188", "192.168.1.999"):
        selector.address.setText(invalid)
        click(selector, "进入")
        assert selector.error_label.isVisible()
        assert not calls
    selector.address.setText(address)
    click(selector, "进入")
    assert calls == [[str(ENTRY_POINTS["机器人A"]), "--url", f"ws://{host}:8765"]]
    assert not selector.isVisible()


def test_switching_robots_keeps_their_endpoints_separate(selector, monkeypatch):
    calls = []
    monkeypatch.setattr(selector.process, "start", lambda program, args: calls.append(args))
    selector.a_under_url = "ws://10.0.0.10:8766"
    selector.mock = selector.surface_only = True
    click(selector, "机器人B")
    assert selector.address.text() == "192.168.1.189"
    selector.address.setText("10.0.0.20")
    click(selector, "进入")
    assert calls.pop() == [str(ENTRY_POINTS["机器人B"]), "--url", "ws://10.0.0.20:8765",
                           "--surface-only", "--mock"]
    assert selector.process.workingDirectory() == str(ENTRY_POINTS["机器人B"].parent)
    selector.control_exited(0, QProcess.NormalExit)
    click(selector, "机器人A")
    assert selector.address.isVisible()
    assert selector.address.text() == "192.168.1.188"
    click(selector, "进入")
    assert calls.pop() == [str(ENTRY_POINTS["机器人A"]), "--url", "ws://192.168.1.188:8765",
                           "--under-url", selector.a_under_url, "--surface-only", "--mock"]


def test_failed_start_and_abnormal_exit_allow_retry(selector, monkeypatch):
    calls = []
    monkeypatch.setattr(selector.process, "start", lambda program, args: calls.append(args))
    selector.a_surface_url = "ws://localhost:12345"
    click(selector, "机器人A")
    assert calls.pop()[-1] == selector.a_surface_url
    selector.process_error(QProcess.FailedToStart)
    assert selector.isVisible() and selector.launch_error.isVisible()
    click(selector, "机器人B")
    click(selector, "进入")
    assert calls.pop()[-1] == "ws://192.168.1.189:8765"
    selector.control_exited(1, QProcess.NormalExit)
    assert selector.isVisible() and "机器人B" in selector.launch_error.text()

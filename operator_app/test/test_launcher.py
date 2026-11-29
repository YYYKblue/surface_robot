import pytest

from operator_app.main import QApplication, QDialog, QPushButton, RobotSelectionDialog
from operator_app.underwater import underwater_url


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
def test_select_a_then_enter_ip(selector, address, host):
    click(selector, "机器人A")
    assert selector.address.text() == ""
    for invalid in ("", "192.168.1.188:8765", "ws://192.168.1.188", "192.168.1.999"):
        selector.address.setText(invalid)
        click(selector, "进入")
        assert selector.error_label.isVisible()
        assert selector.surface_url is None
    selector.address.setText(address)
    click(selector, "进入")
    assert selector.result() == QDialog.Accepted
    assert selector.surface_url == f"ws://{host}:8765"
    assert underwater_url(selector.surface_url) == f"ws://{host}:8766"


def test_b_address_stays_on_b_page(selector):
    click(selector, "机器人B")
    selector.address.setText("10.0.0.20")
    click(selector, "进入")
    assert selector.pending_address.isVisible()
    assert "10.0.0.20" in selector.pending_address.text()
    assert selector.surface_url is None
    click(selector, "返回选择")
    click(selector, "机器人A")
    assert selector.address.isVisible()
    assert selector.address.text() == ""

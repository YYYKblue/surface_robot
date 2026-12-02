"""Bilingual water-quality dashboard for robot A."""
import math
from collections import deque

try:
    from PySide6.QtCore import QPointF, QRectF, Qt
    from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
    from PySide6.QtWidgets import (QFrame, QHBoxLayout, QLabel, QScrollArea,
                                   QSizePolicy, QVBoxLayout, QWidget)
except ImportError:
    from PyQt5.QtCore import QPointF, QRectF, Qt
    from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen
    from PyQt5.QtWidgets import (QFrame, QHBoxLayout, QLabel, QScrollArea,
                                 QSizePolicy, QVBoxLayout, QWidget)


TREND_SECONDS = 60
METRICS = {
    "ph": (("酸碱度", "Acid–base"), "pH", 2, "#84e1cd"),
    "ec": (("电导率", "Conductivity"), "μS/cm", 1, "#85c9f6"),
    "chlorine": (("余氯", "Residual chlorine"), "mg/L", 2, "#f3ce92"),
    "turbidity": (("浊度", "Turbidity"), "NTU", 2, "#c1bdf5"),
}
PROBE_STATES = {
    "offline": ("探头离线或无应答", "Probe offline or unresponsive"),
    "unconfigured": ("待配置串口或地址", "Serial port or address required"),
    "config_error": ("地址或波特率配置错误", "Invalid address or baud rate"),
    "protocol_error": ("通讯帧异常", "Invalid response frame"),
    "stale": ("采样已过期", "Sample expired"),
    "range_required": ("待确认量程", "Confirm measurement range"),
}
CELL_REQUIRED = ("待确认电极常数", "Confirm cell constant")
DETAILS = (
    ("temperature_c", "温\u2060度 Temp.", 1, "°C"),
    ("tds_ppm", "TDS", 0, "ppm"),
    ("salinity_ppm", "盐\u2060度 Salinity", 0, "ppm"),
)

STYLE = """
QScrollArea#waterDashboard, QWidget#waterSurface { background: #132130; }
QFrame#waterHeader {
    border: 1px solid #385570; border-radius: 10px;
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #213c53, stop:1 #182b3f);
}
QFrame#waterCard, QFrame#phCard {
    border: 1px solid #30485d; border-radius: 9px;
    background: #17293a;
}
QFrame#phCard {
    border-color: #355960;
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #1e3c45, stop:1 #192e3d);
}
QLabel, QWidget#waterPlot { background: transparent; }
QLabel#waterTitle { color: #edf5fb; font-size: 17px; font-weight: 700; }
QLabel#waterSummary {
    color: #afc4d3; font-size: 11px; font-weight: 600;
}
QLabel#waterLegend { color: #afc4d3; font-size: 10px; }
QLabel#waterSummary[state="ok"] { color: #90e4cf; }
QLabel#waterSummary[state="attention"] { color: #ffd184; }
QLabel#waterName { font-size: 13px; font-weight: 700; }
QLabel#waterUnit {
    color: #afc4d3; font-size: 11px; font-weight: 600;
    padding: 2px 5px; border-radius: 4px; background: #243c50;
}
QLabel#waterValue {
    color: #edf6ff; font-family: 'Bahnschrift', 'Segoe UI', sans-serif;
    font-size: 30px; font-weight: 600;
}
QLabel#phValue {
    color: #cdf6eb; font-family: 'Bahnschrift', 'Segoe UI', sans-serif;
    font-size: 39px; font-weight: 600;
}
QLabel#waterValue[compact="true"], QLabel#phValue[compact="true"] { font-size: 22px; }
QLabel#waterDetail { color: #b0c6d4; font-size: 11px; }
QLabel#waterDetail[state="attention"] { color: #ffd184; }
QLabel#waterValue[state="waiting"], QLabel#phValue[state="waiting"],
QLabel#waterValue[state="attention"], QLabel#phValue[state="attention"] { color: #94aebe; }
QScrollBar:vertical { background: #132130; width: 8px; }
QScrollBar::handle:vertical { background: #435e75; border-radius: 3px; min-height: 24px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
"""


def _label(name, *, wrap=False):
    label = QLabel()
    label.setObjectName(name)
    label.setTextFormat(Qt.PlainText)
    label.setWordWrap(wrap)
    return label


def _heading(name, chinese, english):
    label = _label(name, wrap=True)
    label.setTextFormat(Qt.RichText)
    label.setText(f'{chinese} <nobr style="color: #afc4d3; font-size: 11px; font-weight: normal;">{english}</nobr>')
    label.setAccessibleName(f"{chinese} {english}")
    return label


def _style_property(widget, key, value):
    if widget.property(key) != value:
        widget.setProperty(key, value)
        widget.style().unpolish(widget)
        widget.style().polish(widget)
        widget.updateGeometry()


def _number(value):
    try:
        return value if type(value) in (int, float) and math.isfinite(value) else None
    except OverflowError:
        return None


class PhDial(QWidget):
    """Readout scale for pH, with tick marks from 0 to 14."""

    def __init__(self, accent):
        super().__init__()
        self.setObjectName("waterPlot")
        self.setMinimumWidth(54)
        self.setFixedHeight(52)
        self.accent = QColor(accent)
        self.value = None

    def set_reading(self, value, _timestamp):
        value = value if value is not None and 0 <= value <= 14 else None
        if self.value != value:
            self.value = value
            self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        cx, cy = self.width() / 2, 38
        radius = min(33, cx - 11)
        arc = QRectF(cx - radius, cy - radius, radius * 2, radius * 2)
        painter.setPen(QPen(QColor("#416069"), 5, Qt.SolidLine, Qt.RoundCap))
        painter.drawArc(arc, 180 * 16, -180 * 16)
        if self.value is not None:
            painter.setPen(QPen(self.accent, 5, Qt.SolidLine, Qt.RoundCap))
            painter.drawArc(arc, 180 * 16, -round(self.value / 14 * 180 * 16))
        for tick in range(15):
            angle = math.pi * tick / 14
            dx, dy = -math.cos(angle), -math.sin(angle)
            length = 5 if tick in (0, 7, 14) else 3
            painter.setPen(QColor("#89acb1") if length == 5 else QColor("#5a7c84"))
            outer = radius - 7
            painter.drawLine(QPointF(cx + dx * outer, cy + dy * outer),
                             QPointF(cx + dx * (outer - length), cy + dy * (outer - length)))
        if self.value is not None:
            angle = math.pi * self.value / 14
            tip = QPointF(cx - radius * math.cos(angle), cy - radius * math.sin(angle))
            painter.setPen(QPen(self.accent, 1.4))
            painter.setBrush(QColor("#f7fffd"))
            painter.drawEllipse(tip, 3.3, 3.3)
        font = painter.font()
        font.setPixelSize(10)
        painter.setFont(font)
        painter.setPen(QColor("#b5cad2"))
        for offset, label in ((-radius, "0"), (0, "7"), (radius, "14")):
            painter.drawText(QRectF(cx + offset - 9, 41, 18, 11), Qt.AlignCenter, label)


class TrendPlot(QWidget):
    """Plot one point per second, filling rightward before the window rolls."""

    def __init__(self, accent):
        super().__init__()
        self.setObjectName("waterPlot")
        self.setMinimumWidth(28)
        self.setFixedHeight(32)
        self.accent = QColor(accent)
        self.samples = deque()
        self._started_at = None
        self.setToolTip(
            f"数据从左向右累积，满 {TREND_SECONDS} 秒后滚动。纵轴按当前数据缩放。\n"
            f"New reports appear to the right. The chart rolls after {TREND_SECONDS} s and scales to the visible values.")

    def set_reading(self, value, timestamp):
        if value is None:
            if self.samples:
                self.samples.clear()
                self._started_at = None
                self.update()
            return
        second = int(timestamp)
        if self.samples:
            previous_second, previous_value = self.samples[-1]
            if second < previous_second or (second == previous_second and value == previous_value):
                return
            if second == previous_second:
                self.samples.pop()
        else:
            self._started_at = second
        self.samples.append((second, value))
        while self.samples[0][0] < second - TREND_SECONDS:
            self.samples.popleft()
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        plot = QRectF(4, 4, self.width() - 8, self.height() - 13)
        painter.setPen(QColor("#345065"))
        for fraction in (0, .5):
            y = plot.top() + fraction * plot.height()
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
        axis_y = plot.bottom() + 5
        axis_end = QPointF(plot.right(), axis_y)
        painter.setPen(QColor("#658398"))
        painter.drawLine(QPointF(plot.left(), axis_y), axis_end)
        painter.drawLine(axis_end, QPointF(plot.right() - 3, axis_y - 2))
        painter.drawLine(axis_end, QPointF(plot.right() - 3, axis_y + 2))
        if not self.samples:
            return

        low = min(value for _, value in self.samples)
        high = max(value for _, value in self.samples)
        # Scaling first also keeps the projection finite for extreme inputs.
        scale = max(abs(low), abs(high), 1.)
        low, high = low / scale, high / scale
        latest = self.samples[-1][0]
        start = max(self._started_at, latest - TREND_SECONDS)
        line = QPainterPath()
        previous = None
        for second, value in self.samples:
            fraction = (value / scale - low) / (high - low) if high > low else .5
            x = plot.left() + (second - start) / TREND_SECONDS * plot.width()
            point = QPointF(x, plot.bottom() - fraction * plot.height())
            if previous is None or second - previous > 1:
                line.moveTo(point)
            else:
                line.lineTo(point)
            previous = second
        painter.setPen(QPen(self.accent, 1.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        painter.drawPath(line)
        painter.setPen(Qt.NoPen)
        painter.setBrush(self.accent)
        painter.drawEllipse(point, 2.6, 2.6)


class MetricCard(QFrame):
    def __init__(self, key, names, unit, precision, accent):
        super().__init__()
        self.key, self.precision = key, precision
        self.setObjectName("phCard" if key == "ph" else "waterCard")
        box = QVBoxLayout(self)
        box.setContentsMargins(9, 4, 9, 4)
        box.setSpacing(0)
        heading = QHBoxLayout()
        heading.setSpacing(5)
        self.name = _heading("waterName", *names)
        self.name.setStyleSheet(f"color: {accent};")
        self.unit = _label("waterUnit")
        self.unit.setText(unit)
        heading.addWidget(self.name, 1)
        heading.addWidget(self.unit, 0, Qt.AlignVCenter)
        box.addLayout(heading)

        reading = QHBoxLayout()
        reading.setSpacing(6)
        self.value = _label("phValue" if key == "ph" else "waterValue")
        self.value.setSizePolicy(QSizePolicy.Minimum, QSizePolicy.Preferred)
        self.plot = PhDial(accent) if key == "ph" else TrendPlot(accent)
        if key == "ph":
            self.plot.setToolTip("pH 显示刻度 0–14\npH display scale from 0 to 14")
        reading.addWidget(self.value)
        reading.addWidget(self.plot, 1)
        box.addLayout(reading)
        self.detail = _label("waterDetail", wrap=True)
        box.addWidget(self.detail)

    def render(self, entry, no_telemetry, timestamp):
        status = entry.get("status")
        value = _number(entry.get("value")) if status == "ok" else None
        state = "waiting"
        messages = []
        if value is not None:
            state = "ok"
        elif isinstance(status, str) and status in PROBE_STATES:
            state = "attention"
            warning = CELL_REQUIRED if status == "range_required" and self.key == "ec" else PROBE_STATES[status]
            messages.extend(warning)
        elif no_telemetry:
            messages.extend(("无实时遥测", "No live telemetry"))
        else:
            messages.extend(("等待水质数据", "Awaiting probe data"))

        text = "—" if value is None else f"{value:.{self.precision}f}"
        if len(text) > 9:
            text = f"{value:.1e}"
        _style_property(self.value, "state", state)
        _style_property(self.value, "compact", len(text) > 7)
        self.value.setText(text)
        self.plot.set_reading(value, timestamp)

        if status in ("ok", "range_required"):
            extra = []
            for field, name, digits, unit in DETAILS:
                number = _number(entry.get(field))
                if number is not None:
                    extra.append(f"{name} {number:.{digits}f} {unit}")
            if extra:
                messages.append("  · ".join(extra))
        _style_property(self.detail, "state", state)
        self.detail.setText("\n".join(messages))
        self.detail.setVisible(bool(messages))
        self.setToolTip(str(entry.get("detail") or ""))
        return value is not None


class WaterDashboard(QScrollArea):
    def __init__(self):
        super().__init__()
        self.has_telemetry = False
        self.setObjectName("waterDashboard")
        self.setWidgetResizable(True)
        self.setFrameShape(QFrame.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setStyleSheet(STYLE)

        content = QWidget()
        content.setObjectName("waterSurface")
        self.setWidget(content)
        layout = QVBoxLayout(content)
        layout.setContentsMargins(5, 5, 5, 6)
        layout.setSpacing(4)
        header = QFrame()
        header.setObjectName("waterHeader")
        header_box = QVBoxLayout(header)
        header_box.setContentsMargins(9, 5, 9, 5)
        header_box.setSpacing(3)
        self.title = _heading("waterTitle", "水质仪表盘", "Water quality")
        header_box.addWidget(self.title)
        self.summary = _label("waterSummary", wrap=True)
        header_box.addWidget(self.summary)
        layout.addWidget(header)

        self.cards = {key: MetricCard(key, *metric) for key, metric in METRICS.items()}
        layout.addWidget(self.cards["ph"])
        legend = QHBoxLayout()
        legend.setContentsMargins(9, 0, 9, 0)
        legend.setSpacing(4)
        caption = _label("waterLegend", wrap=True)
        caption.setText(f"趋势 Trend · {TREND_SECONDS} s")
        direction = _label("waterLegend", wrap=True)
        direction.setText("旧→新 Old→New")
        direction.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        legend.addWidget(caption, 1)
        legend.addWidget(direction)
        layout.addLayout(legend)
        for key, card in self.cards.items():
            if key != "ph":
                layout.addWidget(card)
        layout.addStretch()
        self.set_telemetry({}, False, 0.)

    def set_telemetry(self, packet, fresh, timestamp):
        self.has_telemetry |= fresh
        readings = packet.get("water_quality") if fresh else None
        valid = 0
        for key, card in self.cards.items():
            entry = readings.get(key) if isinstance(readings, dict) else None
            valid += card.render(entry if isinstance(entry, dict) else {},
                                 self.has_telemetry and not fresh, timestamp)

        total = len(self.cards)
        if fresh:
            summary = f"{valid} / {total} 项有效 · valid"
            state = "ok" if valid == total else "attention"
        else:
            summary = "无实时遥测 · No live telemetry" if self.has_telemetry else "等待遥测 · Awaiting telemetry"
            state = "waiting"
        _style_property(self.summary, "state", state)
        self.summary.setText(summary)

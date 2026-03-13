#!/usr/bin/env python3
"""
UMRR-0A Type 29 Radar Sensor - GUI Display

Cross-platform (macOS, Linux) radar visualization using PyQt6.
Displays a PPI radar view with detected targets, plus sensor status
and statistics panels.

Requires: PyQt6, pyserial
"""

import sys
import math
import time
import argparse
import threading
from collections import deque

from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGroupBox, QLabel, QGridLayout, QSplitter, QTableWidget,
    QTableWidgetItem, QHeaderView, QStatusBar, QComboBox,
    QPushButton, QSpinBox, QFrame,
)
from PyQt6.QtCore import Qt, QTimer, pyqtSignal, QObject, QRectF, QPointF
from PyQt6.QtGui import (
    QPainter, QPen, QBrush, QColor, QFont, QRadialGradient,
    QPainterPath, QFontMetrics, QFontDatabase,
)

import platform

_mono_cache = None

def mono_font_family():
    """Return a monospace font family name that exists on the current platform."""
    global _mono_cache
    if _mono_cache:
        return _mono_cache
    if platform.system() == "Darwin":
        _mono_cache = "Menlo"
    else:
        # Linux / fallback — QFontDatabase requires QApplication to exist
        try:
            families = QFontDatabase.families()
            for name in ["DejaVu Sans Mono", "Liberation Mono", "Noto Sans Mono"]:
                if name in families:
                    _mono_cache = name
                    break
        except Exception:
            pass
        if not _mono_cache:
            _mono_cache = "Monospace"
    return _mono_cache

# Import parser logic
from umrr0a_parser import (
    RadarReader, parse_can_message, LEGACY_START, LEGACY_END,
)


# --- Radar Display Widget ---

class RadarView(QWidget):
    """PPI (Plan Position Indicator) radar display."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(500, 500)
        self._mono = mono_font_family()
        self.objects = []  # list of parsed object dicts
        self.object_trails = {}  # obj_id -> deque of (x, y, timestamp)
        self.max_range = 100.0  # meters, auto-adjusts
        self.range_rings = [25, 50, 75, 100]
        self.trail_length = 50  # max trail points per object
        self.trail_duration = 5.0  # seconds to keep trail
        self.sensor_time_s = 0.0
        self.cycle_count = 0

        self.bg_color = QColor(10, 15, 10)
        self.grid_color = QColor(0, 80, 0)
        self.grid_color_light = QColor(0, 50, 0)
        self.text_color = QColor(0, 200, 0)
        self.target_color = QColor(0, 255, 80)
        self.trail_color = QColor(0, 150, 50, 100)
        self.sweep_color = QColor(0, 255, 0, 30)

    def update_objects(self, objects):
        """Update displayed objects and trails."""
        now = time.time()
        self.objects = objects

        # Update trails
        active_ids = set()
        for obj in objects:
            oid = obj.get('object_id', -1)
            active_ids.add(oid)
            if oid not in self.object_trails:
                self.object_trails[oid] = deque(maxlen=self.trail_length)
            self.object_trails[oid].append((
                obj.get('x_point_m', 0),
                obj.get('y_point_m', 0),
                now,
            ))

        # Prune old trails
        cutoff = now - self.trail_duration
        for oid in list(self.object_trails.keys()):
            trail = self.object_trails[oid]
            while trail and trail[0][2] < cutoff:
                trail.popleft()
            if not trail:
                del self.object_trails[oid]

        # Auto-adjust range
        if objects:
            max_dist = max(
                math.sqrt(o.get('x_point_m', 0)**2 + o.get('y_point_m', 0)**2)
                for o in objects
            )
            desired = max(25, math.ceil(max_dist / 25) * 25 + 25)
            if desired != self.max_range:
                self.max_range = desired
                step = self.max_range / 4
                self.range_rings = [step * i for i in range(1, 5)]

        self.update()

    def _world_to_screen(self, x_m, y_m, cx, cy, scale):
        """Convert world coords (x=lateral, y=range) to screen coords."""
        sx = cx + x_m * scale
        sy = cy - y_m * scale  # y increases upward in world, downward on screen
        return sx, sy

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, self.bg_color)

        # Center of radar at bottom-center (sensor position)
        cx = w / 2
        cy = h - 40
        available = min(w / 2 - 20, cy - 20)
        scale = available / self.max_range

        # Draw range rings
        pen_ring = QPen(self.grid_color, 1)
        pen_ring_light = QPen(self.grid_color_light, 1, Qt.PenStyle.DashLine)
        font_small = QFont(self._mono, 9)
        p.setFont(font_small)

        for i, r in enumerate(self.range_rings):
            radius = r * scale
            pen = pen_ring if (i % 2 == 1 or i == len(self.range_rings) - 1) else pen_ring_light
            p.setPen(pen)
            p.drawEllipse(QPointF(cx, cy), radius, radius)
            # Range label
            p.setPen(QPen(self.text_color, 1))
            p.drawText(int(cx + 4), int(cy - radius + 14), f"{r:.0f}m")

        # Draw radial lines (every 30 degrees in upper hemisphere)
        p.setPen(pen_ring_light)
        outer_r = self.max_range * scale
        for angle_deg in range(-90, 91, 30):
            rad = math.radians(angle_deg)
            ex = cx + outer_r * math.sin(rad)
            ey = cy - outer_r * math.cos(rad)
            p.drawLine(QPointF(cx, cy), QPointF(ex, ey))

        # Draw axis labels
        p.setPen(QPen(self.text_color, 1))
        p.setFont(QFont(self._mono, 10))
        p.drawText(int(cx - 15), int(cy + 18), "0m")
        p.drawText(int(cx + outer_r + 5), int(cy + 5), f"+{self.max_range:.0f}m")
        p.drawText(int(cx - outer_r - 45), int(cy + 5), f"-{self.max_range:.0f}m")
        p.drawText(int(cx - 25), 15, f"{self.max_range:.0f}m")

        # Draw axis arrows
        p.setPen(QPen(self.grid_color, 1))
        # X-axis (lateral)
        p.drawLine(int(cx - outer_r), int(cy), int(cx + outer_r), int(cy))
        # Y-axis (range)
        p.drawLine(int(cx), int(cy), int(cx), int(cy - outer_r))

        # Draw sensor position marker
        p.setPen(QPen(QColor(255, 200, 0), 2))
        p.setBrush(QBrush(QColor(255, 200, 0)))
        sensor_size = 6
        triangle = [
            QPointF(cx, cy - sensor_size * 1.5),
            QPointF(cx - sensor_size, cy + sensor_size * 0.5),
            QPointF(cx + sensor_size, cy + sensor_size * 0.5),
        ]
        p.drawPolygon(triangle)

        # Draw object trails
        for oid, trail in self.object_trails.items():
            if len(trail) < 2:
                continue
            for i in range(1, len(trail)):
                x0, y0, t0 = trail[i - 1]
                x1, y1, t1 = trail[i]
                sx0, sy0 = self._world_to_screen(x0, y0, cx, cy, scale)
                sx1, sy1 = self._world_to_screen(x1, y1, cx, cy, scale)
                alpha = int(40 + 80 * (i / len(trail)))
                p.setPen(QPen(QColor(0, 150, 50, alpha), 1))
                p.drawLine(QPointF(sx0, sy0), QPointF(sx1, sy1))

        # Draw objects (targets)
        font_target = QFont(self._mono, 8)
        p.setFont(font_target)

        for obj in self.objects:
            x = obj.get('x_point_m', 0)
            y = obj.get('y_point_m', 0)
            speed = obj.get('speed_abs_kmh', 0)
            heading = obj.get('heading_deg', 0)
            oid = obj.get('object_id', 0)
            vclass = obj.get('vehicle_class', '')
            obj_len = obj.get('object_length_m', 0)

            sx, sy = self._world_to_screen(x, y, cx, cy, scale)

            # Target blip - size based on object length
            blip_size = max(4, min(12, obj_len * scale * 0.3))

            # Color based on speed
            if abs(speed) < 2:
                color = QColor(100, 100, 255)   # slow/stationary = blue
            elif speed > 0:
                color = QColor(0, 255, 80)      # approaching = green
            else:
                color = QColor(255, 80, 80)     # receding = red

            # Draw blip
            p.setPen(QPen(color, 2))
            p.setBrush(QBrush(color.darker(150)))
            p.drawEllipse(QPointF(sx, sy), blip_size, blip_size)

            # Draw heading indicator (line from center of blip)
            if abs(speed) > 0.5:
                head_rad = math.radians(heading)
                arrow_len = min(20, abs(speed) * 1.5)
                ax = sx + arrow_len * math.sin(head_rad)
                ay = sy - arrow_len * math.cos(head_rad)
                p.setPen(QPen(color, 2))
                p.drawLine(QPointF(sx, sy), QPointF(ax, ay))

            # Label
            p.setPen(QPen(QColor(255, 255, 255, 200), 1))
            label = f"#{oid} {speed:.0f}km/h"
            p.drawText(int(sx + blip_size + 3), int(sy - 2), label)
            p.setPen(QPen(QColor(180, 180, 180, 160), 1))
            p.drawText(int(sx + blip_size + 3), int(sy + 11), f"{vclass}")

        # Draw info overlay (top-left)
        p.setPen(QPen(self.text_color, 1))
        p.setFont(QFont(self._mono, 10))
        p.drawText(10, 20, f"Range: {self.max_range:.0f}m")
        p.drawText(10, 35, f"Objects: {len(self.objects)}")
        p.drawText(10, 50, f"Cycle: {self.cycle_count}")

        # Legend (top-right)
        legend_x = w - 160
        p.setFont(QFont(self._mono, 9))
        p.setPen(QPen(QColor(100, 100, 255), 1))
        p.drawText(legend_x, 20, "● Stationary")
        p.setPen(QPen(QColor(0, 255, 80), 1))
        p.drawText(legend_x, 35, "● Approaching")
        p.setPen(QPen(QColor(255, 80, 80), 1))
        p.drawText(legend_x, 50, "● Receding")

        p.end()


# --- Data Bridge (thread-safe signal emitter) ---

class DataBridge(QObject):
    """Bridge between serial reader thread and Qt GUI."""
    frame_received = pyqtSignal(list)  # list of (msg_type, parsed) tuples
    connection_status = pyqtSignal(str)
    error = pyqtSignal(str)


# --- Main Window ---

class RadarMainWindow(QMainWindow):
    def __init__(self, port, baudrate):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.reader = None
        self.reader_thread = None
        self.running = False

        self.bridge = DataBridge()
        self.bridge.frame_received.connect(self._on_frame_received)
        self.bridge.connection_status.connect(self._on_connection_status)
        self.bridge.error.connect(self._on_error)

        self.frame_count = 0
        self.msg_counts = {}
        self.last_update_time = time.time()
        self.frame_rate = 0.0
        self.frame_times = deque(maxlen=50)

        self._mono = mono_font_family()
        self._setup_ui()
        self._start_reader()

    def _setup_ui(self):
        self.setWindowTitle("UMRR-0A Type 29 Radar — Live View")
        self.setMinimumSize(1100, 700)
        self.resize(1300, 800)

        # Central widget
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)
        main_layout.setContentsMargins(4, 4, 4, 4)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        main_layout.addWidget(splitter)

        # Left: Radar view
        self.radar_view = RadarView()
        splitter.addWidget(self.radar_view)

        # Right: Info panels
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(2, 2, 2, 2)
        right_layout.setSpacing(4)

        # Connection controls
        conn_group = QGroupBox("Connection")
        conn_grid = QGridLayout(conn_group)
        conn_grid.setSpacing(3)

        self.port_label = QLabel(f"Port: {self.port}")
        self.baud_label = QLabel(f"Baud: {self.baudrate}")
        self.conn_status_label = QLabel("Connecting...")
        self.conn_status_label.setStyleSheet("color: orange; font-weight: bold;")

        conn_grid.addWidget(self.port_label, 0, 0)
        conn_grid.addWidget(self.baud_label, 0, 1)
        conn_grid.addWidget(self.conn_status_label, 1, 0, 1, 2)
        right_layout.addWidget(conn_group)

        # Sensor status
        sensor_group = QGroupBox("Sensor Status")
        sensor_grid = QGridLayout(sensor_group)
        sensor_grid.setSpacing(2)

        self.sensor_labels = {}
        fields = [
            ("Uptime", "uptime"), ("Status", "status"),
            ("Network ID", "network_id"), ("Interface", "interface"),
            ("Blind", "blind"), ("Error", "error"),
            ("Interference", "interference"), ("Rain", "rain"),
        ]
        for i, (label, key) in enumerate(fields):
            row, col = divmod(i, 2)
            lbl = QLabel(f"{label}:")
            lbl.setStyleSheet("font-weight: bold; font-size: 11px;")
            val = QLabel("—")
            val.setStyleSheet(f"font-family: {self._mono}; font-size: 11px;")
            sensor_grid.addWidget(lbl, row, col * 2)
            sensor_grid.addWidget(val, row, col * 2 + 1)
            self.sensor_labels[key] = val

        right_layout.addWidget(sensor_group)

        # Object control
        obj_ctrl_group = QGroupBox("Cycle Info")
        obj_ctrl_grid = QGridLayout(obj_ctrl_group)
        obj_ctrl_grid.setSpacing(2)

        self.cycle_labels = {}
        cycle_fields = [
            ("Cycle", "cycle"), ("Duration", "duration"),
            ("Objects", "objects"), ("Msgs/Obj", "msgs"),
            ("Frame Rate", "fps"), ("Frames", "frames"),
        ]
        for i, (label, key) in enumerate(cycle_fields):
            row, col = divmod(i, 2)
            lbl = QLabel(f"{label}:")
            lbl.setStyleSheet("font-weight: bold; font-size: 11px;")
            val = QLabel("—")
            val.setStyleSheet(f"font-family: {self._mono}; font-size: 11px;")
            obj_ctrl_grid.addWidget(lbl, row, col * 2)
            obj_ctrl_grid.addWidget(val, row, col * 2 + 1)
            self.cycle_labels[key] = val

        right_layout.addWidget(obj_ctrl_group)

        # Object table
        obj_group = QGroupBox("Detected Objects")
        obj_layout = QVBoxLayout(obj_group)

        self.obj_table = QTableWidget()
        self.obj_table.setColumnCount(7)
        self.obj_table.setHorizontalHeaderLabels([
            "ID", "X (m)", "Y (m)", "Speed", "Heading", "Length", "Class"
        ])
        self.obj_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.Stretch
        )
        self.obj_table.setStyleSheet(f"font-family: {self._mono}; font-size: 11px;")
        self.obj_table.verticalHeader().setVisible(False)
        self.obj_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        obj_layout.addWidget(self.obj_table)
        right_layout.addWidget(obj_group)

        # Statistics (raw)
        stats_group = QGroupBox("Statistics / Raw Messages")
        stats_layout = QVBoxLayout(stats_group)
        self.stats_table = QTableWidget()
        self.stats_table.setColumnCount(3)
        self.stats_table.setHorizontalHeaderLabels(["CAN ID", "Len", "Data (hex)"])
        self.stats_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.Stretch
        )
        self.stats_table.setStyleSheet(f"font-family: {self._mono}; font-size: 10px;")
        self.stats_table.verticalHeader().setVisible(False)
        self.stats_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.stats_table.setMaximumHeight(140)
        stats_layout.addWidget(self.stats_table)
        right_layout.addWidget(stats_group)

        right_layout.addStretch()
        splitter.addWidget(right_panel)
        splitter.setSizes([700, 400])

        # Status bar
        self.statusBar().showMessage("Starting...")

    def _start_reader(self):
        """Start the serial reader in a background thread."""
        self.running = True
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

    def _reader_loop(self):
        """Background thread: read serial data and emit signals."""
        try:
            self.reader = RadarReader(self.port, self.baudrate)
            self.bridge.connection_status.emit("Connected")
        except Exception as e:
            self.bridge.error.emit(f"Connection failed: {e}")
            return

        while self.running:
            try:
                frames = self.reader.read_and_parse()
                for frame in frames:
                    frame_type, messages, info = frame
                    parsed_msgs = []
                    for can_id, data in messages:
                        msg_type, parsed = parse_can_message(can_id, data)
                        parsed_msgs.append((msg_type, can_id, parsed))
                    self.bridge.frame_received.emit(parsed_msgs)
            except Exception as e:
                self.bridge.error.emit(f"Read error: {e}")
                time.sleep(1.0)

    def _on_frame_received(self, parsed_msgs):
        """Handle a complete frame of parsed CAN messages (Qt main thread)."""
        now = time.time()
        self.frame_count += 1
        self.frame_times.append(now)

        # Calculate frame rate
        if len(self.frame_times) > 1:
            dt = self.frame_times[-1] - self.frame_times[0]
            if dt > 0:
                self.frame_rate = (len(self.frame_times) - 1) / dt

        objects = []
        stats_rows = []

        for msg_type, can_id, parsed in parsed_msgs:
            self.msg_counts[msg_type] = self.msg_counts.get(msg_type, 0) + 1

            if msg_type == "SENSOR_CONTROL":
                self._update_sensor_status(parsed)

            elif msg_type == "OBJECT_CONTROL":
                self._update_cycle_info(parsed)

            elif msg_type == "OBJECT_DATA":
                objects.append(parsed)

            elif msg_type in ("STATISTICS", "TIMING_INFO", "UNKNOWN"):
                stats_rows.append((f"0x{can_id:03X}", parsed))

        # Update radar view
        if objects or self.frame_count % 5 == 0:
            self.radar_view.update_objects(objects)

        # Update object table
        self._update_object_table(objects)

        # Update stats table (throttled)
        if stats_rows and self.frame_count % 10 == 0:
            self._update_stats_table(stats_rows)

        # Update status bar
        self.cycle_labels["fps"].setText(f"{self.frame_rate:.1f} Hz")
        self.cycle_labels["frames"].setText(str(self.frame_count))

    def _update_sensor_status(self, parsed):
        uptime_s = parsed.get('time_since_start_s', 0)
        mins, secs = divmod(uptime_s, 60)
        hours, mins = divmod(mins, 60)
        if hours > 0:
            self.sensor_labels["uptime"].setText(f"{int(hours)}h {int(mins)}m {secs:.0f}s")
        else:
            self.sensor_labels["uptime"].setText(f"{int(mins)}m {secs:.1f}s")

        status = parsed.get('sensor_status', 0)
        status_text = "Normal" if status == 0 else f"0x{status:02X}"
        self.sensor_labels["status"].setText(status_text)
        self.sensor_labels["network_id"].setText(str(parsed.get('network_id', '—')))
        self.sensor_labels["interface"].setText(str(parsed.get('interface_mode', '—')))

        for diag_key, label_key in [
            ('diag_blind', 'blind'), ('diag_error', 'error'),
            ('diag_interference', 'interference'), ('diag_rain', 'rain'),
        ]:
            val = parsed.get(diag_key, False)
            label = self.sensor_labels[label_key]
            if val:
                label.setText("YES")
                label.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: red; font-weight: bold;")
            else:
                label.setText("No")
                label.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: green;")

    def _update_cycle_info(self, parsed):
        self.cycle_labels["cycle"].setText(str(parsed.get('cycle_count', '—')))
        self.cycle_labels["duration"].setText(f"{parsed.get('cycle_duration_ms', '—')} ms")
        self.cycle_labels["objects"].setText(str(parsed.get('num_objects', '—')))
        self.cycle_labels["msgs"].setText(str(parsed.get('num_messages_per_object', '—')))
        self.radar_view.cycle_count = parsed.get('cycle_count', 0)

    def _update_object_table(self, objects):
        self.obj_table.setRowCount(len(objects))
        for i, obj in enumerate(objects):
            items = [
                str(obj.get('object_id', '')),
                f"{obj.get('x_point_m', 0):+.1f}",
                f"{obj.get('y_point_m', 0):+.1f}",
                f"{obj.get('speed_abs_kmh', 0):+.1f} km/h",
                f"{obj.get('heading_deg', 0):+.1f}°",
                f"{obj.get('object_length_m', 0):.1f} m",
                obj.get('vehicle_class', ''),
            ]
            for j, text in enumerate(items):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.obj_table.setItem(i, j, item)

    def _update_stats_table(self, stats_rows):
        self.stats_table.setRowCount(len(stats_rows))
        for i, (can_id_str, parsed) in enumerate(stats_rows):
            raw = parsed.get('raw', '')
            length = parsed.get('length', len(raw) // 2)
            self.stats_table.setItem(i, 0, QTableWidgetItem(can_id_str))
            self.stats_table.setItem(i, 1, QTableWidgetItem(str(length)))
            # Format hex with spaces
            hex_spaced = ' '.join(raw[j:j+2] for j in range(0, len(raw), 2))
            self.stats_table.setItem(i, 2, QTableWidgetItem(hex_spaced))

    def _on_connection_status(self, status):
        self.conn_status_label.setText(status)
        if status == "Connected":
            self.conn_status_label.setStyleSheet("color: green; font-weight: bold;")
            self.statusBar().showMessage(f"Connected to {self.port} at {self.baudrate} baud")
        else:
            self.conn_status_label.setStyleSheet("color: orange; font-weight: bold;")

    def _on_error(self, msg):
        self.conn_status_label.setText(f"Error: {msg}")
        self.conn_status_label.setStyleSheet("color: red; font-weight: bold;")
        self.statusBar().showMessage(f"Error: {msg}")

    def closeEvent(self, event):
        self.running = False
        if self.reader:
            try:
                self.reader.close()
            except Exception:
                pass
        event.accept()


def main():
    parser = argparse.ArgumentParser(description='UMRR-0A Radar GUI')
    parser.add_argument('--port', default='/dev/tty.usbserial-6',
                        help='Serial port (default: /dev/tty.usbserial-6)')
    parser.add_argument('--baud', type=int, default=115200,
                        help='Baud rate (default: 115200)')
    args = parser.parse_args()

    app = QApplication(sys.argv)

    # Dark theme stylesheet
    app.setStyleSheet("""
        QMainWindow, QWidget {
            background-color: #1a1a2e;
            color: #e0e0e0;
        }
        QGroupBox {
            border: 1px solid #333355;
            border-radius: 4px;
            margin-top: 8px;
            padding-top: 8px;
            font-weight: bold;
            color: #80a0ff;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: 8px;
            padding: 0 4px;
        }
        QLabel {
            color: #c0c0d0;
        }
        QTableWidget {
            background-color: #0f0f1e;
            gridline-color: #2a2a45;
            color: #d0d0e0;
            border: 1px solid #333355;
        }
        QTableWidget::item {
            padding: 2px;
        }
        QHeaderView::section {
            background-color: #1a1a35;
            color: #8080cc;
            border: 1px solid #2a2a45;
            padding: 3px;
            font-weight: bold;
        }
        QStatusBar {
            background-color: #0f0f1e;
            color: #80a0ff;
            border-top: 1px solid #333355;
        }
        QSplitter::handle {
            background-color: #333355;
            width: 3px;
        }
    """)

    window = RadarMainWindow(args.port, args.baud)
    window.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()

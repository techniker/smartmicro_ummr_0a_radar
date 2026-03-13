#!/usr/bin/env python3
"""
UMRR-0A Type 29 Radar Sensor - GUI Display

Cross-platform (macOS, Linux) radar visualization using PyQt6.
Displays a PPI radar view with detected targets, plus all decoded
sensor parameters, diagnostics, statistics, and environment data.

Requires: PyQt6, pyserial
"""

import sys
import math
import time
import argparse
import threading
from collections import deque, defaultdict

from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGroupBox, QLabel, QGridLayout, QSplitter, QTableWidget,
    QTableWidgetItem, QHeaderView, QScrollArea, QFrame,
)
from PyQt6.QtCore import Qt, pyqtSignal, QObject, QPointF
from PyQt6.QtGui import (
    QPainter, QPen, QBrush, QColor, QFont, QFontDatabase,
)

import platform

from umrr0a_parser import RadarReader, parse_can_message

_mono_cache = None

def mono_font_family():
    global _mono_cache
    if _mono_cache:
        return _mono_cache
    if platform.system() == "Darwin":
        _mono_cache = "Menlo"
    else:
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


# --- Helper: create a labeled value row ---

def make_kv_row(grid, row, col_offset, label_text, mono_family):
    """Add a label: value pair to a grid layout. Returns the value QLabel."""
    lbl = QLabel(f"{label_text}:")
    lbl.setStyleSheet("font-weight: bold; font-size: 11px;")
    val = QLabel("—")
    val.setStyleSheet(f"font-family: {mono_family}; font-size: 11px;")
    val.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    grid.addWidget(lbl, row, col_offset)
    grid.addWidget(val, row, col_offset + 1)
    return val


# --- Radar Display Widget ---

class RadarView(QWidget):
    """PPI (Plan Position Indicator) radar display."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(500, 500)
        self._mono = mono_font_family()
        self.objects = []
        self.object_trails = {}
        self.max_range = 100.0
        self.range_rings = [25, 50, 75, 100]
        self.trail_length = 50
        self.trail_duration = 5.0
        self.sensor_time_s = 0.0
        self.cycle_count = 0
        self.num_objects = 0
        self.hr_uptime_s = None

        self.bg_color = QColor(10, 15, 10)
        self.grid_color = QColor(0, 80, 0)
        self.grid_color_light = QColor(0, 50, 0)
        self.text_color = QColor(0, 200, 0)

    def update_objects(self, objects):
        now = time.time()
        self.objects = objects

        for obj in objects:
            oid = obj.get('object_id', -1)
            if oid not in self.object_trails:
                self.object_trails[oid] = deque(maxlen=self.trail_length)
            self.object_trails[oid].append((
                obj.get('x_point_m', 0), obj.get('y_point_m', 0), now,
            ))

        cutoff = now - self.trail_duration
        for oid in list(self.object_trails.keys()):
            trail = self.object_trails[oid]
            while trail and trail[0][2] < cutoff:
                trail.popleft()
            if not trail:
                del self.object_trails[oid]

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

    def _w2s(self, x_m, y_m, cx, cy, scale):
        return cx + x_m * scale, cy - y_m * scale

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, self.bg_color)

        cx = w / 2
        cy = h - 40
        available = min(w / 2 - 20, cy - 20)
        scale = available / self.max_range

        # Range rings
        for i, r in enumerate(self.range_rings):
            radius = r * scale
            pen = QPen(self.grid_color, 1) if (i % 2 == 1 or i == len(self.range_rings) - 1) else QPen(self.grid_color_light, 1, Qt.PenStyle.DashLine)
            p.setPen(pen)
            p.drawEllipse(QPointF(cx, cy), radius, radius)
            p.setPen(QPen(self.text_color, 1))
            p.setFont(QFont(self._mono, 9))
            p.drawText(int(cx + 4), int(cy - radius + 14), f"{r:.0f}m")

        # Radial lines
        p.setPen(QPen(self.grid_color_light, 1, Qt.PenStyle.DashLine))
        outer_r = self.max_range * scale
        for angle_deg in range(-90, 91, 30):
            rad = math.radians(angle_deg)
            p.drawLine(QPointF(cx, cy), QPointF(cx + outer_r * math.sin(rad), cy - outer_r * math.cos(rad)))

        # Axes
        p.setPen(QPen(self.grid_color, 1))
        p.drawLine(int(cx - outer_r), int(cy), int(cx + outer_r), int(cy))
        p.drawLine(int(cx), int(cy), int(cx), int(cy - outer_r))

        # Axis labels
        p.setPen(QPen(self.text_color, 1))
        p.setFont(QFont(self._mono, 10))
        p.drawText(int(cx - 15), int(cy + 18), "0m")
        p.drawText(int(cx + outer_r + 5), int(cy + 5), f"+{self.max_range:.0f}m")
        p.drawText(int(cx - outer_r - 45), int(cy + 5), f"-{self.max_range:.0f}m")
        p.drawText(int(cx - 25), 15, f"{self.max_range:.0f}m")

        # Sensor marker (triangle)
        p.setPen(QPen(QColor(255, 200, 0), 2))
        p.setBrush(QBrush(QColor(255, 200, 0)))
        s = 6
        p.drawPolygon([QPointF(cx, cy - s * 1.5), QPointF(cx - s, cy + s * 0.5), QPointF(cx + s, cy + s * 0.5)])

        # Trails
        for oid, trail in self.object_trails.items():
            if len(trail) < 2:
                continue
            for i in range(1, len(trail)):
                sx0, sy0 = self._w2s(trail[i-1][0], trail[i-1][1], cx, cy, scale)
                sx1, sy1 = self._w2s(trail[i][0], trail[i][1], cx, cy, scale)
                alpha = int(40 + 80 * (i / len(trail)))
                p.setPen(QPen(QColor(0, 150, 50, alpha), 1))
                p.drawLine(QPointF(sx0, sy0), QPointF(sx1, sy1))

        # Objects
        p.setFont(QFont(self._mono, 8))
        for obj in self.objects:
            x, y = obj.get('x_point_m', 0), obj.get('y_point_m', 0)
            speed = obj.get('speed_abs_kmh', 0)
            heading = obj.get('heading_deg', 0)
            oid = obj.get('object_id', 0)
            vclass = obj.get('vehicle_class', '')
            obj_len = obj.get('object_length_m', 0)
            sx, sy = self._w2s(x, y, cx, cy, scale)
            blip_size = max(4, min(12, obj_len * scale * 0.3))

            if abs(speed) < 2:
                color = QColor(100, 100, 255)
            elif speed > 0:
                color = QColor(0, 255, 80)
            else:
                color = QColor(255, 80, 80)

            p.setPen(QPen(color, 2))
            p.setBrush(QBrush(color.darker(150)))
            p.drawEllipse(QPointF(sx, sy), blip_size, blip_size)

            if abs(speed) > 0.5:
                head_rad = math.radians(heading)
                arrow_len = min(20, abs(speed) * 1.5)
                p.drawLine(QPointF(sx, sy), QPointF(sx + arrow_len * math.sin(head_rad), sy - arrow_len * math.cos(head_rad)))

            p.setPen(QPen(QColor(255, 255, 255, 200), 1))
            p.drawText(int(sx + blip_size + 3), int(sy - 2), f"#{oid} {speed:.0f}km/h")
            p.setPen(QPen(QColor(180, 180, 180, 160), 1))
            p.drawText(int(sx + blip_size + 3), int(sy + 11), vclass)

        # HUD overlay
        p.setPen(QPen(self.text_color, 1))
        p.setFont(QFont(self._mono, 10))
        y_pos = 20
        p.drawText(10, y_pos, f"Range: {self.max_range:.0f}m"); y_pos += 15
        p.drawText(10, y_pos, f"Objects: {self.num_objects}"); y_pos += 15
        p.drawText(10, y_pos, f"Cycle: {self.cycle_count}"); y_pos += 15
        if self.hr_uptime_s is not None:
            p.drawText(10, y_pos, f"HR: {self.hr_uptime_s:.2f}s"); y_pos += 15

        # Legend
        lx = w - 160
        p.setFont(QFont(self._mono, 9))
        p.setPen(QPen(QColor(100, 100, 255), 1)); p.drawText(lx, 20, "● Stationary")
        p.setPen(QPen(QColor(0, 255, 80), 1)); p.drawText(lx, 35, "● Approaching")
        p.setPen(QPen(QColor(255, 80, 80), 1)); p.drawText(lx, 50, "● Receding")

        p.end()


# --- Data Bridge ---

class DataBridge(QObject):
    frame_received = pyqtSignal(list)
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
        self.msg_counts = defaultdict(int)
        self.frame_rate = 0.0
        self.frame_times = deque(maxlen=50)
        self.bytes_received = 0
        self.checksum_errors = 0

        self._mono = mono_font_family()
        self._setup_ui()
        self._start_reader()

    # --- UI Setup ---

    def _setup_ui(self):
        self.setWindowTitle("UMRR-0A Type 29 Radar — Live View")
        self.setMinimumSize(1200, 750)
        self.resize(1400, 850)

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)
        main_layout.setContentsMargins(4, 4, 4, 4)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        main_layout.addWidget(splitter)

        # Left: Radar view
        self.radar_view = RadarView()
        splitter.addWidget(self.radar_view)

        # Right: scrollable info panels
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFrameShape(QFrame.Shape.NoFrame)

        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(2, 2, 2, 2)
        right_layout.setSpacing(4)

        # ── Connection ──
        conn_group = QGroupBox("Connection")
        conn_grid = QGridLayout(conn_group)
        conn_grid.setSpacing(3)
        self.lbl_port = make_kv_row(conn_grid, 0, 0, "Port", self._mono)
        self.lbl_baud = make_kv_row(conn_grid, 0, 2, "Baud", self._mono)
        self.lbl_protocol = make_kv_row(conn_grid, 1, 0, "Protocol", self._mono)
        self.lbl_conn_status = make_kv_row(conn_grid, 1, 2, "Status", self._mono)
        self.lbl_port.setText(self.port)
        self.lbl_baud.setText(str(self.baudrate))
        self.lbl_protocol.setText("Legacy RS485")
        self.lbl_conn_status.setText("Connecting...")
        self.lbl_conn_status.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: orange; font-weight: bold;")
        right_layout.addWidget(conn_group)

        # ── Sensor Identification ──
        id_group = QGroupBox("Sensor Identification")
        id_grid = QGridLayout(id_group)
        id_grid.setSpacing(2)
        self.lbl_sensor_type = make_kv_row(id_grid, 0, 0, "Type", self._mono)
        self.lbl_sensor_freq = make_kv_row(id_grid, 0, 2, "Frequency", self._mono)
        self.lbl_dsp_sw_ver = make_kv_row(id_grid, 1, 0, "DSP SW Version", self._mono)
        self.lbl_dsp_id = make_kv_row(id_grid, 1, 2, "DSP ID", self._mono)
        self.lbl_board_serial = make_kv_row(id_grid, 2, 0, "Board Serial", self._mono)
        self.lbl_dsp_status = make_kv_row(id_grid, 2, 2, "DSP Status", self._mono)
        # Set known static info
        self.lbl_sensor_type.setText("UMRR-0A Type 29")
        self.lbl_sensor_freq.setText("24 GHz FMCW")
        self.lbl_dsp_sw_ver.setText("—")
        self.lbl_dsp_id.setText("—")
        self.lbl_board_serial.setText("—")
        self.lbl_dsp_status.setText("—")
        right_layout.addWidget(id_group)

        # ── Sensor Status ──
        sensor_group = QGroupBox("Sensor Status (0x500)")
        sensor_grid = QGridLayout(sensor_group)
        sensor_grid.setSpacing(2)
        self.sensor_labels = {}
        fields = [
            ("Uptime", "uptime"), ("Status", "status"),
            ("Network ID", "network_id"), ("Interface Mode", "interface"),
            ("Diagnose Raw", "diagnose_raw"),
        ]
        for i, (label, key) in enumerate(fields):
            row, col = divmod(i, 2)
            self.sensor_labels[key] = make_kv_row(sensor_grid, row, col * 2, label, self._mono)

        # Diagnostic flags get their own row with colored indicators
        diag_row = (len(fields) + 1) // 2
        self.sensor_labels["blind"] = make_kv_row(sensor_grid, diag_row, 0, "Blind", self._mono)
        self.sensor_labels["error"] = make_kv_row(sensor_grid, diag_row, 2, "Error", self._mono)
        self.sensor_labels["interference"] = make_kv_row(sensor_grid, diag_row + 1, 0, "Interference", self._mono)
        self.sensor_labels["rain"] = make_kv_row(sensor_grid, diag_row + 1, 2, "Rain", self._mono)
        right_layout.addWidget(sensor_group)

        # ── Object Control / Cycle Info (0x501) ──
        cycle_group = QGroupBox("Object Control / Cycle (0x501)")
        cycle_grid = QGridLayout(cycle_group)
        cycle_grid.setSpacing(2)
        self.cycle_labels = {}
        cycle_fields = [
            ("Cycle Count", "cycle"), ("Cycle Duration", "duration"),
            ("Num Objects", "objects"), ("Msgs/Object", "msgs"),
            ("Data Format", "data_format"), ("Format Name", "format_name"),
        ]
        for i, (label, key) in enumerate(cycle_fields):
            row, col = divmod(i, 2)
            self.cycle_labels[key] = make_kv_row(cycle_grid, row, col * 2, label, self._mono)
        right_layout.addWidget(cycle_group)

        # ── High-Resolution Timer (0x2FF) ──
        timing_group = QGroupBox("High-Res Timer (0x2FF) — 125 kHz clock")
        timing_grid = QGridLayout(timing_group)
        timing_grid.setSpacing(2)
        self.timing_labels = {}
        self.timing_labels["hr_ticks"] = make_kv_row(timing_grid, 0, 0, "Ticks", self._mono)
        self.timing_labels["hr_uptime"] = make_kv_row(timing_grid, 0, 2, "Uptime (HR)", self._mono)
        self.timing_labels["hr_sub"] = make_kv_row(timing_grid, 1, 0, "Sub-field", self._mono)
        right_layout.addWidget(timing_group)

        # ── Uptime Split (0x785) ──
        env_group = QGroupBox("Uptime Split (0x785)")
        env_grid = QGridLayout(env_group)
        env_grid.setSpacing(2)
        self.env_labels = {}
        self.env_labels["seconds"] = make_kv_row(env_grid, 0, 0, "Seconds", self._mono)
        self.env_labels["ms_part"] = make_kv_row(env_grid, 0, 2, "Milliseconds", self._mono)
        self.env_labels["total_ms"] = make_kv_row(env_grid, 1, 0, "Total (ms)", self._mono)
        right_layout.addWidget(env_group)

        # ── Measurement Parameters (0x782) ──
        meas_group = QGroupBox("Trigger Parameters (0x782)")
        meas_grid = QGridLayout(meas_group)
        meas_grid.setSpacing(2)
        self.meas_labels = {}
        self.meas_labels["param_a"] = make_kv_row(meas_grid, 0, 0, "Param A", self._mono)
        self.meas_labels["param_b"] = make_kv_row(meas_grid, 0, 2, "Param B", self._mono)
        self.meas_labels["param_c"] = make_kv_row(meas_grid, 1, 0, "Param C", self._mono)
        self.meas_labels["param_d"] = make_kv_row(meas_grid, 1, 2, "Param D", self._mono)
        self.meas_labels["raw"] = make_kv_row(meas_grid, 2, 0, "Raw", self._mono)
        meas_grid.setColumnStretch(1, 1)
        meas_grid.setColumnStretch(3, 1)
        right_layout.addWidget(meas_group)

        # ── Trigger Data (0x783) ──
        trig_group = QGroupBox("Trigger Data (0x783)")
        trig_grid = QGridLayout(trig_group)
        trig_grid.setSpacing(2)
        self.trig_labels = {}
        self.trig_labels["sub_6"] = make_kv_row(trig_grid, 0, 0, "Sub 6-byte", self._mono)
        self.trig_labels["sub_2"] = make_kv_row(trig_grid, 1, 0, "Sub 2-byte", self._mono)
        self.trig_labels["sub_5"] = make_kv_row(trig_grid, 2, 0, "Sub 5-byte", self._mono)
        right_layout.addWidget(trig_group)

        # ── Detected Objects Table ──
        obj_group = QGroupBox("Detected Objects")
        obj_layout = QVBoxLayout(obj_group)
        self.obj_table = QTableWidget()
        self.obj_table.setColumnCount(9)
        self.obj_table.setHorizontalHeaderLabels([
            "ID", "Idx", "X (m)", "Y (m)", "Speed (m/s)", "Speed (km/h)",
            "Heading (°)", "Length (m)", "Class",
        ])
        self.obj_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.obj_table.setStyleSheet(f"font-family: {self._mono}; font-size: 11px;")
        self.obj_table.verticalHeader().setVisible(False)
        self.obj_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        obj_layout.addWidget(self.obj_table)
        right_layout.addWidget(obj_group)

        # ── Protocol Statistics ──
        stats_group = QGroupBox("Protocol Statistics")
        stats_grid = QGridLayout(stats_group)
        stats_grid.setSpacing(2)
        self.proto_labels = {}
        proto_fields = [
            ("Frame Rate", "fps"), ("Total Frames", "frames"),
            ("Bytes Received", "bytes"), ("Checksum Errors", "crc_errors"),
        ]
        for i, (label, key) in enumerate(proto_fields):
            row, col = divmod(i, 2)
            self.proto_labels[key] = make_kv_row(stats_grid, row, col * 2, label, self._mono)

        # Message counts table
        self.msg_count_table = QTableWidget()
        self.msg_count_table.setColumnCount(2)
        self.msg_count_table.setHorizontalHeaderLabels(["Message Type", "Count"])
        self.msg_count_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.msg_count_table.setStyleSheet(f"font-family: {self._mono}; font-size: 10px;")
        self.msg_count_table.verticalHeader().setVisible(False)
        self.msg_count_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.msg_count_table.setMaximumHeight(120)
        stats_grid.addWidget(self.msg_count_table, 2, 0, 1, 4)
        right_layout.addWidget(stats_group)

        right_layout.addStretch()
        scroll.setWidget(right_panel)
        splitter.addWidget(scroll)
        splitter.setSizes([650, 450])

        self.statusBar().showMessage("Starting...")

    # --- Serial Reader ---

    def _start_reader(self):
        self.running = True
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

    def _reader_loop(self):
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

    # --- Frame Handler ---

    def _on_frame_received(self, parsed_msgs):
        now = time.time()
        self.frame_count += 1
        self.frame_times.append(now)

        if len(self.frame_times) > 1:
            dt = self.frame_times[-1] - self.frame_times[0]
            if dt > 0:
                self.frame_rate = (len(self.frame_times) - 1) / dt

        objects = []

        for msg_type, can_id, parsed in parsed_msgs:
            self.msg_counts[msg_type] += 1

            if msg_type == "SENSOR_CONTROL":
                self._update_sensor_status(parsed)
            elif msg_type == "OBJECT_CONTROL":
                self._update_cycle_info(parsed)
            elif msg_type == "OBJECT_DATA":
                objects.append(parsed)
            elif msg_type == "TIMING_INFO":
                self._update_timing(parsed)
            elif msg_type == "TRIGGER_PARAMS":
                self._update_trigger_params(parsed)
            elif msg_type == "SIGNAL_INFO":
                self._update_signal_info(parsed)
            elif msg_type == "STATISTICS":
                self._update_trigger_rd(parsed)
            elif msg_type == "BOOT_LOADER_STATUS":
                self._update_boot_loader(parsed)

        # Radar view
        if objects or self.frame_count % 5 == 0:
            self.radar_view.update_objects(objects)

        self._update_object_table(objects)

        # Protocol stats (throttled)
        if self.frame_count % 20 == 0:
            self._update_proto_stats()

    # --- Section Updaters ---

    def _update_sensor_status(self, p):
        uptime_s = p.get('time_since_start_s', 0)
        mins, secs = divmod(uptime_s, 60)
        hours, mins = divmod(mins, 60)
        if hours > 0:
            self.sensor_labels["uptime"].setText(f"{int(hours)}h {int(mins)}m {secs:.0f}s ({p.get('time_since_start_ms', 0)} ms)")
        else:
            self.sensor_labels["uptime"].setText(f"{int(mins)}m {secs:.1f}s ({p.get('time_since_start_ms', 0)} ms)")

        status = p.get('sensor_status', 0)
        status_text = "0x00 (Normal)" if status == 0 else f"0x{status:02X}"
        self.sensor_labels["status"].setText(status_text)
        self.sensor_labels["network_id"].setText(str(p.get('network_id', '—')))
        self.sensor_labels["interface"].setText(str(p.get('interface_mode', '—')))
        self.sensor_labels["diagnose_raw"].setText(p.get('diagnose_raw', '—'))
        self.radar_view.sensor_time_s = uptime_s

        for diag_key, label_key in [
            ('diag_blind', 'blind'), ('diag_error', 'error'),
            ('diag_interference', 'interference'), ('diag_rain', 'rain'),
        ]:
            val = p.get(diag_key, False)
            label = self.sensor_labels[label_key]
            if val:
                label.setText("YES")
                label.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: red; font-weight: bold;")
            else:
                label.setText("No")
                label.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: #40c040;")

    def _update_cycle_info(self, p):
        self.cycle_labels["cycle"].setText(str(p.get('cycle_count', '—')))
        self.cycle_labels["duration"].setText(f"{p.get('cycle_duration_ms', '—')} ms")
        self.cycle_labels["objects"].setText(str(p.get('num_objects', '—')))
        self.cycle_labels["msgs"].setText(str(p.get('num_messages_per_object', '—')))
        self.cycle_labels["data_format"].setText(str(p.get('object_data_format', '—')))
        self.cycle_labels["format_name"].setText(p.get('object_data_format_name', '—'))
        self.radar_view.cycle_count = p.get('cycle_count', 0)
        self.radar_view.num_objects = p.get('num_objects', 0)

    def _update_timing(self, p):
        ticks = p.get('hr_timer_ticks', 0)
        self.timing_labels["hr_ticks"].setText(f"{ticks:,}")
        self.timing_labels["hr_uptime"].setText(f"{p.get('hr_timer_uptime_s', 0):.4f} s")
        self.timing_labels["hr_sub"].setText(f"0x{p.get('sub_field', 0):04X}")

    def _update_trigger_params(self, p):
        self.meas_labels["param_a"].setText(str(p.get('param_a', '—')))
        self.meas_labels["param_b"].setText(str(p.get('param_b', '—')))
        self.meas_labels["param_c"].setText(str(p.get('param_c', '—')))
        self.meas_labels["param_d"].setText(str(p.get('param_d', '—')))
        raw = p.get('raw', '')
        self.meas_labels["raw"].setText(' '.join(raw[i:i+2] for i in range(0, len(raw), 2)))

    def _update_signal_info(self, p):
        self.env_labels["seconds"].setText(f"{p.get('uptime_seconds', '—'):,}")
        self.env_labels["ms_part"].setText(str(p.get('uptime_ms_part', '—')))
        self.env_labels["total_ms"].setText(f"{p.get('uptime_total_ms', 0):,}")

    def _update_trigger_rd(self, p):
        sub_len = p.get('sub_length', 0)
        raw = p.get('raw', '')
        hex_spaced = ' '.join(raw[i:i+2] for i in range(0, len(raw), 2))
        if sub_len == 6:
            self.trig_labels["sub_6"].setText(hex_spaced)
        elif sub_len == 2:
            self.trig_labels["sub_2"].setText(hex_spaced)
        elif sub_len == 5:
            self.trig_labels["sub_5"].setText(hex_spaced)

    def _update_boot_loader(self, p):
        self.lbl_dsp_status.setText(p.get('dsp_status_name', '—'))
        self.lbl_dsp_id.setText(str(p.get('dsp_id', '—')))
        self.lbl_dsp_sw_ver.setText(str(p.get('dsp_sw_version', '—')))
        self.lbl_board_serial.setText(p.get('dsp_board_serial', '—'))

    def _update_object_table(self, objects):
        self.obj_table.setRowCount(len(objects))
        for i, obj in enumerate(objects):
            items = [
                str(obj.get('object_id', '')),
                str(obj.get('object_index', '')),
                f"{obj.get('x_point_m', 0):+.2f}",
                f"{obj.get('y_point_m', 0):+.2f}",
                f"{obj.get('speed_abs_ms', 0):+.1f}",
                f"{obj.get('speed_abs_kmh', 0):+.1f}",
                f"{obj.get('heading_deg', 0):+.1f}",
                f"{obj.get('object_length_m', 0):.1f}",
                obj.get('vehicle_class', ''),
            ]
            for j, text in enumerate(items):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.obj_table.setItem(i, j, item)

    def _update_proto_stats(self):
        self.proto_labels["fps"].setText(f"{self.frame_rate:.1f} Hz")
        self.proto_labels["frames"].setText(f"{self.frame_count:,}")
        if self.reader:
            self.proto_labels["bytes"].setText(f"{self.reader.stats.get('bytes_received', 0):,}")
            errs = self.reader.stats.get('checksum_errors', 0)
            self.proto_labels["crc_errors"].setText(str(errs))
            if errs > 0:
                self.proto_labels["crc_errors"].setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: red;")

        # Message counts table
        sorted_counts = sorted(self.msg_counts.items(), key=lambda x: -x[1])
        self.msg_count_table.setRowCount(len(sorted_counts))
        for i, (msg_type, count) in enumerate(sorted_counts):
            self.msg_count_table.setItem(i, 0, QTableWidgetItem(msg_type))
            self.msg_count_table.setItem(i, 1, QTableWidgetItem(f"{count:,}"))

        # Status bar summary
        self.statusBar().showMessage(
            f"Connected | {self.frame_rate:.1f} Hz | "
            f"Frames: {self.frame_count:,} | "
            f"Objects: {self.radar_view.num_objects}"
        )

    # --- Connection Status ---

    def _on_connection_status(self, status):
        if status == "Connected":
            self.lbl_conn_status.setText("Connected")
            self.lbl_conn_status.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: #40c040; font-weight: bold;")
            self.statusBar().showMessage(f"Connected to {self.port} at {self.baudrate} baud")
        else:
            self.lbl_conn_status.setText(status)
            self.lbl_conn_status.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: orange; font-weight: bold;")

    def _on_error(self, msg):
        self.lbl_conn_status.setText(f"Error")
        self.lbl_conn_status.setStyleSheet(f"font-family: {self._mono}; font-size: 11px; color: red; font-weight: bold;")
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

    mono = mono_font_family()
    app.setStyleSheet(f"""
        QMainWindow, QWidget {{
            background-color: #1a1a2e;
            color: #e0e0e0;
            font-family: {mono};
        }}
        QGroupBox {{
            border: 1px solid #333355;
            border-radius: 4px;
            margin-top: 8px;
            padding-top: 8px;
            font-weight: bold;
            color: #80a0ff;
        }}
        QGroupBox::title {{
            subcontrol-origin: margin;
            left: 8px;
            padding: 0 4px;
        }}
        QLabel {{
            color: #c0c0d0;
        }}
        QTableWidget {{
            background-color: #0f0f1e;
            gridline-color: #2a2a45;
            color: #d0d0e0;
            border: 1px solid #333355;
        }}
        QTableWidget::item {{
            padding: 2px;
        }}
        QHeaderView::section {{
            background-color: #1a1a35;
            color: #8080cc;
            border: 1px solid #2a2a45;
            padding: 3px;
            font-weight: bold;
        }}
        QStatusBar {{
            background-color: #0f0f1e;
            color: #80a0ff;
            border-top: 1px solid #333355;
        }}
        QSplitter::handle {{
            background-color: #333355;
            width: 3px;
        }}
        QScrollArea {{
            border: none;
        }}
        QScrollBar:vertical {{
            background: #1a1a2e;
            width: 10px;
            border: none;
        }}
        QScrollBar::handle:vertical {{
            background: #333355;
            border-radius: 4px;
            min-height: 20px;
        }}
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
            height: 0px;
        }}
    """)

    window = RadarMainWindow(args.port, args.baud)
    window.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()

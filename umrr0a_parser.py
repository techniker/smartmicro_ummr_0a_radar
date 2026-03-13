#!/usr/bin/env python3
"""
UMRR-0A Type 29 Radar Sensor - RS485 Data Parser

Protocol summary (from UMRR-0A documentation):
- RS485 at 230400 baud (default)
- Two possible frame formats:
  1. Legacy: Start=0xCA,0xCB,0xCC,0xCD | Payload | XOR Checksum | End=0xEA,0xEB,0xEC,0xED
  2. smartmicro transport protocol: Start=0x7E | Header | Payload | CRC16

Each payload contains CAN messages:
  - 2 bytes: CAN message ID (UINT16, big-endian)
  - 1 byte:  CAN message length
  - N bytes: CAN data payload

Known CAN message IDs:
  0x320 - Boot Loader Status
  0x500 - Sensor Control (status, timestamp)
  0x501 - Object Control (header for object list)
  0x502..0x541 - Object Data (up to 64 objects)
  0x700 - UAT Response
  0x780..0x786 - Statistics and Trigger module
"""

import serial
import struct
import time
import sys
import argparse
from collections import defaultdict


# --- Frame detection constants ---
LEGACY_START = bytes([0xCA, 0xCB, 0xCC, 0xCD])
LEGACY_END = bytes([0xEA, 0xEB, 0xEC, 0xED])
STP_START = 0x7E  # smartmicro transport protocol


def xor_checksum(data):
    """Calculate XOR checksum over data bytes."""
    result = 0
    for b in data:
        result ^= b
    return result


def crc16_ccitt(data, init=0xFFFF):
    """CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF."""
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ 0x1021
            else:
                crc = crc << 1
            crc &= 0xFFFF
    return crc


# --- CAN Message Parsers ---

def parse_sensor_control(data):
    """Parse sensor_control message (CAN ID 0x500).

    UMRR-0A layout (differs from UMRR-11):
      bytes 0-3: time since sensor start in ms (big-endian u32)
      byte 4: sensor_status
      byte 5: interface_mode (lower 4) + network_id (upper 4)
      byte 6: diagnose
      byte 7: spare
    """
    if len(data) < 8:
        return {"error": f"too short ({len(data)} bytes)"}

    # Time since sensor start in ms (u32, big-endian) at bytes 0-3
    time_ms = struct.unpack_from('>I', data, 0)[0]
    sensor_status = data[4]
    interface_mode = data[5] & 0x0F
    network_id = (data[5] >> 4) & 0x0F
    diagnose = data[6]

    # Decode diagnostic bits
    diag_blind = bool(diagnose & 0x10)
    diag_error = bool(diagnose & 0x20)
    diag_interference = bool(diagnose & 0x40)
    diag_rain = bool(diagnose & 0x80)

    return {
        "sensor_status": sensor_status,
        "interface_mode": interface_mode,
        "network_id": network_id,
        "diagnose_raw": f"0x{diagnose:02X}",
        "diag_blind": diag_blind,
        "diag_error": diag_error,
        "diag_interference": diag_interference,
        "diag_rain": diag_rain,
        "time_since_start_ms": time_ms,
        "time_since_start_s": round(time_ms / 1000.0, 3),
    }


def parse_object_control(data):
    """Parse object_control message (CAN ID 0x501).

    UMRR-0A layout (differs from UMRR-11):
      bytes 0-3: cycle_count (big-endian u32)
      byte 4: num_objects
      byte 5: cycle_duration_ms
      byte 6: num_messages_per_object
      byte 7: obj_data_format / spare
    """
    if len(data) < 8:
        return {"error": f"too short ({len(data)} bytes)"}

    cycle_count = struct.unpack_from('>I', data, 0)[0]
    nof_objects = data[4]
    cycle_duration_ms = data[5]
    nof_messages = data[6]
    obj_data_format = data[7]

    format_names = {
        0: "default",
        7: "x,y-point, speed, heading",
    }

    return {
        "num_objects": nof_objects,
        "num_messages_per_object": nof_messages,
        "cycle_duration_ms": cycle_duration_ms,
        "object_data_format": obj_data_format,
        "object_data_format_name": format_names.get(obj_data_format, f"unknown({obj_data_format})"),
        "cycle_count": cycle_count,
    }


def parse_object_data_xy_speed_heading(data, obj_index):
    """Parse object_data message format 7: x,y-point, speed, heading (CAN ID 0x502+)."""
    if len(data) < 8:
        return {"error": f"too short ({len(data)} bytes)"}

    # Unpack 8 bytes as bits
    # Format: Intel (little-endian) bit layout
    raw = int.from_bytes(data[:8], byteorder='little')

    mode_signal = raw & 0x1
    x_point_raw = (raw >> 1) & 0x1FFF     # 13 bits
    y_point_raw = (raw >> 14) & 0x1FFF    # 13 bits
    speed_raw = (raw >> 27) & 0x7FF       # 11 bits
    heading_raw = (raw >> 38) & 0x7FF     # 11 bits
    obj_length_raw = (raw >> 49) & 0x7F   # 7 bits
    obj_id = (raw >> 56) & 0xFF           # 8 bits

    # Apply offsets and resolutions
    x_point = (x_point_raw - 4096) * 0.128   # meters
    y_point = (y_point_raw - 4096) * 0.128   # meters
    speed_abs = (speed_raw - 1024) * 0.1     # m/s
    heading = (heading_raw - 1024) * 0.177   # degrees
    obj_length = obj_length_raw * 0.2        # meters

    # Vehicle class from length
    if obj_length <= 1.0:
        vehicle_class = "pedestrian"
    elif obj_length <= 1.6:
        vehicle_class = "bicycle"
    elif obj_length <= 2.6:
        vehicle_class = "motorcycle"
    elif obj_length <= 5.4:
        vehicle_class = "passenger car"
    elif obj_length <= 8.8:
        vehicle_class = "delivery/pickup"
    elif obj_length <= 13.8:
        vehicle_class = "short truck"
    else:
        vehicle_class = "long truck"

    return {
        "object_index": obj_index,
        "object_id": obj_id,
        "mode_signal": mode_signal,
        "x_point_m": round(x_point, 3),
        "y_point_m": round(y_point, 3),
        "speed_abs_ms": round(speed_abs, 1),
        "speed_abs_kmh": round(speed_abs * 3.6, 1),
        "heading_deg": round(heading, 1),
        "object_length_m": round(obj_length, 1),
        "vehicle_class": vehicle_class,
    }


def parse_boot_loader_status(data):
    """Parse boot loader status message (CAN ID 0x320)."""
    if len(data) < 8:
        return {"error": f"too short ({len(data)} bytes)"}

    dsp_status = data[0]
    dsp_id = data[1] & 0x0F
    dsp_sw_version = data[2]
    dsp_cycle = data[3]
    dsp_board_serial = struct.unpack_from('>H', data, 4)[0]
    can_msg_counter = struct.unpack_from('>H', data, 6)[0]

    status_names = {
        0: "normal mode",
        1: "ready for flash data",
        2: "received end of load block",
        3: "flash successful",
        4: "break of load sequence",
        5: "error changing sensor ID",
        6: "application password error",
        16: "memory test error",
    }

    return {
        "dsp_status": dsp_status,
        "dsp_status_name": status_names.get(dsp_status, f"unknown({dsp_status})"),
        "dsp_id": dsp_id,
        "dsp_sw_version": dsp_sw_version,
        "dsp_cycle": dsp_cycle,
        "dsp_board_serial": f"0x{dsp_board_serial:04X}",
        "can_msg_counter": can_msg_counter,
    }


def parse_uat_response(data):
    """Parse UAT response message (CAN ID 0x700)."""
    if len(data) < 8:
        return {"error": f"too short ({len(data)} bytes)"}

    # UDT index in first 2 bytes (big-endian based on doc)
    udt_index = struct.unpack_from('>H', data, 0)[0]
    return {
        "udt_index": udt_index,
        "raw": data.hex(),
    }


def parse_timing_info(data):
    """Parse UMRR-0A high-resolution timing message (CAN ID 0x2FF).

    Observed layout (verified against 0x500 uptime):
      bytes 0-1: header/padding (constant 0x0000)
      bytes 2-5: high-resolution hardware timer (big-endian u32, 125 kHz clock)
      bytes 6-7: sub-field / flags (u16 big-endian)

    The 125 kHz timer gives ~8 µs resolution.
    Timer_value / 125000 = uptime in seconds (matches 0x500).
    """
    if len(data) < 8:
        return {"raw": data.hex()}

    hr_timer = struct.unpack_from('>I', data, 2)[0]
    sub_field = struct.unpack_from('>H', data, 6)[0]
    uptime_s = hr_timer / 125000.0
    return {
        "hr_timer_ticks": hr_timer,
        "hr_timer_uptime_s": round(uptime_s, 4),
        "sub_field": sub_field,
        "raw": data.hex(),
    }


def parse_trigger_active_params(data):
    """Parse trigger_rd_active_parameter (CAN ID 0x782).

    8 bytes containing measurement zone / range-speed window parameters.
      bytes 0-1: parameter A (big-endian u16) — likely min range related
      bytes 2-3: parameter B (big-endian u16) — likely max range (x0.01m)
      bytes 4-5: parameter C (big-endian u16) — likely min speed related
      bytes 6-7: parameter D (big-endian u16) — likely max speed related
    """
    if len(data) < 8:
        return {"raw": data.hex()}

    param_a = struct.unpack_from('>H', data, 0)[0]
    param_b = struct.unpack_from('>H', data, 2)[0]
    param_c = struct.unpack_from('>H', data, 4)[0]
    param_d = struct.unpack_from('>H', data, 6)[0]
    return {
        "param_a": param_a,
        "param_b": param_b,
        "range_max_raw": param_b,
        "param_c": param_c,
        "param_d": param_d,
        "raw": data.hex(),
    }


def parse_trigger_rd(data, sub_length):
    """Parse trigger_rd sub-messages (CAN ID 0x783, variable length)."""
    return {
        "sub_length": sub_length,
        "raw": data.hex(),
        "bytes": [f"0x{b:02X}" for b in data],
    }


def parse_signal_info(data):
    """Parse signal_info / uptime split (CAN ID 0x785).

    7 bytes (verified against 0x500 uptime):
      bytes 0-1: uptime milliseconds within current second (big-endian u16, 0-999)
      bytes 2-3: spare (constant 0x0000)
      bytes 4-5: uptime whole seconds (big-endian u16)
      byte 6: spare (constant 0x00)

    Uptime_ms = bytes[4:6] * 1000 + bytes[0:2]
    This matches 0x500 time_since_start_ms exactly.
    """
    if len(data) < 7:
        return {"raw": data.hex()}

    ms_part = struct.unpack_from('>H', data, 0)[0]
    seconds_part = struct.unpack_from('>H', data, 4)[0]
    uptime_ms = seconds_part * 1000 + ms_part
    return {
        "uptime_seconds": seconds_part,
        "uptime_ms_part": ms_part,
        "uptime_total_ms": uptime_ms,
        "raw": data.hex(),
    }


def parse_statistics_info(data, can_id):
    """Parse statistics messages (CAN IDs 0x780-0x786) by sub-type."""
    if can_id == 0x782:
        return parse_trigger_active_params(data)
    elif can_id == 0x783:
        return parse_trigger_rd(data, len(data))
    elif can_id == 0x785:
        return parse_signal_info(data)
    return {
        "can_id": f"0x{can_id:03X}",
        "raw": data.hex(),
        "length": len(data),
    }


# --- CAN Message Dispatcher ---

def parse_can_message(can_id, data):
    """Dispatch CAN message to appropriate parser."""
    if can_id == 0x2FF:
        return ("TIMING_INFO", parse_timing_info(data))
    elif can_id == 0x320:
        return ("BOOT_LOADER_STATUS", parse_boot_loader_status(data))
    elif can_id == 0x500:
        return ("SENSOR_CONTROL", parse_sensor_control(data))
    elif can_id == 0x501:
        return ("OBJECT_CONTROL", parse_object_control(data))
    elif 0x502 <= can_id <= 0x57F:
        obj_index = can_id - 0x502
        return ("OBJECT_DATA", parse_object_data_xy_speed_heading(data, obj_index))
    elif can_id == 0x700:
        return ("UAT_RESPONSE", parse_uat_response(data))
    elif can_id == 0x782:
        return ("TRIGGER_PARAMS", parse_trigger_active_params(data))
    elif can_id == 0x785:
        return ("SIGNAL_INFO", parse_signal_info(data))
    elif 0x780 <= can_id <= 0x786:
        return ("STATISTICS", parse_statistics_info(data, can_id))
    else:
        return ("UNKNOWN", {"can_id": f"0x{can_id:03X}", "raw": data.hex()})


# --- Frame Parsers ---

def extract_can_messages_from_payload(payload):
    """Extract CAN messages from RS485 payload data.

    Each CAN message block:
      - 2 bytes: CAN ID (big-endian UINT16)
      - 1 byte:  length
      - N bytes: data
    """
    messages = []
    offset = 0
    while offset + 3 <= len(payload):
        can_id = struct.unpack_from('>H', payload, offset)[0]
        length = payload[offset + 2]
        offset += 3
        if offset + length > len(payload):
            break
        data = payload[offset:offset + length]
        offset += length
        messages.append((can_id, data))
    return messages


def parse_legacy_frame(payload):
    """Parse a legacy frame (between start/end sequences).
    The last byte before end sequence is XOR checksum.
    """
    if len(payload) < 1:
        return []

    # Last byte is checksum
    data = payload[:-1]
    checksum = payload[-1]

    computed = xor_checksum(data)
    if computed != checksum:
        print(f"  [WARN] XOR checksum mismatch: computed=0x{computed:02X}, received=0x{checksum:02X}")

    return extract_can_messages_from_payload(data)


def parse_stp_frame(frame_bytes):
    """Parse smartmicro transport protocol frame.

    Header (minimum 8 bytes):
      Byte 0: start pattern 0x7E (already consumed)
      Byte 1: protocol version
      Byte 2: header length
      Byte 3-4: payload length (big-endian)
      Byte 5: application protocol type
      ... optional header fields ...
      Last 2 bytes of header: CRC16

    Body:
      Payload data
      CRC16 (2 bytes, unless skip_payload_crc flag)
    """
    if len(frame_bytes) < 8:
        return [], "header too short"

    protocol_version = frame_bytes[0]
    header_length = frame_bytes[1]
    payload_length = struct.unpack_from('>H', frame_bytes, 2)[0]
    app_protocol_type = frame_bytes[4]

    apt_names = {
        1: "CAN-based v1 (byte stuffing)",
        2: "ATXMega/SDLC CoPro",
        3: "STG",
        4: "CAN-based v2 (no byte stuffing)",
        5: "Debug data",
        6: "Log message",
        7: "ALIVE",
        8: "Port-based",
        9: "Interview",
    }

    # Parse flags if header is large enough
    flags = 0
    skip_payload_crc = False
    if header_length >= 12:
        flags = struct.unpack_from('>I', frame_bytes, 6)[0]
        skip_payload_crc = bool(flags & 0x04)

    # Verify header CRC (last 2 bytes of header)
    if header_length >= 8:
        header_data = frame_bytes[:header_length - 2]
        header_crc_received = struct.unpack_from('>H', frame_bytes, header_length - 2)[0]
        header_crc_computed = crc16_ccitt(header_data)
        if header_crc_received != header_crc_computed:
            return [], f"header CRC mismatch: computed=0x{header_crc_computed:04X}, received=0x{header_crc_received:04X}"

    # Extract payload
    payload_start = header_length
    payload_end = payload_start + payload_length

    if payload_end > len(frame_bytes):
        return [], f"payload extends beyond frame (need {payload_end}, have {len(frame_bytes)})"

    payload = frame_bytes[payload_start:payload_end]

    # Verify payload CRC
    if not skip_payload_crc and payload_length > 0:
        if payload_end + 2 <= len(frame_bytes):
            payload_crc_received = struct.unpack_from('>H', frame_bytes, payload_end)[0]
            payload_crc_computed = crc16_ccitt(payload)
            if payload_crc_received != payload_crc_computed:
                print(f"  [WARN] Payload CRC mismatch: computed=0x{payload_crc_computed:04X}, received=0x{payload_crc_received:04X}")

    info = {
        "protocol_version": protocol_version,
        "header_length": header_length,
        "payload_length": payload_length,
        "app_protocol_type": app_protocol_type,
        "app_protocol_name": apt_names.get(app_protocol_type, f"unknown({app_protocol_type})"),
        "flags": f"0x{flags:08X}",
    }

    # Extract CAN messages from payload
    if app_protocol_type in (1, 4):
        messages = extract_can_messages_from_payload(payload)
    else:
        messages = []
        if payload:
            print(f"  [INFO] Non-CAN payload ({apt_names.get(app_protocol_type, 'unknown')}): {payload.hex()}")

    return messages, info


# --- Main Reader ---

class RadarReader:
    def __init__(self, port, baudrate=230400, timeout=1.0):
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
        )
        self.buffer = bytearray()
        self.stats = defaultdict(int)
        self.last_sensor_control = None
        self.last_object_control = None

    def close(self):
        self.ser.close()

    def read_and_parse(self):
        """Read data from serial and try to find/parse frames."""
        # Read available data
        data = self.ser.read(4096)
        if not data:
            return []

        self.buffer.extend(data)
        self.stats['bytes_received'] += len(data)

        frames = []

        # Try to find frames in the buffer
        while True:
            frame = self._find_next_frame()
            if frame is None:
                break
            frames.append(frame)

        # Prevent buffer from growing unbounded
        if len(self.buffer) > 65536:
            self.buffer = self.buffer[-4096:]

        return frames

    def _find_next_frame(self):
        """Find the next complete frame in the buffer."""
        # Try legacy frame first (0xCA 0xCB 0xCC 0xCD ... 0xEA 0xEB 0xEC 0xED)
        legacy_start = self.buffer.find(LEGACY_START)

        if legacy_start >= 0:
            result = self._try_parse_legacy_frame(legacy_start)
            if result is not None:
                return result

        # Only try STP if no legacy frame found
        stp_start = self.buffer.find(bytes([STP_START]))
        if stp_start >= 0 and (legacy_start < 0 or stp_start < legacy_start):
            return self._try_parse_stp_frame(stp_start)

        return None

    def _try_parse_legacy_frame(self, start_pos):
        """Try to extract a legacy frame."""
        # Find end sequence after start
        search_from = start_pos + 4
        end_pos = self.buffer.find(LEGACY_END, search_from)
        if end_pos < 0:
            return None  # Incomplete frame

        # Extract payload between start and end sequences
        payload = self.buffer[start_pos + 4:end_pos]

        # Remove processed data from buffer
        self.buffer = self.buffer[end_pos + 4:]
        self.stats['legacy_frames'] += 1

        messages = parse_legacy_frame(payload)
        return ("legacy", messages, None)

    def _try_parse_stp_frame(self, start_pos):
        """Try to extract an STP frame."""
        # Need at least start byte + 7 more header bytes = 8 total
        if start_pos + 8 > len(self.buffer):
            return None  # Need more data

        # Read header fields (after start byte)
        frame_start = start_pos + 1  # skip 0x7E
        protocol_version = self.buffer[frame_start]
        header_length = self.buffer[frame_start + 1]
        payload_length = struct.unpack_from('>H', self.buffer, frame_start + 2)[0]

        # Check if we have the full frame
        # Total frame size: 1 (start) + header_length + payload_length + 2 (payload CRC, unless skipped)
        # For now assume payload CRC is present
        total_needed = 1 + header_length + payload_length + 2
        if start_pos + total_needed > len(self.buffer):
            # Maybe no payload CRC - try without
            total_no_crc = 1 + header_length + payload_length
            if start_pos + total_no_crc > len(self.buffer):
                return None  # Need more data

        frame_data = bytes(self.buffer[frame_start:start_pos + total_needed])

        # Remove processed data from buffer
        self.buffer = self.buffer[start_pos + total_needed:]
        self.stats['stp_frames'] += 1

        messages, info = parse_stp_frame(frame_data)
        return ("stp", messages, info)

    def print_frame(self, frame_result):
        """Pretty-print a parsed frame."""
        frame_type, messages, info = frame_result

        if info:
            print(f"\n{'='*70}")
            print(f"Frame type: {frame_type.upper()} | {info}")

        for can_id, data in messages:
            msg_type, parsed = parse_can_message(can_id, data)
            self.stats[f'msg_{msg_type}'] += 1

            if msg_type == "TIMING_INFO":
                print(f"  [{msg_type}] CAN 0x{can_id:03X} | hr_timer={parsed['hr_timer_ticks']} ({parsed['hr_timer_uptime_s']}s)")

            elif msg_type == "TRIGGER_PARAMS":
                print(f"  [{msg_type}] CAN 0x{can_id:03X} | A={parsed['param_a']} B={parsed['param_b']} C={parsed['param_c']} D={parsed['param_d']}")

            elif msg_type == "SIGNAL_INFO":
                print(f"  [{msg_type}] CAN 0x{can_id:03X} | uptime={parsed['uptime_seconds']}s +{parsed['uptime_ms_part']}ms (total {parsed['uptime_total_ms']}ms)")

            elif msg_type == "SENSOR_CONTROL":
                self.last_sensor_control = parsed
                print(f"\n  [{msg_type}] CAN 0x{can_id:03X}")
                print(f"    Time since start: {parsed['time_since_start_s']}s")
                print(f"    Network ID: {parsed['network_id']}, Interface mode: {parsed['interface_mode']}")
                print(f"    Status: 0x{parsed['sensor_status']:02X}")
                print(f"    Diagnostics: blind={parsed['diag_blind']}, error={parsed['diag_error']}, "
                      f"interference={parsed['diag_interference']}, rain={parsed['diag_rain']}")

            elif msg_type == "OBJECT_CONTROL":
                self.last_object_control = parsed
                print(f"\n  [{msg_type}] CAN 0x{can_id:03X}")
                print(f"    Objects: {parsed['num_objects']}, "
                      f"Messages/obj: {parsed['num_messages_per_object']}, "
                      f"Cycle: {parsed['cycle_count']}, "
                      f"Duration: {parsed['cycle_duration_ms']}ms")
                print(f"    Data format: {parsed['object_data_format_name']}")

            elif msg_type == "OBJECT_DATA":
                print(f"  [{msg_type}] CAN 0x{can_id:03X} | "
                      f"ID={parsed['object_id']:3d} | "
                      f"x={parsed['x_point_m']:+8.1f}m | "
                      f"y={parsed['y_point_m']:+8.1f}m | "
                      f"speed={parsed['speed_abs_kmh']:+6.1f}km/h | "
                      f"heading={parsed['heading_deg']:+7.1f}deg | "
                      f"len={parsed['object_length_m']:4.1f}m ({parsed['vehicle_class']})")

            elif msg_type == "BOOT_LOADER_STATUS":
                print(f"\n  [{msg_type}] CAN 0x{can_id:03X}")
                print(f"    Status: {parsed['dsp_status_name']}")
                print(f"    DSP ID: {parsed['dsp_id']}, SW Version: {parsed['dsp_sw_version']}")
                print(f"    Board Serial: {parsed['dsp_board_serial']}")

            elif msg_type == "UAT_RESPONSE":
                print(f"\n  [{msg_type}] CAN 0x{can_id:03X} | UDT index: {parsed['udt_index']} | {parsed['raw']}")

            elif msg_type == "STATISTICS":
                print(f"  [{msg_type}] CAN 0x{can_id:03X} | {parsed['raw']}")

            else:
                print(f"  [{msg_type}] CAN 0x{can_id:03X} | len={len(data)} | {data.hex()}")


def raw_dump(port, baudrate, duration):
    """Dump raw bytes from the serial port for debugging."""
    print(f"Raw dump from {port} at {baudrate} baud for {duration}s...")
    ser = serial.Serial(port, baudrate, timeout=0.5)
    start = time.time()
    total = 0
    while time.time() - start < duration:
        data = ser.read(1024)
        if data:
            total += len(data)
            # Print hex dump
            for i in range(0, len(data), 32):
                chunk = data[i:i+32]
                hex_str = ' '.join(f'{b:02X}' for b in chunk)
                ascii_str = ''.join(chr(b) if 32 <= b < 127 else '.' for b in chunk)
                print(f"  {hex_str}  |{ascii_str}|")
    ser.close()
    print(f"\nTotal: {total} bytes in {duration}s")


def try_baudrates(port):
    """Try different baud rates to find the one that produces valid frames."""
    baudrates = [230400, 115200, 460800, 921600, 57600, 56700, 500000, 9600]
    for baud in baudrates:
        print(f"\nTrying {baud} baud...")
        try:
            ser = serial.Serial(port, baud, timeout=1.0)
            time.sleep(0.1)
            data = ser.read(2048)
            ser.close()
            if data:
                # Check for known start patterns
                has_legacy = LEGACY_START in data
                has_stp = bytes([STP_START]) in data
                has_end = LEGACY_END in data
                print(f"  Got {len(data)} bytes")
                print(f"  Legacy start (CA CB CC CD): {has_legacy}")
                print(f"  Legacy end (EA EB EC ED):   {has_end}")
                print(f"  STP start (7E):             {has_stp}")
                # Show first 64 bytes
                hex_str = ' '.join(f'{b:02X}' for b in data[:64])
                print(f"  First bytes: {hex_str}")
                if has_legacy or has_stp:
                    print(f"  >>> Looks promising at {baud} baud!")
            else:
                print(f"  No data received")
        except Exception as e:
            print(f"  Error: {e}")


def main():
    parser = argparse.ArgumentParser(description='UMRR-0A Radar Sensor Parser')
    parser.add_argument('--port', default='/dev/tty.usbserial-6',
                        help='Serial port (default: /dev/tty.usbserial-6)')
    parser.add_argument('--baud', type=int, default=115200,
                        help='Baud rate (default: 115200)')
    parser.add_argument('--mode', choices=['parse', 'raw', 'scan'], default='parse',
                        help='Mode: parse (default), raw (hex dump), scan (try baud rates)')
    parser.add_argument('--duration', type=int, default=10,
                        help='Duration in seconds for raw/scan mode (default: 10)')
    args = parser.parse_args()

    if args.mode == 'scan':
        try_baudrates(args.port)
        return

    if args.mode == 'raw':
        raw_dump(args.port, args.baud, args.duration)
        return

    # Parse mode
    print(f"Connecting to UMRR-0A on {args.port} at {args.baud} baud...")
    reader = RadarReader(args.port, args.baud)
    print("Listening for radar data... (Ctrl+C to stop)\n")

    try:
        cycle = 0
        while True:
            frames = reader.read_and_parse()
            for frame in frames:
                reader.print_frame(frame)
                cycle += 1

            # Print periodic stats
            if cycle > 0 and cycle % 50 == 0:
                print(f"\n--- Stats after {cycle} frames: {dict(reader.stats)} ---")

    except KeyboardInterrupt:
        print(f"\n\nStopped. Final stats: {dict(reader.stats)}")
    finally:
        reader.close()


if __name__ == '__main__':
    main()

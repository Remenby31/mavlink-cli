"""Flight logs management for MAVLink drones."""
from __future__ import annotations
import os
import time
from pathlib import Path
from pymavlink import mavutil


class Logs:
    """Flight log operations."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav
        self.timeout = 30.0

    def _send_command_long(self, cmd: int, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0,
                           timeout: float = 10.0) -> tuple[bool, str]:
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            cmd, 0, p1, p2, p3, p4, p5, p6, p7
        )
        start = time.time()
        while time.time() - start < timeout:
            msg = self.mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
            if msg and msg.command == cmd:
                if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    return True, "ok"
                return False, f"error({msg.result})"
        return False, "timeout"

    # ========== LIST LOGS ==========

    def list(self) -> list[dict]:
        """List available logs on vehicle."""
        self.mav.mav.log_request_list_send(
            self.mav.target_system,
            self.mav.target_component,
            0, 0xFFFF  # All logs
        )

        logs = []
        start = time.time()
        last_recv = time.time()

        while time.time() - last_recv < 3:  # 3s timeout after last message
            msg = self.mav.recv_match(type='LOG_ENTRY', blocking=True, timeout=1)
            if msg:
                last_recv = time.time()
                logs.append({
                    'id': msg.id,
                    'num_logs': msg.num_logs,
                    'last_log_num': msg.last_log_num,
                    'time_utc': msg.time_utc,
                    'size': msg.size
                })

        return logs

    # ========== DOWNLOAD LOG ==========

    def download(self, log_id: int, output_path: str, progress_callback=None) -> tuple[bool, str]:
        """Download a specific log.

        log_id: Log ID to download
        output_path: Where to save the log
        progress_callback: Optional callback(bytes_received, total_bytes)
        """
        # Get log info first
        self.mav.mav.log_request_list_send(
            self.mav.target_system,
            self.mav.target_component,
            log_id, log_id
        )

        msg = self.mav.recv_match(type='LOG_ENTRY', blocking=True, timeout=5)
        if not msg or msg.id != log_id:
            return False, "log not found"

        total_size = msg.size

        # Request log data
        self.mav.mav.log_request_data_send(
            self.mav.target_system,
            self.mav.target_component,
            log_id,
            0,  # Offset
            0xFFFFFFFF  # Count (all)
        )

        # Receive data
        data = bytearray()
        expected_ofs = 0
        retries = 0
        max_retries = 5
        last_recv = time.time()

        while len(data) < total_size and time.time() - last_recv < 10:
            msg = self.mav.recv_match(type='LOG_DATA', blocking=True, timeout=1)
            if msg and msg.id == log_id:
                last_recv = time.time()

                # Handle out-of-order data
                if msg.ofs > len(data):
                    # Gap in data, request missing part
                    self.mav.mav.log_request_data_send(
                        self.mav.target_system,
                        self.mav.target_component,
                        log_id,
                        len(data),
                        msg.ofs - len(data)
                    )
                    continue

                # Append data
                if msg.ofs == len(data):
                    data.extend(msg.data[:msg.count])
                    if progress_callback:
                        progress_callback(len(data), total_size)

        # Check completeness
        if len(data) < total_size:
            return False, f"incomplete: {len(data)}/{total_size} bytes"

        # Save to file
        Path(output_path).write_bytes(data)
        return True, f"downloaded {len(data)} bytes"

    # ========== ERASE LOGS ==========

    def erase_all(self) -> tuple[bool, str]:
        """Erase all logs on vehicle."""
        self.mav.mav.log_erase_send(
            self.mav.target_system,
            self.mav.target_component
        )
        # Log erase doesn't have ACK, wait briefly
        time.sleep(2)
        return True, "ok"

    # ========== LOG STREAMING ==========

    def start_streaming(self) -> tuple[bool, str]:
        """Start log streaming (dataflash logging to GCS)."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_LOGGING_START,
            p1=0  # Target system (0 = GCS)
        )

    def stop_streaming(self) -> tuple[bool, str]:
        """Stop log streaming."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_LOGGING_STOP,
            p1=0
        )

    # ========== ARM LOGGING ==========

    def arm_logging_start(self) -> tuple[bool, str]:
        """Start arming log (detailed logging for debugging)."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_LOGGING_START,
            p2=1  # Arm logging mode
        )

    # ========== REPLAY ==========

    def get_replay_status(self) -> dict:
        """Get log replay status if replaying."""
        msg = self.mav.recv_match(type='LOG_REPLAY_STATUS', blocking=True, timeout=2)
        if not msg:
            return {}
        return {
            'id': msg.id,
            'offset': msg.ofs,
            'count': msg.count
        }

    # ========== ONBOARD LOGGING ==========

    def set_onboard_logging(self, enable: bool) -> tuple[bool, str]:
        """Enable/disable onboard logging."""
        from . import params as params_mod
        pm = params_mod.ParamManager(self.mav)
        return pm.set('LOG_BITMASK', 0xFFFFFFFF if enable else 0)

    def get_logging_info(self) -> dict:
        """Get current logging parameters."""
        from . import params as params_mod
        pm = params_mod.ParamManager(self.mav)

        info = {}
        for param in ['LOG_BITMASK', 'LOG_FILE_DSRMROT', 'LOG_DISARMED',
                      'LOG_REPLAY', 'LOG_FILE_TIMEOUT', 'LOG_FILE_MB_FREE']:
            val = pm.get(param)
            if val is not None:
                info[param] = val

        return info

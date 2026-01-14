"""Calibration commands for MAVLink drones."""
from __future__ import annotations
import time
from pymavlink import mavutil


class Calibration:
    """Sensor calibration operations."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav
        self.timeout = 60.0  # Calibration can take time

    def _send_command_long(self, cmd: int, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0,
                           timeout: float = None) -> tuple[bool, str]:
        """Send command and wait for ACK."""
        timeout = timeout or self.timeout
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
                if msg.result == mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
                    continue  # Still running
                return False, f"error({msg.result})"
        return False, "timeout"

    def _wait_for_calibration(self, cal_type: str, timeout: float = 120) -> tuple[bool, str]:
        """Wait for calibration status messages."""
        start = time.time()
        while time.time() - start < timeout:
            msg = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            if msg:
                text = msg.text.lower()
                if 'calibration' in text and 'successful' in text:
                    return True, "ok"
                if 'calibration' in text and ('failed' in text or 'error' in text):
                    return False, msg.text
                if 'calibration' in text and 'cancelled' in text:
                    return False, "cancelled"
        return False, "timeout"

    # ========== ACCELEROMETER ==========

    def calibrate_accel(self, simple: bool = False) -> tuple[bool, str]:
        """Start accelerometer calibration.

        simple: If True, uses simple 1-position calibration.
        Full calibration requires placing vehicle in 6 orientations.
        """
        if simple:
            return self._send_command_long(
                mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
                p5=4  # Simple accel cal
            )
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=1  # Full accel cal
        )

    def calibrate_accel_next(self) -> tuple[bool, str]:
        """Signal next position in accelerometer calibration."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_ACCELCAL_VEHICLE_POS,
            p1=1
        )

    # ========== GYROSCOPE ==========

    def calibrate_gyro(self) -> tuple[bool, str]:
        """Start gyroscope calibration. Vehicle must be still."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p1=1  # Gyro cal
        )

    # ========== MAGNETOMETER / COMPASS ==========

    def calibrate_compass(self, relaxed: bool = False) -> tuple[bool, str]:
        """Start compass calibration.

        relaxed: If True, uses relaxed fitness requirements.
        Rotate vehicle through all orientations during calibration.
        """
        fitness = 2 if relaxed else 1
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p2=1,  # Mag cal
            p3=fitness
        )

    def cancel_compass_calibration(self) -> tuple[bool, str]:
        """Cancel ongoing compass calibration."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p2=0
        )

    def get_compass_calibration_progress(self) -> dict:
        """Get compass calibration progress."""
        msg = self.mav.recv_match(type='MAG_CAL_PROGRESS', blocking=True, timeout=2)
        if not msg:
            return {}
        return {
            'compass_id': msg.compass_id,
            'completion_pct': msg.completion_pct,
            'completion_mask': msg.completion_mask,
            'direction_x': round(msg.direction_x, 2),
            'direction_y': round(msg.direction_y, 2),
            'direction_z': round(msg.direction_z, 2)
        }

    # ========== LEVEL ==========

    def calibrate_level(self) -> tuple[bool, str]:
        """Calibrate level horizon. Vehicle must be level."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=2  # Level cal
        )

    # ========== BAROMETER ==========

    def calibrate_baro(self) -> tuple[bool, str]:
        """Calibrate barometer pressure offset."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p3=1  # Baro cal
        )

    # ========== AIRSPEED ==========

    def calibrate_airspeed(self) -> tuple[bool, str]:
        """Calibrate airspeed sensor offset."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=2  # Airspeed cal
        )

    # ========== ESC ==========

    def calibrate_esc(self) -> tuple[bool, str]:
        """Start ESC calibration.

        WARNING: Remove props first! This will spin motors.
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p7=1  # ESC cal
        )

    # ========== RADIO ==========

    def calibrate_radio(self) -> tuple[bool, str]:
        """Start radio calibration.

        Move all sticks and switches to extremes during calibration.
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p4=1  # RC cal
        )

    # ========== STORAGE ==========

    def save_trim(self) -> tuple[bool, str]:
        """Save current trim values."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_SET_SENSOR_OFFSETS,
            p1=0  # Save trim
        )

    def storage_format(self) -> tuple[bool, str]:
        """Format storage (EEPROM/SD card)."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE,
            p1=0,  # Read
            p2=1   # Format
        )

    def storage_read_all(self) -> tuple[bool, str]:
        """Read all parameters from storage."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE,
            p1=0  # Read
        )

    def storage_write_all(self) -> tuple[bool, str]:
        """Write all parameters to storage."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE,
            p1=1  # Write
        )

    # ========== COMPASS MOTOR ==========

    def compass_mot_start(self) -> tuple[bool, str]:
        """Start compass-motor interference calibration.

        Measures motor interference on compass at various throttle levels.
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p6=1  # Compass mot
        )

    # ========== CALIBRATION STATUS ==========

    def get_sensor_offsets(self) -> dict:
        """Get current sensor offsets/calibration values."""
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0, 150, 0, 0, 0, 0, 0, 0  # SENSOR_OFFSETS
        )
        msg = self.mav.recv_match(type='SENSOR_OFFSETS', blocking=True, timeout=2)
        if not msg:
            return {}
        return {
            'mag_ofs_x': msg.mag_ofs_x,
            'mag_ofs_y': msg.mag_ofs_y,
            'mag_ofs_z': msg.mag_ofs_z,
            'mag_declination': round(msg.mag_declination, 2),
            'raw_press': msg.raw_press,
            'raw_temp': msg.raw_temp,
            'gyro_cal_x': round(msg.gyro_cal_x, 4),
            'gyro_cal_y': round(msg.gyro_cal_y, 4),
            'gyro_cal_z': round(msg.gyro_cal_z, 4),
            'accel_cal_x': round(msg.accel_cal_x, 4),
            'accel_cal_y': round(msg.accel_cal_y, 4),
            'accel_cal_z': round(msg.accel_cal_z, 4)
        }

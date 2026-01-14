"""Pre-arm checks and sensor status for MAVLink drones."""
from __future__ import annotations
from pymavlink import mavutil


# Sensor bits from MAV_SYS_STATUS_SENSOR
SENSOR_BITS = {
    0x01: '3d_gyro',
    0x02: '3d_accel',
    0x04: '3d_mag',
    0x08: 'abs_pressure',
    0x10: 'diff_pressure',
    0x20: 'gps',
    0x40: 'optical_flow',
    0x80: 'vision_position',
    0x100: 'laser_position',
    0x200: 'ext_ground_truth',
    0x400: '3d_angular_rate_control',
    0x800: 'attitude_stabilization',
    0x1000: 'yaw_position',
    0x2000: 'z_altitude_control',
    0x4000: 'xy_position_control',
    0x8000: 'motor_outputs',
    0x10000: 'rc_receiver',
    0x20000: '3d_gyro2',
    0x40000: '3d_accel2',
    0x80000: '3d_mag2',
    0x100000: 'geofence',
    0x200000: 'ahrs',
    0x400000: 'terrain',
    0x800000: 'reverse_motor',
    0x1000000: 'logging',
    0x2000000: 'battery',
    0x4000000: 'proximity',
    0x8000000: 'satcom',
    0x10000000: 'prearm_check',
    0x20000000: 'obstacle_avoidance',
    0x40000000: 'propulsion',
}


class Sensors:
    """Sensor status and pre-arm checks."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav

    def _recv_match(self, msg_type: str, timeout: float = 2.0):
        return self.mav.recv_match(type=msg_type, blocking=True, timeout=timeout)

    # ========== SYSTEM STATUS ==========

    def get_sys_status(self) -> dict:
        """Get system sensor status."""
        self._recv_match('SYS_STATUS', timeout=2)
        msg = self.mav.messages.get('SYS_STATUS')
        if not msg:
            return {}

        return {
            'sensors_present': self._parse_sensor_bits(msg.onboard_control_sensors_present),
            'sensors_enabled': self._parse_sensor_bits(msg.onboard_control_sensors_enabled),
            'sensors_healthy': self._parse_sensor_bits(msg.onboard_control_sensors_health),
            'load': round(msg.load / 10, 1),  # 0.1% units
            'voltage_battery': round(msg.voltage_battery / 1000, 2),
            'current_battery': round(msg.current_battery / 100, 2) if msg.current_battery >= 0 else None,
            'battery_remaining': msg.battery_remaining if msg.battery_remaining >= 0 else None,
            'drop_rate_comm': msg.drop_rate_comm,
            'errors_comm': msg.errors_comm
        }

    def _parse_sensor_bits(self, bits: int) -> list[str]:
        """Parse sensor bitmask to list of sensor names."""
        sensors = []
        for bit, name in SENSOR_BITS.items():
            if bits & bit:
                sensors.append(name)
        return sensors

    def get_sensor_health(self) -> dict:
        """Get detailed sensor health status."""
        self._recv_match('SYS_STATUS', timeout=2)
        msg = self.mav.messages.get('SYS_STATUS')
        if not msg:
            return {}

        health = {}
        present = msg.onboard_control_sensors_present
        enabled = msg.onboard_control_sensors_enabled
        healthy = msg.onboard_control_sensors_health

        for bit, name in SENSOR_BITS.items():
            if present & bit:
                health[name] = {
                    'present': True,
                    'enabled': bool(enabled & bit),
                    'healthy': bool(healthy & bit)
                }

        return health

    def get_unhealthy_sensors(self) -> list[str]:
        """Get list of unhealthy sensors."""
        health = self.get_sensor_health()
        return [name for name, status in health.items()
                if status['enabled'] and not status['healthy']]

    # ========== PRE-ARM CHECKS ==========

    def get_prearm_status(self) -> dict:
        """Get pre-arm check status."""
        # Check if armed
        self._recv_match('HEARTBEAT', timeout=2)
        hb = self.mav.messages.get('HEARTBEAT')

        status = {
            'armed': bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) if hb else False,
            'prearm_ok': True,
            'checks': {}
        }

        # Get unhealthy sensors
        unhealthy = self.get_unhealthy_sensors()
        if unhealthy:
            status['prearm_ok'] = False
            for sensor in unhealthy:
                status['checks'][sensor] = 'unhealthy'

        # Check GPS
        gps = self.get_gps_status()
        if gps.get('fix_type', 0) < 3:
            status['prearm_ok'] = False
            status['checks']['gps'] = f"fix={gps.get('fix_type', 0)}, need 3D"

        # Check EKF
        ekf = self.get_ekf_status()
        if ekf.get('flags', 0) == 0:
            status['checks']['ekf'] = 'not ready'

        # Check battery
        bat = self._get_battery_status()
        if bat.get('remaining', 100) < 20:
            status['prearm_ok'] = False
            status['checks']['battery'] = f"low ({bat.get('remaining')}%)"

        return status

    def get_gps_status(self) -> dict:
        """Get GPS status for pre-arm."""
        self._recv_match('GPS_RAW_INT', timeout=2)
        gps = self.mav.messages.get('GPS_RAW_INT')
        if not gps:
            return {}
        return {
            'fix_type': gps.fix_type,
            'satellites': gps.satellites_visible,
            'hdop': round(gps.eph / 100, 2) if gps.eph < 65535 else None
        }

    def get_ekf_status(self) -> dict:
        """Get EKF status."""
        self._recv_match('EKF_STATUS_REPORT', timeout=2)
        ekf = self.mav.messages.get('EKF_STATUS_REPORT')
        if not ekf:
            return {}
        return {
            'velocity_variance': round(ekf.velocity_variance, 3),
            'pos_horiz_variance': round(ekf.pos_horiz_variance, 3),
            'pos_vert_variance': round(ekf.pos_vert_variance, 3),
            'compass_variance': round(ekf.compass_variance, 3),
            'terrain_alt_variance': round(ekf.terrain_alt_variance, 3),
            'flags': ekf.flags,
            'flags_desc': self._parse_ekf_flags(ekf.flags)
        }

    def _parse_ekf_flags(self, flags: int) -> list[str]:
        """Parse EKF flags."""
        flag_names = {
            1: 'attitude',
            2: 'velocity_horiz',
            4: 'velocity_vert',
            8: 'pos_horiz_rel',
            16: 'pos_horiz_abs',
            32: 'pos_vert_abs',
            64: 'pos_vert_agl',
            128: 'const_pos_mode',
            256: 'pred_pos_horiz_rel',
            512: 'pred_pos_horiz_abs',
            1024: 'uninitialized'
        }
        return [name for bit, name in flag_names.items() if flags & bit]

    def _get_battery_status(self) -> dict:
        """Get battery status for pre-arm."""
        self._recv_match('SYS_STATUS', timeout=2)
        msg = self.mav.messages.get('SYS_STATUS')
        if not msg:
            return {}
        return {
            'voltage': round(msg.voltage_battery / 1000, 2),
            'remaining': msg.battery_remaining if msg.battery_remaining >= 0 else None
        }

    # ========== COMPASS ==========

    def get_compass_status(self) -> dict:
        """Get compass calibration status."""
        # Request compass data
        self._recv_match('RAW_IMU', timeout=2)
        imu = self.mav.messages.get('RAW_IMU')

        result = {}
        if imu:
            import math
            mag_total = math.sqrt(imu.xmag**2 + imu.ymag**2 + imu.zmag**2)
            result['mag_field'] = round(mag_total, 1)
            result['x'] = imu.xmag
            result['y'] = imu.ymag
            result['z'] = imu.zmag

        return result

    # ========== VIBRATION ==========

    def get_vibration_status(self) -> dict:
        """Get vibration levels."""
        self._recv_match('VIBRATION', timeout=2)
        vib = self.mav.messages.get('VIBRATION')
        if not vib:
            return {}

        # Check if vibration is acceptable
        max_vib = max(vib.vibration_x, vib.vibration_y, vib.vibration_z)
        status = 'good' if max_vib < 30 else 'warning' if max_vib < 60 else 'high'

        return {
            'x': round(vib.vibration_x, 2),
            'y': round(vib.vibration_y, 2),
            'z': round(vib.vibration_z, 2),
            'clipping_0': vib.clipping_0,
            'clipping_1': vib.clipping_1,
            'clipping_2': vib.clipping_2,
            'status': status
        }

    # ========== BAROMETER ==========

    def get_baro_status(self) -> dict:
        """Get barometer status."""
        self._recv_match('SCALED_PRESSURE', timeout=2)
        msg = self.mav.messages.get('SCALED_PRESSURE')
        if not msg:
            return {}
        return {
            'press_abs': round(msg.press_abs, 2),
            'press_diff': round(msg.press_diff, 2) if msg.press_diff != 0 else None,
            'temperature': round(msg.temperature / 100, 1)
        }

    # ========== RANGEFINDER ==========

    def get_rangefinder_status(self) -> dict:
        """Get rangefinder status."""
        self._recv_match('RANGEFINDER', timeout=2)
        msg = self.mav.messages.get('RANGEFINDER')
        if not msg:
            return {}
        return {
            'distance': round(msg.distance, 2),
            'voltage': round(msg.voltage, 2) if msg.voltage > 0 else None
        }

    # ========== FENCE ==========

    def get_fence_status(self) -> dict:
        """Get geofence status."""
        self._recv_match('FENCE_STATUS', timeout=2)
        msg = self.mav.messages.get('FENCE_STATUS')
        if not msg:
            return {'enabled': False}

        breach_types = {0: 'none', 1: 'altitude', 2: 'circle', 3: 'polygon', 4: 'min_alt'}
        return {
            'enabled': True,
            'breach_status': msg.breach_status,
            'breach_count': msg.breach_count,
            'breach_type': breach_types.get(msg.breach_type, f'type_{msg.breach_type}')
        }

    # ========== FULL STATUS ==========

    def get_full_status(self) -> dict:
        """Get comprehensive system status for pre-flight check."""
        return {
            'prearm': self.get_prearm_status(),
            'sensors': self.get_sensor_health(),
            'gps': self.get_gps_status(),
            'ekf': self.get_ekf_status(),
            'vibration': self.get_vibration_status(),
            'compass': self.get_compass_status(),
            'baro': self.get_baro_status(),
            'fence': self.get_fence_status()
        }

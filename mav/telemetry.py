"""Extended telemetry for MAVLink drones."""
from __future__ import annotations
import math
from pymavlink import mavutil


class Telemetry:
    """Extended telemetry data."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav

    def _recv_match(self, msg_type: str, timeout: float = 2.0):
        return self.mav.recv_match(type=msg_type, blocking=True, timeout=timeout)

    def _request_message(self, msg_id: int):
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0, msg_id, 0, 0, 0, 0, 0, 0
        )

    # ========== WIND ==========

    def get_wind(self) -> dict:
        """Get wind estimate."""
        self._recv_match('WIND', timeout=2)
        wind = self.mav.messages.get('WIND')
        if not wind:
            return {}
        return {
            'direction': round(wind.direction, 1),
            'speed': round(wind.speed, 2),
            'speed_z': round(wind.speed_z, 2)
        }

    # ========== VIBRATION ==========

    def get_vibration(self) -> dict:
        """Get vibration levels."""
        self._recv_match('VIBRATION', timeout=2)
        vib = self.mav.messages.get('VIBRATION')
        if not vib:
            return {}
        return {
            'x': round(vib.vibration_x, 2),
            'y': round(vib.vibration_y, 2),
            'z': round(vib.vibration_z, 2),
            'clipping_0': vib.clipping_0,
            'clipping_1': vib.clipping_1,
            'clipping_2': vib.clipping_2
        }

    # ========== ESC ==========

    def get_esc_status(self) -> list[dict]:
        """Get ESC telemetry for all ESCs."""
        self._recv_match('ESC_TELEMETRY_1_TO_4', timeout=2)
        self._recv_match('ESC_TELEMETRY_5_TO_8', timeout=1)

        escs = []
        for msg_name, offset in [('ESC_TELEMETRY_1_TO_4', 0), ('ESC_TELEMETRY_5_TO_8', 4)]:
            msg = self.mav.messages.get(msg_name)
            if msg:
                for i in range(4):
                    if msg.voltage[i] > 0:
                        escs.append({
                            'index': offset + i + 1,
                            'voltage': round(msg.voltage[i] / 100, 2),
                            'current': round(msg.current[i] / 100, 2),
                            'rpm': msg.rpm[i],
                            'temperature': msg.temperature[i] if msg.temperature[i] < 255 else None
                        })
        return escs

    # ========== TEMPERATURE ==========

    def get_temperature(self) -> dict:
        """Get temperature readings."""
        result = {}

        # Scaled IMU temperatures
        self._recv_match('SCALED_IMU', timeout=2)
        imu = self.mav.messages.get('SCALED_IMU')
        if imu and hasattr(imu, 'temperature') and imu.temperature != 0:
            result['imu'] = round(imu.temperature / 100, 1)

        # Scaled IMU2
        self._recv_match('SCALED_IMU2', timeout=1)
        imu2 = self.mav.messages.get('SCALED_IMU2')
        if imu2 and hasattr(imu2, 'temperature') and imu2.temperature != 0:
            result['imu2'] = round(imu2.temperature / 100, 1)

        # Battery temperature
        self._recv_match('BATTERY_STATUS', timeout=1)
        bat = self.mav.messages.get('BATTERY_STATUS')
        if bat and bat.temperature != 32767:
            result['battery'] = round(bat.temperature / 100, 1)

        return result

    # ========== DISTANCE SENSORS ==========

    def get_distance_sensors(self) -> list[dict]:
        """Get distance sensor readings."""
        sensors = []

        # Request rangefinder message
        self._request_message(132)  # DISTANCE_SENSOR
        self._recv_match('DISTANCE_SENSOR', timeout=2)

        msg = self.mav.messages.get('DISTANCE_SENSOR')
        if msg:
            orientation_names = {
                0: "forward", 1: "forward_right", 2: "right", 3: "back_right",
                4: "back", 5: "back_left", 6: "left", 7: "forward_left",
                8: "up", 25: "down"
            }
            sensors.append({
                'orientation': orientation_names.get(msg.orientation, f"orient_{msg.orientation}"),
                'distance': round(msg.current_distance / 100, 2),  # cm to m
                'min': round(msg.min_distance / 100, 2),
                'max': round(msg.max_distance / 100, 2),
                'covariance': msg.covariance
            })

        # Also try RANGEFINDER message (simpler)
        self._recv_match('RANGEFINDER', timeout=1)
        rf = self.mav.messages.get('RANGEFINDER')
        if rf:
            sensors.append({
                'orientation': 'down',
                'distance': round(rf.distance, 2),
                'voltage': round(rf.voltage, 2) if rf.voltage > 0 else None
            })

        return sensors

    # ========== OPTICAL FLOW ==========

    def get_optical_flow(self) -> dict:
        """Get optical flow sensor data."""
        self._recv_match('OPTICAL_FLOW', timeout=2)
        flow = self.mav.messages.get('OPTICAL_FLOW')
        if not flow:
            return {}
        return {
            'flow_x': flow.flow_x,
            'flow_y': flow.flow_y,
            'flow_comp_x': round(flow.flow_comp_m_x, 3),
            'flow_comp_y': round(flow.flow_comp_m_y, 3),
            'quality': flow.quality,
            'ground_distance': round(flow.ground_distance, 2)
        }

    # ========== RC CHANNELS ==========

    def get_rc_channels(self) -> dict:
        """Get RC input channels."""
        self._recv_match('RC_CHANNELS', timeout=2)
        rc = self.mav.messages.get('RC_CHANNELS')
        if not rc:
            return {}

        channels = {}
        for i in range(1, 19):
            val = getattr(rc, f'chan{i}_raw', 65535)
            if val != 65535:
                channels[i] = val

        return {
            'rssi': rc.rssi if rc.rssi < 255 else None,
            'count': rc.chancount,
            'channels': channels
        }

    def get_servo_outputs(self) -> dict:
        """Get servo output values."""
        self._recv_match('SERVO_OUTPUT_RAW', timeout=2)
        servo = self.mav.messages.get('SERVO_OUTPUT_RAW')
        if not servo:
            return {}

        outputs = {}
        for i in range(1, 17):
            val = getattr(servo, f'servo{i}_raw', 0)
            if val > 0:
                outputs[i] = val

        return {'outputs': outputs}

    # ========== RAW IMU ==========

    def get_raw_imu(self) -> dict:
        """Get raw IMU data."""
        self._recv_match('RAW_IMU', timeout=2)
        imu = self.mav.messages.get('RAW_IMU')
        if not imu:
            return {}
        return {
            'accel': {'x': imu.xacc, 'y': imu.yacc, 'z': imu.zacc},
            'gyro': {'x': imu.xgyro, 'y': imu.ygyro, 'z': imu.zgyro},
            'mag': {'x': imu.xmag, 'y': imu.ymag, 'z': imu.zmag}
        }

    def get_scaled_imu(self) -> dict:
        """Get scaled IMU data (in SI units)."""
        self._recv_match('SCALED_IMU', timeout=2)
        imu = self.mav.messages.get('SCALED_IMU')
        if not imu:
            return {}
        # Accel in mG, gyro in mrad/s, mag in mgauss
        return {
            'accel': {
                'x': round(imu.xacc / 1000 * 9.81, 3),
                'y': round(imu.yacc / 1000 * 9.81, 3),
                'z': round(imu.zacc / 1000 * 9.81, 3)
            },
            'gyro': {
                'x': round(math.degrees(imu.xgyro / 1000), 2),
                'y': round(math.degrees(imu.ygyro / 1000), 2),
                'z': round(math.degrees(imu.zgyro / 1000), 2)
            },
            'mag': {
                'x': round(imu.xmag / 1000, 3),
                'y': round(imu.ymag / 1000, 3),
                'z': round(imu.zmag / 1000, 3)
            }
        }

    # ========== POWER ==========

    def get_power_status(self) -> dict:
        """Get power system status."""
        self._recv_match('POWER_STATUS', timeout=2)
        pwr = self.mav.messages.get('POWER_STATUS')
        if not pwr:
            return {}
        return {
            'vcc': round(pwr.Vcc / 1000, 2),
            'vservo': round(pwr.Vservo / 1000, 2),
            'flags': pwr.flags
        }

    # ========== SYSTEM TIME ==========

    def get_system_time(self) -> dict:
        """Get system time."""
        self._recv_match('SYSTEM_TIME', timeout=2)
        st = self.mav.messages.get('SYSTEM_TIME')
        if not st:
            return {}
        return {
            'unix_time_us': st.time_unix_usec,
            'boot_time_ms': st.time_boot_ms
        }

    # ========== TERRAIN ==========

    def get_terrain(self) -> dict:
        """Get terrain data."""
        self._recv_match('TERRAIN_REPORT', timeout=2)
        terrain = self.mav.messages.get('TERRAIN_REPORT')
        if not terrain:
            return {}
        return {
            'lat': terrain.lat / 1e7,
            'lon': terrain.lon / 1e7,
            'terrain_height': round(terrain.terrain_height, 1),
            'current_height': round(terrain.current_height, 1),
            'spacing': terrain.spacing,
            'pending': terrain.pending,
            'loaded': terrain.loaded
        }

    # ========== NAV CONTROLLER ==========

    def get_nav_controller(self) -> dict:
        """Get navigation controller output."""
        self._recv_match('NAV_CONTROLLER_OUTPUT', timeout=2)
        nav = self.mav.messages.get('NAV_CONTROLLER_OUTPUT')
        if not nav:
            return {}
        return {
            'nav_roll': round(nav.nav_roll, 1),
            'nav_pitch': round(nav.nav_pitch, 1),
            'nav_bearing': nav.nav_bearing,
            'target_bearing': nav.target_bearing,
            'wp_dist': nav.wp_dist,
            'alt_error': round(nav.alt_error, 1),
            'aspd_error': round(nav.aspd_error, 1),
            'xtrack_error': round(nav.xtrack_error, 1)
        }

    # ========== MISSION STATUS ==========

    def get_mission_current(self) -> dict:
        """Get current mission item info."""
        self._recv_match('MISSION_CURRENT', timeout=2)
        mc = self.mav.messages.get('MISSION_CURRENT')
        if not mc:
            return {}
        return {
            'seq': mc.seq,
            'total': getattr(mc, 'total', None),
            'mission_state': getattr(mc, 'mission_state', None),
            'mission_mode': getattr(mc, 'mission_mode', None)
        }

    # ========== HEARTBEAT ANALYSIS ==========

    def get_heartbeat_info(self) -> dict:
        """Get detailed heartbeat info."""
        self._recv_match('HEARTBEAT', timeout=2)
        hb = self.mav.messages.get('HEARTBEAT')
        if not hb:
            return {}

        type_names = {
            0: "generic", 1: "fixed_wing", 2: "quadrotor", 3: "coaxial",
            4: "helicopter", 6: "antenna_tracker", 10: "ground_rover",
            11: "surface_boat", 12: "submarine", 13: "hexarotor",
            14: "octorotor", 15: "tricopter", 19: "vtol_tailsitter",
            20: "vtol_tiltrotor", 21: "vtol_fixedrotor"
        }

        autopilot_names = {
            0: "generic", 3: "ardupilot", 12: "px4", 8: "invalid"
        }

        state_names = {
            0: "uninit", 1: "boot", 2: "calibrating", 3: "standby",
            4: "active", 5: "critical", 6: "emergency", 7: "poweroff", 8: "flight_termination"
        }

        return {
            'type': type_names.get(hb.type, f"type_{hb.type}"),
            'autopilot': autopilot_names.get(hb.autopilot, f"ap_{hb.autopilot}"),
            'system_status': state_names.get(hb.system_status, f"state_{hb.system_status}"),
            'base_mode': hb.base_mode,
            'custom_mode': hb.custom_mode,
            'armed': bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
            'manual_input': bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED),
            'guided_enabled': bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED),
            'auto_enabled': bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_AUTO_ENABLED)
        }

    # ========== LINK STATISTICS ==========

    def get_link_stats(self) -> dict:
        """Get MAVLink link statistics."""
        return {
            'messages_received': self.mav.messages_received,
            'messages_sent': self.mav.messages_sent if hasattr(self.mav, 'messages_sent') else None,
            'packets_lost': getattr(self.mav, 'packet_loss', None),
            'target_system': self.mav.target_system,
            'target_component': self.mav.target_component
        }

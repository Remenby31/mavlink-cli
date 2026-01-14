"""Vehicle abstraction for MAVLink drones."""
from __future__ import annotations
import math
import time
from pymavlink import mavutil

# ArduPilot flight modes (copter)
COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO",
    4: "GUIDED", 5: "LOITER", 6: "RTL", 7: "CIRCLE",
    8: "POSITION", 9: "LAND", 10: "OF_LOITER", 11: "DRIFT",
    13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD",
    17: "BRAKE", 18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS",
    21: "SMART_RTL", 22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG",
    25: "SYSTEMID", 26: "AUTOROTATE", 27: "AUTO_RTL"
}
COPTER_MODES_REV = {v: k for k, v in COPTER_MODES.items()}

# ArduPilot plane modes
PLANE_MODES = {
    0: "MANUAL", 1: "CIRCLE", 2: "STABILIZE", 3: "TRAINING",
    4: "ACRO", 5: "FBWA", 6: "FBWB", 7: "CRUISE",
    8: "AUTOTUNE", 10: "AUTO", 11: "RTL", 12: "LOITER",
    13: "TAKEOFF", 14: "AVOID_ADSB", 15: "GUIDED", 17: "QSTABILIZE",
    18: "QHOVER", 19: "QLOITER", 20: "QLAND", 21: "QRTL",
    22: "QAUTOTUNE", 23: "QACRO", 24: "THERMAL"
}
PLANE_MODES_REV = {v: k for k, v in PLANE_MODES.items()}

# ArduPilot rover modes
ROVER_MODES = {
    0: "MANUAL", 1: "ACRO", 3: "STEERING", 4: "HOLD",
    5: "LOITER", 6: "FOLLOW", 7: "SIMPLE", 10: "AUTO",
    11: "RTL", 12: "SMART_RTL", 15: "GUIDED"
}
ROVER_MODES_REV = {v: k for k, v in ROVER_MODES.items()}

# ArduPilot sub modes
SUB_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO",
    4: "GUIDED", 7: "CIRCLE", 9: "SURFACE", 16: "POSHOLD",
    19: "MANUAL"
}
SUB_MODES_REV = {v: k for k, v in SUB_MODES.items()}

CMD_TIMEOUT = 10.0


class Vehicle:
    """MAVLink vehicle wrapper with full functionality."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav
        self._mode_map = COPTER_MODES
        self._mode_map_rev = COPTER_MODES_REV
        self._detect_vehicle_type()

    def _detect_vehicle_type(self):
        """Detect vehicle type and set appropriate mode map."""
        self._recv_match('HEARTBEAT', timeout=2)
        hb = self.mav.messages.get('HEARTBEAT')
        if hb:
            # MAV_TYPE values
            if hb.type in (1,):  # Fixed wing
                self._mode_map = PLANE_MODES
                self._mode_map_rev = PLANE_MODES_REV
            elif hb.type in (10,):  # Ground rover
                self._mode_map = ROVER_MODES
                self._mode_map_rev = ROVER_MODES_REV
            elif hb.type in (12,):  # Submarine
                self._mode_map = SUB_MODES
                self._mode_map_rev = SUB_MODES_REV
            # Default is copter modes

    def _recv_match(self, msg_type: str, timeout: float = 2.0):
        """Receive a specific message type."""
        return self.mav.recv_match(type=msg_type, blocking=True, timeout=timeout)

    def _request_message(self, msg_id: int, timeout: float = 2.0):
        """Request a specific message by ID."""
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0, msg_id, 0, 0, 0, 0, 0, 0
        )

    def _send_command_long(self, cmd: int, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0,
                           timeout: float = CMD_TIMEOUT) -> tuple[bool, str]:
        """Send a command and wait for ACK."""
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
                result_names = {
                    0: "accepted", 1: "temporarily_rejected", 2: "denied",
                    3: "unsupported", 4: "failed", 5: "in_progress", 6: "cancelled"
                }
                return False, result_names.get(msg.result, f"error({msg.result})")
        return False, "timeout"

    def _send_command_int(self, cmd: int, frame: int, p1=0, p2=0, p3=0, p4=0,
                          x=0, y=0, z=0, timeout: float = CMD_TIMEOUT) -> tuple[bool, str]:
        """Send a command_int and wait for ACK."""
        self.mav.mav.command_int_send(
            self.mav.target_system, self.mav.target_component,
            frame, cmd, 0, 0, p1, p2, p3, p4, x, y, z
        )
        start = time.time()
        while time.time() - start < timeout:
            msg = self.mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
            if msg and msg.command == cmd:
                if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    return True, "ok"
                return False, f"error({msg.result})"
        return False, "timeout"

    # ========== STATUS ==========

    def get_status(self) -> dict:
        """Get comprehensive vehicle status."""
        status = {}
        self._recv_match('HEARTBEAT', timeout=2)
        self._recv_match('SYS_STATUS', timeout=1)
        self._recv_match('GPS_RAW_INT', timeout=1)
        self._recv_match('GLOBAL_POSITION_INT', timeout=1)
        self._recv_match('ATTITUDE', timeout=1)
        self._recv_match('VFR_HUD', timeout=1)

        hb = self.mav.messages.get('HEARTBEAT')
        if hb:
            status['armed'] = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            status['mode'] = self._mode_map.get(hb.custom_mode, f"MODE{hb.custom_mode}")
            status['system_status'] = hb.system_status

        sys_status = self.mav.messages.get('SYS_STATUS')
        if sys_status:
            status['bat_v'] = round(sys_status.voltage_battery / 1000, 2)
            status['bat_pct'] = sys_status.battery_remaining if sys_status.battery_remaining >= 0 else None
            status['bat_a'] = round(sys_status.current_battery / 100, 2) if sys_status.current_battery >= 0 else None

        gps = self.mav.messages.get('GPS_RAW_INT')
        if gps:
            status['gps_fix'] = gps.fix_type
            status['gps_sat'] = gps.satellites_visible
            status['gps_hdop'] = round(gps.eph / 100, 2) if gps.eph < 65535 else None

        pos = self.mav.messages.get('GLOBAL_POSITION_INT')
        if pos:
            status['lat'] = pos.lat / 1e7
            status['lon'] = pos.lon / 1e7
            status['alt_rel'] = round(pos.relative_alt / 1000, 1)
            status['alt_msl'] = round(pos.alt / 1000, 1)
            status['hdg'] = round(pos.hdg / 100, 1) if pos.hdg < 65535 else None

        att = self.mav.messages.get('ATTITUDE')
        if att:
            status['roll'] = round(math.degrees(att.roll), 1)
            status['pitch'] = round(math.degrees(att.pitch), 1)
            status['yaw'] = round(math.degrees(att.yaw), 1)

        vfr = self.mav.messages.get('VFR_HUD')
        if vfr:
            status['airspeed'] = round(vfr.airspeed, 1)
            status['groundspeed'] = round(vfr.groundspeed, 1)
            status['climb'] = round(vfr.climb, 1)
            status['throttle'] = vfr.throttle

        return status

    def get_position(self) -> dict:
        """Get current position."""
        self._recv_match('GLOBAL_POSITION_INT', timeout=2)
        pos = self.mav.messages.get('GLOBAL_POSITION_INT')
        if not pos:
            return {}
        return {
            'lat': pos.lat / 1e7,
            'lon': pos.lon / 1e7,
            'alt_rel': round(pos.relative_alt / 1000, 2),
            'alt_msl': round(pos.alt / 1000, 2),
            'vx': round(pos.vx / 100, 2),
            'vy': round(pos.vy / 100, 2),
            'vz': round(pos.vz / 100, 2),
            'hdg': round(pos.hdg / 100, 1) if pos.hdg < 65535 else None
        }

    def get_attitude(self) -> dict:
        """Get current attitude."""
        self._recv_match('ATTITUDE', timeout=2)
        att = self.mav.messages.get('ATTITUDE')
        if not att:
            return {}
        return {
            'roll': round(math.degrees(att.roll), 2),
            'pitch': round(math.degrees(att.pitch), 2),
            'yaw': round(math.degrees(att.yaw), 2),
            'rollspeed': round(math.degrees(att.rollspeed), 2),
            'pitchspeed': round(math.degrees(att.pitchspeed), 2),
            'yawspeed': round(math.degrees(att.yawspeed), 2)
        }

    def get_battery(self) -> dict:
        """Get battery status."""
        self._recv_match('SYS_STATUS', timeout=2)
        self._recv_match('BATTERY_STATUS', timeout=1)
        result = {}
        sys_status = self.mav.messages.get('SYS_STATUS')
        if sys_status:
            result['voltage'] = round(sys_status.voltage_battery / 1000, 2)
            result['current'] = round(sys_status.current_battery / 100, 2) if sys_status.current_battery >= 0 else None
            result['remaining'] = sys_status.battery_remaining if sys_status.battery_remaining >= 0 else None
        bat = self.mav.messages.get('BATTERY_STATUS')
        if bat:
            result['consumed'] = bat.current_consumed if bat.current_consumed >= 0 else None
            result['temperature'] = round(bat.temperature / 100, 1) if bat.temperature != 32767 else None
            # Cell voltages
            cells = [v for v in bat.voltages if v != 65535]
            if cells:
                result['cells'] = [round(v / 1000, 3) for v in cells]
        return result

    def get_gps(self) -> dict:
        """Get GPS status."""
        self._recv_match('GPS_RAW_INT', timeout=2)
        self._recv_match('GPS2_RAW', timeout=1)
        result = {}
        gps = self.mav.messages.get('GPS_RAW_INT')
        if gps:
            fix_names = {0: "none", 1: "none", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK_FLOAT", 6: "RTK_FIXED"}
            result['fix'] = fix_names.get(gps.fix_type, f"unknown({gps.fix_type})")
            result['fix_type'] = gps.fix_type
            result['satellites'] = gps.satellites_visible
            result['hdop'] = round(gps.eph / 100, 2) if gps.eph < 65535 else None
            result['vdop'] = round(gps.epv / 100, 2) if gps.epv < 65535 else None
            result['lat'] = gps.lat / 1e7 if gps.lat != 0 else None
            result['lon'] = gps.lon / 1e7 if gps.lon != 0 else None
            result['alt'] = round(gps.alt / 1000, 2) if gps.alt != 0 else None
            result['speed'] = round(gps.vel / 100, 2) if gps.vel < 65535 else None
            result['cog'] = round(gps.cog / 100, 1) if gps.cog < 65535 else None
        # GPS2 if available
        gps2 = self.mav.messages.get('GPS2_RAW')
        if gps2 and gps2.fix_type > 0:
            result['gps2_fix'] = gps2.fix_type
            result['gps2_satellites'] = gps2.satellites_visible
        return result

    def get_home(self) -> dict:
        """Get home position."""
        self._request_message(242)  # HOME_POSITION
        self._recv_match('HOME_POSITION', timeout=2)
        home = self.mav.messages.get('HOME_POSITION')
        if not home:
            return {}
        return {
            'lat': home.latitude / 1e7,
            'lon': home.longitude / 1e7,
            'alt': round(home.altitude / 1000, 2)
        }

    def get_local_position(self) -> dict:
        """Get local NED position."""
        self._recv_match('LOCAL_POSITION_NED', timeout=2)
        pos = self.mav.messages.get('LOCAL_POSITION_NED')
        if not pos:
            return {}
        return {
            'x': round(pos.x, 2),
            'y': round(pos.y, 2),
            'z': round(pos.z, 2),
            'vx': round(pos.vx, 2),
            'vy': round(pos.vy, 2),
            'vz': round(pos.vz, 2)
        }

    # ========== BASIC COMMANDS ==========

    def arm(self, force: bool = False) -> tuple[bool, str]:
        """Arm the vehicle."""
        p2 = 21196 if force else 0
        return self._send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=p2)

    def disarm(self, force: bool = False) -> tuple[bool, str]:
        """Disarm the vehicle."""
        p2 = 21196 if force else 0
        return self._send_command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=0, p2=p2)

    def takeoff(self, altitude: float, pitch: float = 0) -> tuple[bool, str]:
        """Takeoff to specified altitude (meters)."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p1=pitch, p7=altitude)

    def land(self, lat: float = 0, lon: float = 0, abort_alt: float = 0) -> tuple[bool, str]:
        """Land at current or specified location."""
        if lat != 0 and lon != 0:
            return self._send_command_int(
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                p1=abort_alt,
                x=int(lat * 1e7), y=int(lon * 1e7)
            )
        return self._send_command_long(mavutil.mavlink.MAV_CMD_NAV_LAND, p1=abort_alt)

    def rtl(self) -> tuple[bool, str]:
        """Return to launch."""
        return self.set_mode("RTL")

    def smart_rtl(self) -> tuple[bool, str]:
        """Smart return to launch (follows path back)."""
        return self.set_mode("SMART_RTL")

    # ========== MODE ==========

    def set_mode(self, mode: str) -> tuple[bool, str]:
        """Set flight mode by name."""
        mode = mode.upper()
        mode_id = self._mode_map_rev.get(mode)
        if mode_id is None:
            return False, f"unknown mode: {mode}"
        self.mav.mav.set_mode_send(
            self.mav.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id
        )
        start = time.time()
        while time.time() - start < 5:
            msg = self.mav.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if msg and msg.custom_mode == mode_id:
                return True, "ok"
        return False, "timeout"

    def get_mode(self) -> str:
        """Get current flight mode."""
        self._recv_match('HEARTBEAT', timeout=2)
        hb = self.mav.messages.get('HEARTBEAT')
        if hb:
            return self._mode_map.get(hb.custom_mode, f"MODE{hb.custom_mode}")
        return "unknown"

    def list_modes(self) -> list[str]:
        """List available flight modes."""
        return list(self._mode_map.values())

    # ========== GUIDED COMMANDS ==========

    def goto(self, lat: float, lon: float, alt: float | None = None) -> tuple[bool, str]:
        """Go to location (guided mode)."""
        if alt is None:
            pos = self.get_position()
            alt = pos.get('alt_rel', 10)
        self.mav.mav.mission_item_int_send(
            self.mav.target_system, self.mav.target_component,
            0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2, 1, 0, 0, 0, 0,
            int(lat * 1e7), int(lon * 1e7), alt
        )
        return True, "ok"

    def goto_ned(self, north: float, east: float, down: float) -> tuple[bool, str]:
        """Go to local NED position (relative to home)."""
        self.mav.mav.set_position_target_local_ned_send(
            0, self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,  # Position only
            north, east, down,
            0, 0, 0, 0, 0, 0, 0, 0
        )
        return True, "ok"

    def set_altitude(self, altitude: float) -> tuple[bool, str]:
        """Change altitude (relative to home)."""
        pos = self.get_position()
        if not pos:
            return False, "no position data"
        return self.goto(pos['lat'], pos['lon'], altitude)

    def set_speed(self, speed: float, speed_type: int = 1) -> tuple[bool, str]:
        """Set target speed. type: 0=airspeed, 1=groundspeed, 2=climb, 3=descent"""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, p1=speed_type, p2=speed, p3=-1)

    def set_yaw(self, heading: float, relative: bool = False, speed: float = 0) -> tuple[bool, str]:
        """Set target heading (degrees)."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            p1=abs(heading), p2=speed, p3=1 if heading >= 0 else -1, p4=1 if relative else 0
        )

    def pause(self) -> tuple[bool, str]:
        """Pause vehicle at current location (brake/hold)."""
        # Try BRAKE mode first (copter), then HOLD (rover)
        ok, msg = self.set_mode("BRAKE")
        if not ok:
            ok, msg = self.set_mode("HOLD")
        if not ok:
            ok, msg = self.set_mode("LOITER")
        return ok, msg

    def resume(self) -> tuple[bool, str]:
        """Resume mission or guided flight."""
        return self.set_mode("AUTO")

    # ========== ADVANCED FLIGHT COMMANDS ==========

    def orbit(self, lat: float, lon: float, alt: float, radius: float,
              velocity: float = 5, direction: int = 0) -> tuple[bool, str]:
        """Orbit around a point. direction: 0=CW, 1=CCW"""
        return self._send_command_int(
            mavutil.mavlink.MAV_CMD_DO_ORBIT,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            p1=radius, p2=velocity, p3=direction, p4=0,
            x=int(lat * 1e7), y=int(lon * 1e7), z=alt
        )

    def circle(self, radius: float = 0) -> tuple[bool, str]:
        """Enter circle mode at current location."""
        if radius > 0:
            # Set circle radius parameter
            from . import params as params_mod
            pm = params_mod.ParamManager(self.mav)
            pm.set("CIRCLE_RADIUS", radius * 100)  # cm
        return self.set_mode("CIRCLE")

    def set_roi(self, lat: float, lon: float, alt: float = 0) -> tuple[bool, str]:
        """Set region of interest (camera will point here)."""
        return self._send_command_int(
            mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            x=int(lat * 1e7), y=int(lon * 1e7), z=alt
        )

    def clear_roi(self) -> tuple[bool, str]:
        """Clear region of interest."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_DO_SET_ROI_NONE)

    def set_roi_sysid(self, sysid: int) -> tuple[bool, str]:
        """Set ROI to track another vehicle by system ID."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_DO_SET_ROI_SYSID, p1=sysid)

    def follow(self, sysid: int) -> tuple[bool, str]:
        """Follow another vehicle by system ID."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_DO_FOLLOW, p1=sysid)

    def stop_follow(self) -> tuple[bool, str]:
        """Stop following."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_DO_FOLLOW, p1=0)

    def emergency_stop(self) -> tuple[bool, str]:
        """Emergency motor stop (DANGER - will crash if airborne!)."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            p1=0, p2=21196  # Force disarm
        )

    def loiter_unlim(self, lat: float = 0, lon: float = 0, alt: float = 0, radius: float = 0) -> tuple[bool, str]:
        """Loiter at location indefinitely."""
        if lat == 0:
            return self.set_mode("LOITER")
        return self._send_command_int(
            mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            p3=radius,
            x=int(lat * 1e7), y=int(lon * 1e7), z=alt
        )

    def loiter_time(self, lat: float, lon: float, alt: float, seconds: float, radius: float = 0) -> tuple[bool, str]:
        """Loiter at location for specified time."""
        return self._send_command_int(
            mavutil.mavlink.MAV_CMD_NAV_LOITER_TIME,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            p1=seconds, p3=radius,
            x=int(lat * 1e7), y=int(lon * 1e7), z=alt
        )

    def loiter_turns(self, lat: float, lon: float, alt: float, turns: int, radius: float) -> tuple[bool, str]:
        """Loiter at location for specified number of turns."""
        return self._send_command_int(
            mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            p1=turns, p3=radius,
            x=int(lat * 1e7), y=int(lon * 1e7), z=alt
        )

    def delay(self, seconds: float) -> tuple[bool, str]:
        """Delay next command execution."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_NAV_DELAY, p1=seconds)

    def set_home(self, lat: float = 0, lon: float = 0, alt: float = 0, current: bool = False) -> tuple[bool, str]:
        """Set home position. If current=True, uses current location."""
        if current:
            return self._send_command_long(mavutil.mavlink.MAV_CMD_DO_SET_HOME, p1=1)
        return self._send_command_int(
            mavutil.mavlink.MAV_CMD_DO_SET_HOME,
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            p1=0,
            x=int(lat * 1e7), y=int(lon * 1e7), z=alt * 1000
        )

    # ========== LANDING GEAR ==========

    def landing_gear_deploy(self) -> tuple[bool, str]:
        """Deploy landing gear."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_AIRFRAME_CONFIGURATION, p2=0)

    def landing_gear_retract(self) -> tuple[bool, str]:
        """Retract landing gear."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_AIRFRAME_CONFIGURATION, p2=1)

    # ========== SYSTEM ==========

    def reboot(self, autopilot: bool = True, companion: bool = False) -> tuple[bool, str]:
        """Reboot components."""
        p1 = 1 if autopilot else 0
        p2 = 1 if companion else 0
        return self._send_command_long(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, p1=p1, p2=p2)

    def shutdown(self) -> tuple[bool, str]:
        """Shutdown the autopilot."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, p1=2)

    def set_message_interval(self, msg_id: int, interval_us: int) -> tuple[bool, str]:
        """Set message stream rate. interval_us=-1 to disable."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            p1=msg_id, p2=interval_us
        )

    def request_message(self, msg_id: int) -> tuple[bool, str]:
        """Request a single message."""
        return self._send_command_long(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, p1=msg_id)

    def send_command(self, cmd_id: int, params: list[float]) -> tuple[bool, str]:
        """Send arbitrary MAVLink command."""
        params = params + [0] * (7 - len(params))
        return self._send_command_long(
            cmd_id, p1=params[0], p2=params[1], p3=params[2],
            p4=params[3], p5=params[4], p6=params[5], p7=params[6]
        )

    def send_statustext(self, text: str, severity: int = 6) -> None:
        """Send a status text message. severity: 0=emergency, 6=info"""
        self.mav.mav.statustext_send(severity, text.encode()[:50])

    # ========== RC OVERRIDE ==========

    def rc_override(self, channels: dict[int, int]) -> None:
        """Override RC channels. channels={1: 1500, 2: 1500, ...}"""
        ch = [65535] * 18  # 65535 = ignore
        for i, val in channels.items():
            if 1 <= i <= 18:
                ch[i - 1] = val
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system, self.mav.target_component, *ch[:8]
        )

    def rc_release(self) -> None:
        """Release RC override."""
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system, self.mav.target_component,
            0, 0, 0, 0, 0, 0, 0, 0
        )

    # ========== SAFETY ==========

    def set_safety(self, enable: bool) -> tuple[bool, str]:
        """Enable/disable safety switch."""
        val = 1 if enable else 0
        return self._send_command_long(mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR, p1=val)

    def get_ekf_status(self) -> dict:
        """Get EKF status flags."""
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
            'flags': ekf.flags
        }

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

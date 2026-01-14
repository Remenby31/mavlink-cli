"""Motor test and servo control for MAVLink drones."""
from __future__ import annotations
import time
from pymavlink import mavutil


class Motors:
    """Motor and servo operations."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav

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

    # ========== MOTOR TEST ==========

    def test_motor(self, motor: int, throttle_pct: float, duration: float = 1.0,
                   test_type: int = 0) -> tuple[bool, str]:
        """Test a single motor.

        WARNING: Remove props first!

        motor: Motor number (1-based, 1-8 typically)
        throttle_pct: Throttle percentage (0-100)
        duration: Test duration in seconds
        test_type: 0=throttle_pct, 1=PWM, 2=pilot_throttle, 3=compass_cal
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST,
            p1=motor,              # Motor instance
            p2=test_type,          # Throttle type
            p3=throttle_pct,       # Throttle value
            p4=duration,           # Duration
            p5=0,                  # Motor count (0 = single)
            p6=0                   # Test order
        )

    def test_all_motors(self, throttle_pct: float, duration: float = 1.0) -> tuple[bool, str]:
        """Test all motors sequentially.

        WARNING: Remove props first!
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST,
            p1=0,                  # All motors
            p2=0,                  # Throttle type = pct
            p3=throttle_pct,
            p4=duration,
            p5=8,                  # Motor count (test all)
            p6=0                   # Sequential
        )

    def stop_motor_test(self) -> tuple[bool, str]:
        """Stop motor test."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST,
            p1=0, p2=0, p3=0, p4=0, p5=0, p6=0
        )

    # ========== SERVO CONTROL ==========

    def set_servo(self, servo: int, pwm: int) -> tuple[bool, str]:
        """Set servo PWM value.

        servo: Servo number (1-based)
        pwm: PWM value (typically 1000-2000)
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            p1=servo,
            p2=pwm
        )

    def set_relay(self, relay: int, state: bool) -> tuple[bool, str]:
        """Set relay state.

        relay: Relay number (0-based)
        state: True = on, False = off
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_RELAY,
            p1=relay,
            p2=1 if state else 0
        )

    def cycle_relay(self, relay: int, count: int, period: float) -> tuple[bool, str]:
        """Cycle relay on/off.

        relay: Relay number
        count: Number of cycles
        period: Cycle period in seconds
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_REPEAT_RELAY,
            p1=relay,
            p2=count,
            p3=period
        )

    def cycle_servo(self, servo: int, pwm_low: int, pwm_high: int,
                    count: int, period: float) -> tuple[bool, str]:
        """Cycle servo between two positions.

        servo: Servo number
        pwm_low, pwm_high: PWM range
        count: Number of cycles
        period: Cycle period
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_REPEAT_SERVO,
            p1=servo,
            p2=pwm_low,
            p3=count,
            p4=period
        )

    # ========== ACTUATOR CONTROL ==========

    def set_actuator(self, index: int, value: float) -> tuple[bool, str]:
        """Set actuator output.

        index: Actuator index (1-6)
        value: Output value (-1 to 1, or NaN to ignore)
        """
        params = [float('nan')] * 6
        if 1 <= index <= 6:
            params[index - 1] = value

        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_ACTUATOR,
            p1=params[0], p2=params[1], p3=params[2],
            p4=params[3], p5=params[4], p6=params[5]
        )

    # ========== SERVO OUTPUT INFO ==========

    def get_servo_output(self) -> dict:
        """Get current servo outputs."""
        msg = self.mav.recv_match(type='SERVO_OUTPUT_RAW', blocking=True, timeout=2)
        if not msg:
            return {}

        outputs = {}
        for i in range(1, 17):
            val = getattr(msg, f'servo{i}_raw', 0)
            if val > 0:
                outputs[i] = val

        return {
            'time_usec': msg.time_usec,
            'port': msg.port,
            'outputs': outputs
        }

    def get_rc_channels(self) -> dict:
        """Get RC input channels."""
        msg = self.mav.recv_match(type='RC_CHANNELS', blocking=True, timeout=2)
        if not msg:
            return {}

        channels = {}
        for i in range(1, 19):
            val = getattr(msg, f'chan{i}_raw', 65535)
            if val != 65535:
                channels[i] = val

        return {
            'rssi': msg.rssi if msg.rssi < 255 else None,
            'count': msg.chancount,
            'channels': channels
        }

    # ========== MOTOR MAPPING ==========

    def get_motor_mapping(self) -> dict:
        """Get motor output mapping (which servo outputs are motors)."""
        from . import params as params_mod
        pm = params_mod.ParamManager(self.mav)

        mapping = {}
        # ArduCopter uses MOT_ parameters
        for i in range(1, 9):
            val = pm.get(f'MOT_{i}_OUTPUT')
            if val is not None:
                mapping[i] = int(val)

        # Also check SERVO functions
        for i in range(1, 17):
            val = pm.get(f'SERVO{i}_FUNCTION')
            if val is not None and 33 <= val <= 40:  # Motor functions
                mapping[f'servo{i}'] = f'motor{int(val) - 32}'

        return mapping

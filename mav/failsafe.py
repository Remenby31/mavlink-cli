"""Failsafe configuration for MAVLink drones."""
from __future__ import annotations
from pymavlink import mavutil


class Failsafe:
    """Failsafe configuration and status."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav

    def _get_param(self, name: str) -> float | None:
        from . import params as params_mod
        pm = params_mod.ParamManager(self.mav)
        return pm.get(name)

    def _set_param(self, name: str, value: float) -> tuple[bool, str]:
        from . import params as params_mod
        pm = params_mod.ParamManager(self.mav)
        return pm.set(name, value)

    # ========== STATUS ==========

    def get_status(self) -> dict:
        """Get all failsafe status."""
        msg = self.mav.recv_match(type='SYS_STATUS', blocking=True, timeout=2)
        status = {}

        if msg:
            # Parse sensor health flags
            status['sensor_health'] = msg.onboard_control_sensors_health
            status['sensor_present'] = msg.onboard_control_sensors_present
            status['sensor_enabled'] = msg.onboard_control_sensors_enabled

        # Check specific failsafe triggers
        status['battery'] = self._check_battery_failsafe()
        status['gps'] = self._check_gps_failsafe()
        status['rc'] = self._check_rc_failsafe()
        status['gcs'] = self._check_gcs_failsafe()

        return status

    def _check_battery_failsafe(self) -> dict:
        """Check battery failsafe status."""
        return {
            'enabled': self._get_param('BATT_FS_LOW_ACT'),
            'low_voltage': self._get_param('BATT_LOW_VOLT'),
            'low_mah': self._get_param('BATT_LOW_MAH'),
            'crit_voltage': self._get_param('BATT_CRT_VOLT'),
            'crit_mah': self._get_param('BATT_CRT_MAH')
        }

    def _check_gps_failsafe(self) -> dict:
        """Check GPS failsafe status."""
        return {
            'enabled': self._get_param('FS_GPS_ENABLE'),
            'timeout': self._get_param('GPS_FS_TIMEOUT')
        }

    def _check_rc_failsafe(self) -> dict:
        """Check RC failsafe status."""
        return {
            'enabled': self._get_param('FS_THR_ENABLE'),
            'throttle_value': self._get_param('FS_THR_VALUE'),
            'timeout': self._get_param('RC_FS_TIMEOUT')
        }

    def _check_gcs_failsafe(self) -> dict:
        """Check GCS failsafe status."""
        return {
            'enabled': self._get_param('FS_GCS_ENABLE'),
            'timeout': self._get_param('FS_GCS_TIMEOUT')
        }

    # ========== BATTERY FAILSAFE ==========

    def set_battery_failsafe(self, action: str, low_voltage: float = None,
                             crit_voltage: float = None) -> tuple[bool, str]:
        """Configure battery failsafe.

        action: none, land, rtl, smartrtl, terminate
        low_voltage: Low battery voltage threshold
        crit_voltage: Critical battery voltage threshold
        """
        action_map = {
            'none': 0, 'land': 1, 'rtl': 2, 'smartrtl': 3,
            'smartrtl_land': 4, 'terminate': 5
        }

        act = action_map.get(action.lower())
        if act is None:
            return False, f"unknown action: {action}"

        ok, msg = self._set_param('BATT_FS_LOW_ACT', act)
        if not ok:
            return ok, msg

        if low_voltage is not None:
            self._set_param('BATT_LOW_VOLT', low_voltage)
        if crit_voltage is not None:
            self._set_param('BATT_CRT_VOLT', crit_voltage)

        return True, "ok"

    # ========== RC FAILSAFE ==========

    def set_rc_failsafe(self, action: str, throttle_value: int = None,
                        timeout: float = None) -> tuple[bool, str]:
        """Configure RC failsafe.

        action: none, land, rtl, smartrtl, continue
        throttle_value: PWM value that triggers failsafe (default 975)
        timeout: Seconds of RC loss before triggering
        """
        action_map = {
            'none': 0, 'land': 1, 'rtl': 2, 'smartrtl': 3,
            'smartrtl_land': 4, 'terminate': 5, 'continue': 6
        }

        act = action_map.get(action.lower())
        if act is None:
            return False, f"unknown action: {action}"

        ok, msg = self._set_param('FS_THR_ENABLE', act)
        if not ok:
            return ok, msg

        if throttle_value is not None:
            self._set_param('FS_THR_VALUE', throttle_value)
        if timeout is not None:
            self._set_param('RC_FS_TIMEOUT', timeout)

        return True, "ok"

    # ========== GCS FAILSAFE ==========

    def set_gcs_failsafe(self, action: str, timeout: float = None) -> tuple[bool, str]:
        """Configure GCS failsafe.

        action: none, rtl, continue, smartrtl, land
        timeout: Seconds of GCS loss before triggering
        """
        action_map = {
            'none': 0, 'rtl': 1, 'continue': 2, 'smartrtl': 3,
            'smartrtl_land': 4, 'land': 5
        }

        act = action_map.get(action.lower())
        if act is None:
            return False, f"unknown action: {action}"

        ok, msg = self._set_param('FS_GCS_ENABLE', act)
        if not ok:
            return ok, msg

        if timeout is not None:
            self._set_param('FS_GCS_TIMEOUT', timeout)

        return True, "ok"

    # ========== EKF FAILSAFE ==========

    def set_ekf_failsafe(self, action: str, thresh: float = None) -> tuple[bool, str]:
        """Configure EKF failsafe.

        action: none, land, althold
        thresh: EKF variance threshold
        """
        action_map = {'none': 0, 'land': 1, 'althold': 2}

        act = action_map.get(action.lower())
        if act is None:
            return False, f"unknown action: {action}"

        ok, msg = self._set_param('FS_EKF_ACTION', act)
        if not ok:
            return ok, msg

        if thresh is not None:
            self._set_param('FS_EKF_THRESH', thresh)

        return True, "ok"

    # ========== CRASH CHECK ==========

    def set_crash_check(self, enabled: bool) -> tuple[bool, str]:
        """Enable/disable crash check (auto-disarm on crash)."""
        return self._set_param('FS_CRASH_CHECK', 1 if enabled else 0)

    # ========== VIBRATION FAILSAFE ==========

    def set_vibe_failsafe(self, enabled: bool, thresh: float = None) -> tuple[bool, str]:
        """Enable/disable vibration failsafe."""
        ok, msg = self._set_param('FS_VIBE_ENABLE', 1 if enabled else 0)
        if ok and thresh is not None:
            self._set_param('VIBE_COMP_MAX', thresh)
        return ok, msg

    # ========== GET ALL CONFIG ==========

    def get_all_config(self) -> dict:
        """Get all failsafe configuration."""
        params = [
            # Battery
            'BATT_FS_LOW_ACT', 'BATT_FS_CRT_ACT', 'BATT_LOW_VOLT', 'BATT_CRT_VOLT',
            'BATT_LOW_MAH', 'BATT_CRT_MAH',
            # RC
            'FS_THR_ENABLE', 'FS_THR_VALUE', 'RC_FS_TIMEOUT',
            # GCS
            'FS_GCS_ENABLE', 'FS_GCS_TIMEOUT',
            # EKF
            'FS_EKF_ACTION', 'FS_EKF_THRESH',
            # GPS
            'FS_GPS_ENABLE',
            # Crash
            'FS_CRASH_CHECK',
            # Vibration
            'FS_VIBE_ENABLE',
            # Geofence
            'FENCE_ENABLE', 'FENCE_ACTION'
        ]

        config = {}
        for p in params:
            val = self._get_param(p)
            if val is not None:
                config[p] = val

        return config

    # ========== PRESETS ==========

    def apply_safe_preset(self) -> list[tuple[str, bool]]:
        """Apply safe failsafe preset (recommended for beginners)."""
        results = []

        # Battery: RTL on low, Land on critical
        results.append(('battery_low', self.set_battery_failsafe('rtl', low_voltage=10.5)[0]))
        results.append(('battery_crit', self._set_param('BATT_FS_CRT_ACT', 1)[0]))  # Land

        # RC: Smart RTL
        results.append(('rc', self.set_rc_failsafe('smartrtl', throttle_value=975)[0]))

        # GCS: RTL after 5s
        results.append(('gcs', self.set_gcs_failsafe('rtl', timeout=5)[0]))

        # EKF: Land
        results.append(('ekf', self.set_ekf_failsafe('land')[0]))

        # Crash check: enabled
        results.append(('crash', self.set_crash_check(True)[0]))

        return results

    def apply_minimal_preset(self) -> list[tuple[str, bool]]:
        """Apply minimal failsafe preset (experienced pilots)."""
        results = []

        # Only critical battery failsafe
        results.append(('battery', self._set_param('BATT_FS_LOW_ACT', 0)[0]))
        results.append(('battery_crit', self._set_param('BATT_FS_CRT_ACT', 1)[0]))

        # RC: Continue mission
        results.append(('rc', self.set_rc_failsafe('continue')[0]))

        # GCS: Continue
        results.append(('gcs', self.set_gcs_failsafe('continue')[0]))

        return results

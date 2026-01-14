"""Parameter management for MAVLink drones."""
from __future__ import annotations
import time
from pymavlink import mavutil


class ParamManager:
    """Handles parameter read/write operations."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav
        self.timeout = 10.0
        self._cache: dict[str, float] = {}

    def get(self, name: str) -> float | None:
        """Get a single parameter value."""
        name = name.upper()

        # Request parameter
        self.mav.mav.param_request_read_send(
            self.mav.target_system,
            self.mav.target_component,
            name.encode('utf-8'),
            -1
        )

        start = time.time()
        while time.time() - start < self.timeout:
            msg = self.mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
            if msg and msg.param_id.rstrip('\x00').upper() == name:
                self._cache[name] = msg.param_value
                return msg.param_value

        return None

    def set(self, name: str, value: float) -> tuple[bool, str]:
        """Set a parameter value."""
        name = name.upper()

        # Determine param type from current value or default to float
        current = self.get(name)
        if current is None:
            param_type = mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        else:
            # Check if it looks like an integer
            if current == int(current) and abs(current) < 2**31:
                param_type = mavutil.mavlink.MAV_PARAM_TYPE_INT32
            else:
                param_type = mavutil.mavlink.MAV_PARAM_TYPE_REAL32

        self.mav.mav.param_set_send(
            self.mav.target_system,
            self.mav.target_component,
            name.encode('utf-8'),
            value,
            param_type
        )

        # Wait for confirmation
        start = time.time()
        while time.time() - start < self.timeout:
            msg = self.mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
            if msg and msg.param_id.rstrip('\x00').upper() == name:
                if abs(msg.param_value - value) < 0.0001:
                    self._cache[name] = value
                    return True, "ok"
                else:
                    return False, f"value mismatch: sent {value}, got {msg.param_value}"

        return False, "timeout"

    def list(self, pattern: str | None = None) -> dict[str, float]:
        """List all parameters, optionally filtered by pattern."""
        # Request all parameters
        self.mav.mav.param_request_list_send(
            self.mav.target_system,
            self.mav.target_component
        )

        params = {}
        last_recv = time.time()
        expected = None

        while time.time() - last_recv < 3:  # 3s timeout after last received
            msg = self.mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
            if msg:
                last_recv = time.time()
                name = msg.param_id.rstrip('\x00')
                params[name] = msg.param_value

                if expected is None:
                    expected = msg.param_count

                # Check if we got all
                if expected and len(params) >= expected:
                    break

        # Filter by pattern if specified
        if pattern:
            pattern = pattern.upper()
            if '*' in pattern:
                import fnmatch
                params = {k: v for k, v in params.items()
                         if fnmatch.fnmatch(k.upper(), pattern)}
            else:
                params = {k: v for k, v in params.items()
                         if pattern in k.upper()}

        self._cache.update(params)
        return params

    def save(self, path: str) -> int:
        """Save all parameters to file."""
        params = self.list()
        with open(path, 'w') as f:
            for name, value in sorted(params.items()):
                f.write(f"{name}={value}\n")
        return len(params)

    def load(self, path: str, dry_run: bool = False) -> list[tuple[str, float, bool]]:
        """Load parameters from file. Returns list of (name, value, success)."""
        results = []
        with open(path, 'r') as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                if '=' not in line:
                    continue

                name, value_str = line.split('=', 1)
                name = name.strip()
                try:
                    value = float(value_str.strip())
                except ValueError:
                    continue

                if dry_run:
                    results.append((name, value, True))
                else:
                    ok, _ = self.set(name, value)
                    results.append((name, value, ok))

        return results

    def reset_all(self) -> tuple[bool, str]:
        """Reset all parameters to defaults."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE,
            0, 2, 0, 0, 0, 0, 0, 0  # param1=2 means reset
        )

        msg = self.mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=self.timeout)
        if msg and msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            self._cache.clear()
            return True, "ok"
        return False, "failed"

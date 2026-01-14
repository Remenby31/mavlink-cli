"""Connection management for MAVLink vehicles."""
from __future__ import annotations
import time
from pathlib import Path
from pymavlink import mavutil

# Default connection settings
DEFAULT_BAUD = 57600
DEFAULT_UDP_PORT = 14550
HEARTBEAT_TIMEOUT = 5.0

# Config file for persistent connection
CONFIG_DIR = Path.home() / ".config" / "mav"
CONN_FILE = CONFIG_DIR / "connection"


def save_connection(conn_str: str) -> None:
    """Save connection string for reuse."""
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    CONN_FILE.write_text(conn_str)


def load_connection() -> str | None:
    """Load saved connection string."""
    if CONN_FILE.exists():
        return CONN_FILE.read_text().strip()
    return None


def clear_connection() -> None:
    """Clear saved connection."""
    if CONN_FILE.exists():
        CONN_FILE.unlink()


def parse_conn_string(target: str) -> str:
    """Parse connection target to mavutil format.

    Accepts:
        /dev/ttyUSB0          -> serial:/dev/ttyUSB0:57600
        /dev/ttyUSB0:115200   -> serial:/dev/ttyUSB0:115200
        udp:14550             -> udpin:0.0.0.0:14550
        udp:192.168.1.1:14550 -> udpout:192.168.1.1:14550
        tcp:192.168.1.1:5760  -> tcp:192.168.1.1:5760
        sitl                  -> udpin:0.0.0.0:14550
    """
    target = target.strip()

    # SITL shortcut
    if target.lower() == "sitl":
        return f"udpin:0.0.0.0:{DEFAULT_UDP_PORT}"

    # Already formatted
    if target.startswith(("serial:", "udpin:", "udpout:", "tcp:")):
        return target

    # Serial port
    if target.startswith("/dev/") or target.startswith("COM"):
        parts = target.split(":")
        port = parts[0]
        baud = parts[1] if len(parts) > 1 else str(DEFAULT_BAUD)
        return f"{port},{baud}"

    # UDP
    if target.startswith("udp:"):
        addr = target[4:]
        if ":" in addr and not addr.startswith("0.0.0.0"):
            # Remote address specified -> udpout
            return f"udpout:{addr}"
        else:
            # Local port only -> udpin
            port = addr.split(":")[-1] if ":" in addr else addr
            return f"udpin:0.0.0.0:{port}"

    # TCP
    if target.startswith("tcp:"):
        return target

    # Bare port number -> UDP listen
    if target.isdigit():
        return f"udpin:0.0.0.0:{target}"

    # Assume serial if path-like
    if "/" in target or "\\" in target:
        return f"{target},{DEFAULT_BAUD}"

    return target


def request_data_streams(mav: mavutil.mavlink_connection, rate: int = 4) -> None:
    """Request data streams from vehicle.

    rate: Messages per second for each stream.
    """
    # Stream IDs for ArduPilot
    streams = [
        (mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS, rate),
        (mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, rate),
        (mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, rate),
        (mavutil.mavlink.MAV_DATA_STREAM_POSITION, rate),
        (mavutil.mavlink.MAV_DATA_STREAM_EXTRA1, rate),  # Attitude
        (mavutil.mavlink.MAV_DATA_STREAM_EXTRA2, rate),  # VFR_HUD
        (mavutil.mavlink.MAV_DATA_STREAM_EXTRA3, rate),  # AHRS, etc.
    ]

    for stream_id, stream_rate in streams:
        mav.mav.request_data_stream_send(
            mav.target_system,
            mav.target_component,
            stream_id,
            stream_rate,
            1  # Start
        )


def connect(target: str | None = None, timeout: float = HEARTBEAT_TIMEOUT,
            request_streams: bool = True) -> mavutil.mavlink_connection:
    """Connect to MAVLink vehicle.

    Args:
        target: Connection string (see parse_conn_string). Uses saved if None.
        timeout: Heartbeat wait timeout in seconds.
        request_streams: Request telemetry streams after connecting.

    Returns:
        mavutil connection object

    Raises:
        ConnectionError: If connection fails or no heartbeat received.
    """
    if target is None:
        target = load_connection()
        if target is None:
            raise ConnectionError("No connection specified and no saved connection found")

    conn_str = parse_conn_string(target)

    try:
        mav = mavutil.mavlink_connection(conn_str)
    except Exception as e:
        raise ConnectionError(f"Failed to open {conn_str}: {e}")

    # Wait for heartbeat
    msg = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=timeout)
    if msg is None:
        mav.close()
        raise ConnectionError(f"No heartbeat from {conn_str} (timeout {timeout}s)")

    # Request data streams
    if request_streams:
        request_data_streams(mav)
        # Brief wait for streams to start
        time.sleep(0.2)

    # Save successful connection
    save_connection(target)

    return mav


def get_vehicle_info(mav: mavutil.mavlink_connection) -> dict:
    """Get basic vehicle info from last heartbeat."""
    if mav.messages.get('HEARTBEAT') is None:
        mav.recv_match(type='HEARTBEAT', blocking=True, timeout=2)

    hb = mav.messages.get('HEARTBEAT')
    if hb is None:
        return {}

    # Map type to string
    type_map = {
        0: "generic", 1: "fixed_wing", 2: "quadrotor", 3: "coaxial",
        4: "helicopter", 5: "antenna", 6: "gcs", 10: "ground_rover",
        11: "surface_boat", 12: "submarine", 13: "hexarotor", 14: "octorotor",
        15: "tricopter", 19: "vtol_tailsitter", 20: "vtol_tiltrotor",
        21: "vtol_fixedrotor", 22: "vtol_tailsitter_duorotor"
    }

    autopilot_map = {
        0: "generic", 3: "ardupilot", 4: "openpilot", 8: "invalid",
        12: "px4", 13: "smaccmpilot", 14: "autoquad", 15: "armazila"
    }

    return {
        "type": type_map.get(hb.type, f"unknown({hb.type})"),
        "autopilot": autopilot_map.get(hb.autopilot, f"unknown({hb.autopilot})"),
        "base_mode": hb.base_mode,
        "custom_mode": hb.custom_mode,
        "system_status": hb.system_status,
        "sysid": mav.target_system,
        "compid": mav.target_component,
    }

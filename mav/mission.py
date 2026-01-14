"""Mission management for MAVLink drones."""
from __future__ import annotations
import json
import time
from pathlib import Path
from pymavlink import mavutil


class MissionManager:
    """Handles mission upload/download/control."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav
        self.timeout = 10.0

    def download(self) -> list[dict]:
        """Download mission from vehicle."""
        # Request mission count
        self.mav.mav.mission_request_list_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION
        )

        msg = self.mav.recv_match(type='MISSION_COUNT', blocking=True, timeout=self.timeout)
        if not msg:
            raise TimeoutError("No MISSION_COUNT received")

        count = msg.count
        if count == 0:
            return []

        items = []
        for i in range(count):
            self.mav.mav.mission_request_int_send(
                self.mav.target_system,
                self.mav.target_component,
                i,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION
            )

            msg = self.mav.recv_match(type='MISSION_ITEM_INT', blocking=True, timeout=self.timeout)
            if not msg:
                raise TimeoutError(f"No MISSION_ITEM_INT for item {i}")

            items.append({
                'seq': msg.seq,
                'frame': msg.frame,
                'command': msg.command,
                'current': msg.current,
                'autocontinue': msg.autocontinue,
                'param1': msg.param1,
                'param2': msg.param2,
                'param3': msg.param3,
                'param4': msg.param4,
                'lat': msg.x / 1e7 if msg.x != 0 else 0,
                'lon': msg.y / 1e7 if msg.y != 0 else 0,
                'alt': msg.z
            })

        # Send ack
        self.mav.mav.mission_ack_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_ACCEPTED,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION
        )

        return items

    def upload(self, items: list[dict]) -> tuple[bool, str]:
        """Upload mission to vehicle."""
        count = len(items)

        # Send count
        self.mav.mav.mission_count_send(
            self.mav.target_system,
            self.mav.target_component,
            count,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION
        )

        # Wait for requests and send items
        sent = set()
        start = time.time()

        while len(sent) < count and time.time() - start < self.timeout * count:
            msg = self.mav.recv_match(
                type=['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'],
                blocking=True, timeout=2
            )

            if not msg:
                continue

            if msg.get_type() == 'MISSION_ACK':
                if msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    return True, "ok"
                else:
                    return False, f"rejected: {msg.type}"

            seq = msg.seq
            if seq >= count:
                continue

            item = items[seq]
            self.mav.mav.mission_item_int_send(
                self.mav.target_system,
                self.mav.target_component,
                seq,
                item.get('frame', mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT),
                item.get('command', mavutil.mavlink.MAV_CMD_NAV_WAYPOINT),
                1 if seq == 0 else 0,  # current
                item.get('autocontinue', 1),
                item.get('param1', 0),
                item.get('param2', 0),
                item.get('param3', 0),
                item.get('param4', 0),
                int(item.get('lat', 0) * 1e7),
                int(item.get('lon', 0) * 1e7),
                item.get('alt', 0),
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION
            )
            sent.add(seq)

        return False, "timeout"

    def clear(self) -> tuple[bool, str]:
        """Clear all missions from vehicle."""
        self.mav.mav.mission_clear_all_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION
        )

        msg = self.mav.recv_match(type='MISSION_ACK', blocking=True, timeout=self.timeout)
        if msg and msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
            return True, "ok"
        return False, "failed"

    def start(self) -> tuple[bool, str]:
        """Start mission (set AUTO mode and arm if needed)."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_MISSION_START,
            0, 0, 0, 0, 0, 0, 0, 0
        )

        msg = self.mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=self.timeout)
        if msg and msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return True, "ok"
        return False, msg.result if msg else "timeout"

    def set_current(self, seq: int) -> tuple[bool, str]:
        """Set current mission item."""
        self.mav.mav.mission_set_current_send(
            self.mav.target_system,
            self.mav.target_component,
            seq
        )

        msg = self.mav.recv_match(type='MISSION_CURRENT', blocking=True, timeout=self.timeout)
        if msg and msg.seq == seq:
            return True, "ok"
        return False, "failed"

    def get_current(self) -> int:
        """Get current mission item index."""
        self.mav.recv_match(type='MISSION_CURRENT', blocking=True, timeout=2)
        msg = self.mav.messages.get('MISSION_CURRENT')
        return msg.seq if msg else -1

    def save(self, items: list[dict], path: str) -> None:
        """Save mission to JSON file."""
        Path(path).write_text(json.dumps(items, indent=2))

    def load(self, path: str) -> list[dict]:
        """Load mission from JSON file."""
        return json.loads(Path(path).read_text())


def waypoint(lat: float, lon: float, alt: float, **kwargs) -> dict:
    """Create a waypoint mission item."""
    return {
        'command': mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
        'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        'lat': lat,
        'lon': lon,
        'alt': alt,
        'autocontinue': 1,
        **kwargs
    }


def takeoff_item(alt: float) -> dict:
    """Create a takeoff mission item."""
    return {
        'command': mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        'lat': 0,
        'lon': 0,
        'alt': alt,
        'autocontinue': 1
    }


def land_item(lat: float = 0, lon: float = 0) -> dict:
    """Create a land mission item."""
    return {
        'command': mavutil.mavlink.MAV_CMD_NAV_LAND,
        'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        'lat': lat,
        'lon': lon,
        'alt': 0,
        'autocontinue': 1
    }


def rtl_item() -> dict:
    """Create a RTL mission item."""
    return {
        'command': mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
        'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        'lat': 0,
        'lon': 0,
        'alt': 0,
        'autocontinue': 1
    }


def loiter_item(lat: float, lon: float, alt: float, radius: float = 0, turns: int = 0) -> dict:
    """Create a loiter mission item."""
    if turns > 0:
        return {
            'command': mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
            'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            'param1': turns,
            'param3': radius,
            'lat': lat,
            'lon': lon,
            'alt': alt,
            'autocontinue': 1
        }
    return {
        'command': mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM,
        'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        'param3': radius,
        'lat': lat,
        'lon': lon,
        'alt': alt,
        'autocontinue': 1
    }

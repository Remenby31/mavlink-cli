"""Rally points management for MAVLink drones."""
from __future__ import annotations
import json
import time
from pathlib import Path
from pymavlink import mavutil


class Rally:
    """Rally point operations."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav
        self.timeout = 10.0

    # ========== DOWNLOAD ==========

    def download(self) -> list[dict]:
        """Download rally points from vehicle."""
        self.mav.mav.mission_request_list_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_TYPE_RALLY
        )

        msg = self.mav.recv_match(type='MISSION_COUNT', blocking=True, timeout=self.timeout)
        if not msg or msg.mission_type != mavutil.mavlink.MAV_MISSION_TYPE_RALLY:
            return []

        count = msg.count
        if count == 0:
            return []

        items = []
        for i in range(count):
            self.mav.mav.mission_request_int_send(
                self.mav.target_system,
                self.mav.target_component,
                i,
                mavutil.mavlink.MAV_MISSION_TYPE_RALLY
            )

            msg = self.mav.recv_match(type='MISSION_ITEM_INT', blocking=True, timeout=self.timeout)
            if not msg:
                break

            items.append({
                'seq': msg.seq,
                'lat': msg.x / 1e7,
                'lon': msg.y / 1e7,
                'alt': msg.z,
                'break_alt': msg.param1 if hasattr(msg, 'param1') else None,
                'land_dir': msg.param4 if hasattr(msg, 'param4') else None
            })

        # Send ack
        self.mav.mav.mission_ack_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_ACCEPTED,
            mavutil.mavlink.MAV_MISSION_TYPE_RALLY
        )

        return items

    # ========== UPLOAD ==========

    def upload(self, items: list[dict]) -> tuple[bool, str]:
        """Upload rally points to vehicle."""
        count = len(items)

        self.mav.mav.mission_count_send(
            self.mav.target_system,
            self.mav.target_component,
            count,
            mavutil.mavlink.MAV_MISSION_TYPE_RALLY
        )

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
                return False, f"rejected: {msg.type}"

            seq = msg.seq
            if seq >= count:
                continue

            item = items[seq]
            self.mav.mav.mission_item_int_send(
                self.mav.target_system,
                self.mav.target_component,
                seq,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT,
                0, 0,  # current, autocontinue
                item.get('break_alt', 0),
                0, 0,
                item.get('land_dir', 0),
                int(item['lat'] * 1e7),
                int(item['lon'] * 1e7),
                item['alt'],
                mavutil.mavlink.MAV_MISSION_TYPE_RALLY
            )
            sent.add(seq)

        return False, "timeout"

    # ========== CLEAR ==========

    def clear(self) -> tuple[bool, str]:
        """Clear rally points from vehicle."""
        self.mav.mav.mission_clear_all_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_TYPE_RALLY
        )

        msg = self.mav.recv_match(type='MISSION_ACK', blocking=True, timeout=self.timeout)
        if msg and msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
            return True, "ok"
        return False, "failed"

    # ========== FILE I/O ==========

    def save(self, items: list[dict], path: str) -> None:
        """Save rally points to JSON file."""
        Path(path).write_text(json.dumps(items, indent=2))

    def load(self, path: str) -> list[dict]:
        """Load rally points from JSON file."""
        return json.loads(Path(path).read_text())

    # ========== HELPERS ==========

    def create_point(self, lat: float, lon: float, alt: float,
                     break_alt: float = 0, land_dir: float = 0) -> dict:
        """Create a rally point.

        lat, lon: Position
        alt: Altitude (relative to home)
        break_alt: Break altitude for approach
        land_dir: Landing approach heading
        """
        return {
            'lat': lat,
            'lon': lon,
            'alt': alt,
            'break_alt': break_alt,
            'land_dir': land_dir
        }

    def count(self) -> int:
        """Get number of rally points on vehicle."""
        points = self.download()
        return len(points)

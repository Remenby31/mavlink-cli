"""Geofence management for MAVLink drones."""
from __future__ import annotations
import json
import time
from pathlib import Path
from pymavlink import mavutil


class Geofence:
    """Geofence operations."""

    def __init__(self, mav: mavutil.mavlink_connection):
        self.mav = mav
        self.timeout = 10.0

    # ========== DOWNLOAD ==========

    def download(self) -> list[dict]:
        """Download geofence from vehicle."""
        self.mav.mav.mission_request_list_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_TYPE_FENCE
        )

        msg = self.mav.recv_match(type='MISSION_COUNT', blocking=True, timeout=self.timeout)
        if not msg or msg.mission_type != mavutil.mavlink.MAV_MISSION_TYPE_FENCE:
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
                mavutil.mavlink.MAV_MISSION_TYPE_FENCE
            )

            msg = self.mav.recv_match(type='MISSION_ITEM_INT', blocking=True, timeout=self.timeout)
            if not msg:
                break

            item = {
                'seq': msg.seq,
                'type': self._fence_type_name(msg.command),
                'command': msg.command,
            }

            # Add relevant fields based on type
            if msg.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION:
                item['vertex_count'] = int(msg.param1)
                item['lat'] = msg.x / 1e7
                item['lon'] = msg.y / 1e7
            elif msg.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION:
                item['vertex_count'] = int(msg.param1)
                item['lat'] = msg.x / 1e7
                item['lon'] = msg.y / 1e7
            elif msg.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION:
                item['radius'] = msg.param1
                item['lat'] = msg.x / 1e7
                item['lon'] = msg.y / 1e7
            elif msg.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION:
                item['radius'] = msg.param1
                item['lat'] = msg.x / 1e7
                item['lon'] = msg.y / 1e7
            elif msg.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT:
                item['lat'] = msg.x / 1e7
                item['lon'] = msg.y / 1e7
                item['alt'] = msg.z

            items.append(item)

        # Send ack
        self.mav.mav.mission_ack_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_ACCEPTED,
            mavutil.mavlink.MAV_MISSION_TYPE_FENCE
        )

        return items

    def _fence_type_name(self, cmd: int) -> str:
        """Get human-readable fence type name."""
        names = {
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION: 'polygon_include',
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION: 'polygon_exclude',
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION: 'circle_include',
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION: 'circle_exclude',
            mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT: 'return_point',
        }
        return names.get(cmd, f'unknown_{cmd}')

    # ========== UPLOAD ==========

    def upload(self, items: list[dict]) -> tuple[bool, str]:
        """Upload geofence to vehicle."""
        count = len(items)

        self.mav.mav.mission_count_send(
            self.mav.target_system,
            self.mav.target_component,
            count,
            mavutil.mavlink.MAV_MISSION_TYPE_FENCE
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
            self._send_fence_item(seq, item)
            sent.add(seq)

        return False, "timeout"

    def _send_fence_item(self, seq: int, item: dict):
        """Send a single fence item."""
        cmd = item.get('command', self._type_to_cmd(item.get('type', '')))

        # Default values
        p1, p2, p3, p4 = 0, 0, 0, 0
        x, y, z = 0, 0, 0

        if cmd in (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                   mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION):
            p1 = item.get('vertex_count', 4)
            x = int(item.get('lat', 0) * 1e7)
            y = int(item.get('lon', 0) * 1e7)
        elif cmd in (mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
                     mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION):
            p1 = item.get('radius', 100)
            x = int(item.get('lat', 0) * 1e7)
            y = int(item.get('lon', 0) * 1e7)
        elif cmd == mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT:
            x = int(item.get('lat', 0) * 1e7)
            y = int(item.get('lon', 0) * 1e7)
            z = item.get('alt', 0)

        self.mav.mav.mission_item_int_send(
            self.mav.target_system,
            self.mav.target_component,
            seq,
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            cmd,
            0, 0,  # current, autocontinue
            p1, p2, p3, p4,
            x, y, z,
            mavutil.mavlink.MAV_MISSION_TYPE_FENCE
        )

    def _type_to_cmd(self, fence_type: str) -> int:
        """Convert fence type name to MAV_CMD."""
        types = {
            'polygon_include': mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            'polygon_exclude': mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
            'circle_include': mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
            'circle_exclude': mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            'return_point': mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT,
        }
        return types.get(fence_type, 0)

    # ========== CLEAR ==========

    def clear(self) -> tuple[bool, str]:
        """Clear geofence from vehicle."""
        self.mav.mav.mission_clear_all_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_MISSION_TYPE_FENCE
        )

        msg = self.mav.recv_match(type='MISSION_ACK', blocking=True, timeout=self.timeout)
        if msg and msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
            return True, "ok"
        return False, "failed"

    # ========== ENABLE/DISABLE ==========

    def enable(self) -> tuple[bool, str]:
        """Enable geofence."""
        return self._set_fence_enable(1)

    def disable(self) -> tuple[bool, str]:
        """Disable geofence."""
        return self._set_fence_enable(0)

    def _set_fence_enable(self, enable: int) -> tuple[bool, str]:
        """Set FENCE_ENABLE parameter."""
        from . import params as params_mod
        pm = params_mod.ParamManager(self.mav)
        return pm.set('FENCE_ENABLE', enable)

    def get_status(self) -> dict:
        """Get geofence status."""
        msg = self.mav.recv_match(type='FENCE_STATUS', blocking=True, timeout=2)
        if not msg:
            return {}
        return {
            'breach_status': msg.breach_status,
            'breach_count': msg.breach_count,
            'breach_type': msg.breach_type,
            'breach_time': msg.breach_time
        }

    # ========== FILE I/O ==========

    def save(self, items: list[dict], path: str) -> None:
        """Save geofence to JSON file."""
        Path(path).write_text(json.dumps(items, indent=2))

    def load(self, path: str) -> list[dict]:
        """Load geofence from JSON file."""
        return json.loads(Path(path).read_text())

    # ========== HELPERS ==========

    def create_circle_include(self, lat: float, lon: float, radius: float) -> dict:
        """Create circular inclusion fence."""
        return {
            'type': 'circle_include',
            'command': mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
            'lat': lat,
            'lon': lon,
            'radius': radius
        }

    def create_circle_exclude(self, lat: float, lon: float, radius: float) -> dict:
        """Create circular exclusion fence."""
        return {
            'type': 'circle_exclude',
            'command': mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            'lat': lat,
            'lon': lon,
            'radius': radius
        }

    def create_polygon_include(self, vertices: list[tuple[float, float]]) -> list[dict]:
        """Create polygon inclusion fence from list of (lat, lon) tuples."""
        items = []
        for lat, lon in vertices:
            items.append({
                'type': 'polygon_include',
                'command': mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                'vertex_count': len(vertices),
                'lat': lat,
                'lon': lon
            })
        return items

    def create_polygon_exclude(self, vertices: list[tuple[float, float]]) -> list[dict]:
        """Create polygon exclusion fence from list of (lat, lon) tuples."""
        items = []
        for lat, lon in vertices:
            items.append({
                'type': 'polygon_exclude',
                'command': mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
                'vertex_count': len(vertices),
                'lat': lat,
                'lon': lon
            })
        return items

    def create_return_point(self, lat: float, lon: float, alt: float) -> dict:
        """Create fence return point."""
        return {
            'type': 'return_point',
            'command': mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT,
            'lat': lat,
            'lon': lon,
            'alt': alt
        }

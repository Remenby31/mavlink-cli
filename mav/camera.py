"""Camera and gimbal control for MAVLink drones."""
from __future__ import annotations
import time
from pymavlink import mavutil


class Camera:
    """Camera and gimbal operations."""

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

    # ========== CAMERA TRIGGER ==========

    def trigger(self) -> tuple[bool, str]:
        """Trigger camera shutter."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_DIGICAM_CONTROL,
            p5=1  # Trigger
        )

    def trigger_distance(self, distance: float) -> tuple[bool, str]:
        """Set distance interval for camera triggering (meters)."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_CAM_TRIGG_DIST,
            p1=distance
        )

    def trigger_interval(self, interval: float, count: int = 0) -> tuple[bool, str]:
        """Set time interval for camera triggering.

        interval: Seconds between triggers.
        count: Number of images (0 = unlimited).
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_CAM_TRIGG_INTERVAL,
            p1=interval,
            p2=count
        )

    def trigger_stop(self) -> tuple[bool, str]:
        """Stop camera triggering."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_CAM_TRIGG_DIST,
            p1=0
        )

    # ========== CAMERA CONTROL ==========

    def start_video(self) -> tuple[bool, str]:
        """Start video recording."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_VIDEO_START_CAPTURE,
            p1=0  # Camera ID (0 = all)
        )

    def stop_video(self) -> tuple[bool, str]:
        """Stop video recording."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_VIDEO_STOP_CAPTURE,
            p1=0
        )

    def take_photo(self, interval: float = 0, count: int = 1) -> tuple[bool, str]:
        """Take one or more photos.

        interval: Seconds between photos if count > 1.
        count: Number of photos to take.
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_IMAGE_START_CAPTURE,
            p1=0,        # Camera ID
            p2=interval,
            p3=count
        )

    def stop_photo(self) -> tuple[bool, str]:
        """Stop photo capture sequence."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_IMAGE_STOP_CAPTURE,
            p1=0
        )

    # ========== CAMERA INFO ==========

    def get_camera_info(self) -> dict:
        """Get camera information."""
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0, 259, 0, 0, 0, 0, 0, 0  # CAMERA_INFORMATION
        )
        msg = self.mav.recv_match(type='CAMERA_INFORMATION', blocking=True, timeout=5)
        if not msg:
            return {}
        return {
            'vendor_name': msg.vendor_name.decode().rstrip('\x00'),
            'model_name': msg.model_name.decode().rstrip('\x00'),
            'firmware_version': msg.firmware_version,
            'focal_length': round(msg.focal_length, 2),
            'sensor_size_h': round(msg.sensor_size_h, 1),
            'sensor_size_v': round(msg.sensor_size_v, 1),
            'resolution_h': msg.resolution_h,
            'resolution_v': msg.resolution_v,
            'flags': msg.flags
        }

    def get_camera_settings(self) -> dict:
        """Get current camera settings."""
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0, 260, 0, 0, 0, 0, 0, 0  # CAMERA_SETTINGS
        )
        msg = self.mav.recv_match(type='CAMERA_SETTINGS', blocking=True, timeout=5)
        if not msg:
            return {}
        mode_names = {1: "image", 2: "video", 3: "image_survey"}
        return {
            'mode': mode_names.get(msg.mode_id, f"mode_{msg.mode_id}"),
            'zoom_level': round(msg.zoomLevel, 2) if hasattr(msg, 'zoomLevel') else None,
            'focus_level': round(msg.focusLevel, 2) if hasattr(msg, 'focusLevel') else None
        }

    def get_storage_info(self) -> dict:
        """Get camera storage information."""
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0, 261, 0, 0, 0, 0, 0, 0  # STORAGE_INFORMATION
        )
        msg = self.mav.recv_match(type='STORAGE_INFORMATION', blocking=True, timeout=5)
        if not msg:
            return {}
        status_names = {0: "not_supported", 1: "unformatted", 2: "ready", 3: "not_present"}
        return {
            'storage_id': msg.storage_id,
            'storage_count': msg.storage_count,
            'status': status_names.get(msg.status, f"status_{msg.status}"),
            'total_capacity': round(msg.total_capacity, 2),  # MiB
            'used_capacity': round(msg.used_capacity, 2),
            'available_capacity': round(msg.available_capacity, 2),
            'read_speed': round(msg.read_speed, 1),
            'write_speed': round(msg.write_speed, 1)
        }

    def get_capture_status(self) -> dict:
        """Get current capture status."""
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0, 262, 0, 0, 0, 0, 0, 0  # CAMERA_CAPTURE_STATUS
        )
        msg = self.mav.recv_match(type='CAMERA_CAPTURE_STATUS', blocking=True, timeout=5)
        if not msg:
            return {}
        return {
            'image_status': msg.image_status,
            'video_status': msg.video_status,
            'image_interval': round(msg.image_interval, 2),
            'recording_time_ms': msg.recording_time_ms,
            'available_capacity': round(msg.available_capacity, 2),
            'image_count': msg.image_count
        }

    # ========== CAMERA MODE ==========

    def set_mode(self, mode: str) -> tuple[bool, str]:
        """Set camera mode: image, video, or survey."""
        mode_map = {'image': 1, 'video': 2, 'survey': 3}
        mode_id = mode_map.get(mode.lower())
        if mode_id is None:
            return False, f"unknown mode: {mode}"
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_SET_CAMERA_MODE,
            p2=mode_id
        )

    def format_storage(self, storage_id: int = 1) -> tuple[bool, str]:
        """Format camera storage."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_STORAGE_FORMAT,
            p1=storage_id,
            p2=1  # Format
        )

    # ========== GIMBAL CONTROL ==========

    def gimbal_set_angles(self, pitch: float, roll: float = 0, yaw: float = 0) -> tuple[bool, str]:
        """Set gimbal angles in degrees.

        pitch: -90 (down) to +90 (up)
        roll: -45 to +45 typically
        yaw: -180 to +180 (relative to vehicle)
        """
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
            p1=pitch,
            p2=roll,
            p3=yaw,
            p7=mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING
        )

    def gimbal_set_mode(self, mode: str) -> tuple[bool, str]:
        """Set gimbal mode.

        Modes: retract, neutral, mavlink, rc, gps (point to location)
        """
        mode_map = {
            'retract': mavutil.mavlink.MAV_MOUNT_MODE_RETRACT,
            'neutral': mavutil.mavlink.MAV_MOUNT_MODE_NEUTRAL,
            'mavlink': mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING,
            'rc': mavutil.mavlink.MAV_MOUNT_MODE_RC_TARGETING,
            'gps': mavutil.mavlink.MAV_MOUNT_MODE_GPS_POINT,
            'sysid': mavutil.mavlink.MAV_MOUNT_MODE_SYSID_TARGET,
            'home': mavutil.mavlink.MAV_MOUNT_MODE_HOME_LOCATION
        }
        mode_id = mode_map.get(mode.lower())
        if mode_id is None:
            return False, f"unknown mode: {mode}"
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONFIGURE,
            p1=mode_id
        )

    def gimbal_point_at(self, lat: float, lon: float, alt: float = 0) -> tuple[bool, str]:
        """Point gimbal at GPS location."""
        return self._send_command_long(
            mavutil.mavlink.MAV_CMD_DO_SET_ROI_LOCATION,
            p5=lat, p6=lon, p7=alt
        )

    def gimbal_center(self) -> tuple[bool, str]:
        """Center gimbal (pitch down, roll/yaw neutral)."""
        return self.gimbal_set_angles(pitch=-90, roll=0, yaw=0)

    def gimbal_forward(self) -> tuple[bool, str]:
        """Point gimbal forward (pitch level)."""
        return self.gimbal_set_angles(pitch=0, roll=0, yaw=0)

    def get_gimbal_status(self) -> dict:
        """Get gimbal status."""
        msg = self.mav.recv_match(type='MOUNT_STATUS', blocking=True, timeout=2)
        if not msg:
            return {}
        return {
            'pointing_a': round(msg.pointing_a / 100, 1),  # cdeg to deg
            'pointing_b': round(msg.pointing_b / 100, 1),
            'pointing_c': round(msg.pointing_c / 100, 1)
        }

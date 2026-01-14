#!/usr/bin/env python3
"""MAVLink CLI - Complete drone control from the command line."""
from __future__ import annotations
import sys
import time
import click
from . import conn, vehicle
from . import mission as mission_mod
from . import params as params_mod
from . import telemetry as telem_mod
from . import calibration as cal_mod
from . import camera as cam_mod
from . import geofence as fence_mod
from . import rally as rally_mod
from . import logs as logs_mod
from . import motors as motors_mod
from . import failsafe as fs_mod
from . import sensors as sensors_mod


def get_mav():
    """Get MAVLink connection."""
    try:
        return conn.connect()
    except ConnectionError as e:
        click.echo(f"error: {e}", err=True)
        sys.exit(1)


def ok_or_exit(result: tuple[bool, str], success_msg: str = None):
    """Handle command result."""
    ok, msg = result
    if ok:
        click.echo(success_msg or msg)
    else:
        click.echo(f"error: {msg}", err=True)
        sys.exit(1)


@click.group()
@click.version_option()
def main():
    """MAVLink drone CLI - Complete drone control.

    \b
    Connect:    mav connect /dev/ttyUSB0
    Status:     mav status
    Fly:        mav arm && mav takeoff 10
    """
    pass


# ============================================================
# CONNECTION
# ============================================================

@main.command()
@click.argument('target')
@click.option('--timeout', '-t', default=5.0)
def connect(target: str, timeout: float):
    """Connect to drone. Examples: /dev/ttyUSB0, udp:14550, sitl"""
    try:
        mav = conn.connect(target, timeout)
        info = conn.get_vehicle_info(mav)
        click.echo(f"connected sysid={info['sysid']} type={info['type']} autopilot={info['autopilot']}")
        mav.close()
    except ConnectionError as e:
        click.echo(f"error: {e}", err=True)
        sys.exit(1)


@main.command()
def disconnect():
    """Clear saved connection."""
    conn.clear_connection()
    click.echo("disconnected")


# ============================================================
# STATUS & TELEMETRY
# ============================================================

@main.command()
def status():
    """Get vehicle status."""
    mav = get_mav()
    v = vehicle.Vehicle(mav)
    s = v.get_status()
    mav.close()

    lines = []
    if 'armed' in s:
        lines.append(f"armed={'yes' if s['armed'] else 'no'} mode={s.get('mode', '?')}")
    if 'lat' in s:
        lines.append(f"pos={s['lat']:.6f},{s['lon']:.6f} alt={s.get('alt_rel', '?')}m hdg={s.get('hdg', '?')}°")
    if 'groundspeed' in s:
        lines.append(f"spd={s['groundspeed']}m/s climb={s.get('climb', '?')}m/s throttle={s.get('throttle', '?')}%")
    if 'bat_v' in s:
        lines.append(f"bat={s['bat_v']}V {s.get('bat_pct', '?')}%")
    if 'gps_fix' in s:
        lines.append(f"gps={s['gps_fix']}D sat={s.get('gps_sat', '?')} hdop={s.get('gps_hdop', '?')}")
    click.echo("\n".join(lines))


@main.command()
def pos():
    """Get position."""
    mav = get_mav()
    p = vehicle.Vehicle(mav).get_position()
    mav.close()
    if p:
        click.echo(f"lat={p['lat']:.7f} lon={p['lon']:.7f} alt={p['alt_rel']}m hdg={p.get('hdg', '?')}°")
    else:
        click.echo("no data", err=True)


@main.command()
def att():
    """Get attitude."""
    mav = get_mav()
    a = vehicle.Vehicle(mav).get_attitude()
    mav.close()
    if a:
        click.echo(f"roll={a['roll']}° pitch={a['pitch']}° yaw={a['yaw']}°")


@main.command()
def bat():
    """Get battery status."""
    mav = get_mav()
    b = vehicle.Vehicle(mav).get_battery()
    mav.close()
    parts = []
    if 'voltage' in b:
        parts.append(f"{b['voltage']}V")
    if b.get('remaining'):
        parts.append(f"{b['remaining']}%")
    if b.get('current'):
        parts.append(f"{b['current']}A")
    if b.get('consumed'):
        parts.append(f"{b['consumed']}mAh")
    if b.get('cells'):
        parts.append(f"cells={b['cells']}")
    click.echo(" ".join(parts) if parts else "no data")


@main.command()
def gps():
    """Get GPS status."""
    mav = get_mav()
    g = vehicle.Vehicle(mav).get_gps()
    mav.close()
    if g:
        click.echo(f"fix={g['fix']} sat={g['satellites']} hdop={g.get('hdop', '?')} vdop={g.get('vdop', '?')}")


@main.command()
def home():
    """Get home position."""
    mav = get_mav()
    h = vehicle.Vehicle(mav).get_home()
    mav.close()
    if h:
        click.echo(f"lat={h['lat']:.7f} lon={h['lon']:.7f} alt={h['alt']}m")


@main.command()
def ekf():
    """Get EKF status."""
    mav = get_mav()
    e = vehicle.Vehicle(mav).get_ekf_status()
    mav.close()
    if e:
        click.echo(f"vel={e['velocity_variance']:.3f} pos_h={e['pos_horiz_variance']:.3f} pos_v={e['pos_vert_variance']:.3f} compass={e['compass_variance']:.3f}")


@main.command()
def vibe():
    """Get vibration levels."""
    mav = get_mav()
    v = vehicle.Vehicle(mav).get_vibration()
    mav.close()
    if v:
        click.echo(f"x={v['x']} y={v['y']} z={v['z']} clip={v['clipping_0']}/{v['clipping_1']}/{v['clipping_2']}")


# ============================================================
# FLIGHT COMMANDS
# ============================================================

@main.command()
@click.option('--force', '-f', is_flag=True)
def arm(force: bool):
    """Arm vehicle."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).arm(force), "armed")
    mav.close()


@main.command()
@click.option('--force', '-f', is_flag=True)
def disarm(force: bool):
    """Disarm vehicle."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).disarm(force), "disarmed")
    mav.close()


@main.command()
@click.argument('alt', type=float)
def takeoff(alt: float):
    """Takeoff to altitude (m)."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).takeoff(alt), f"takeoff to {alt}m")
    mav.close()


@main.command()
@click.option('--lat', type=float, default=0)
@click.option('--lon', type=float, default=0)
def land(lat: float, lon: float):
    """Land at current or specified location."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).land(lat, lon), "landing")
    mav.close()


@main.command()
def rtl():
    """Return to launch."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).rtl(), "RTL")
    mav.close()


@main.command()
def smartrtl():
    """Smart RTL (follows path back)."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).smart_rtl(), "Smart RTL")
    mav.close()


@main.command()
@click.argument('lat', type=float)
@click.argument('lon', type=float)
@click.argument('alt', type=float, required=False)
def goto(lat: float, lon: float, alt: float):
    """Go to location (lat lon [alt])."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).goto(lat, lon, alt), f"goto {lat:.6f},{lon:.6f}")
    mav.close()


@main.command()
@click.argument('alt', type=float)
def setalt(alt: float):
    """Set altitude (m)."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).set_altitude(alt), f"alt -> {alt}m")
    mav.close()


@main.command()
@click.argument('speed', type=float)
@click.option('--type', '-t', 'stype', default='ground', type=click.Choice(['air', 'ground', 'climb', 'descent']))
def setspeed(speed: float, stype: str):
    """Set speed (m/s)."""
    mav = get_mav()
    types = {'air': 0, 'ground': 1, 'climb': 2, 'descent': 3}
    ok_or_exit(vehicle.Vehicle(mav).set_speed(speed, types[stype]), f"{stype}speed -> {speed}m/s")
    mav.close()


@main.command()
@click.argument('hdg', type=float)
@click.option('--relative', '-r', is_flag=True)
def setyaw(hdg: float, relative: bool):
    """Set heading (degrees)."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).set_yaw(hdg, relative), f"yaw -> {hdg}°")
    mav.close()


@main.command()
def pause():
    """Pause/brake vehicle."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).pause(), "paused")
    mav.close()


@main.command()
def resume():
    """Resume mission."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).resume(), "resumed")
    mav.close()


# ============================================================
# MODE
# ============================================================

@main.command()
@click.argument('name', required=False)
def mode(name: str):
    """Get or set flight mode."""
    mav = get_mav()
    v = vehicle.Vehicle(mav)
    if name:
        ok_or_exit(v.set_mode(name), f"mode -> {name.upper()}")
    else:
        click.echo(f"current: {v.get_mode()}")
        click.echo(f"available: {' '.join(v.list_modes())}")
    mav.close()


# ============================================================
# ADVANCED FLIGHT
# ============================================================

@main.command()
@click.argument('lat', type=float)
@click.argument('lon', type=float)
@click.argument('alt', type=float)
@click.argument('radius', type=float)
@click.option('--speed', '-s', default=5.0)
@click.option('--ccw', is_flag=True, help='Counter-clockwise')
def orbit(lat: float, lon: float, alt: float, radius: float, speed: float, ccw: bool):
    """Orbit around point."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).orbit(lat, lon, alt, radius, speed, 1 if ccw else 0), f"orbit r={radius}m")
    mav.close()


@main.command()
@click.argument('lat', type=float)
@click.argument('lon', type=float)
@click.argument('alt', type=float, default=0)
def roi(lat: float, lon: float, alt: float):
    """Set region of interest."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).set_roi(lat, lon, alt), "ROI set")
    mav.close()


@main.command()
def clearroi():
    """Clear ROI."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).clear_roi(), "ROI cleared")
    mav.close()


@main.command()
@click.argument('sysid', type=int)
def follow(sysid: int):
    """Follow another vehicle by sysid."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).follow(sysid), f"following sysid={sysid}")
    mav.close()


@main.command()
@click.confirmation_option(prompt='Emergency stop? This will crash if airborne!')
def estop():
    """Emergency motor stop."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).emergency_stop(), "EMERGENCY STOP")
    mav.close()


@main.command()
@click.argument('lat', type=float, required=False)
@click.argument('lon', type=float, required=False)
@click.argument('alt', type=float, required=False)
@click.option('--current', '-c', is_flag=True)
def sethome(lat: float, lon: float, alt: float, current: bool):
    """Set home position."""
    mav = get_mav()
    v = vehicle.Vehicle(mav)
    if current:
        ok_or_exit(v.set_home(current=True), "home set to current")
    elif lat and lon:
        ok_or_exit(v.set_home(lat, lon, alt or 0), f"home -> {lat:.6f},{lon:.6f}")
    else:
        click.echo("specify --current or lat lon [alt]", err=True)
        sys.exit(1)
    mav.close()


@main.command()
def geardeploy():
    """Deploy landing gear."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).landing_gear_deploy(), "gear deployed")
    mav.close()


@main.command()
def gearretract():
    """Retract landing gear."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).landing_gear_retract(), "gear retracted")
    mav.close()


# ============================================================
# PARAMETERS
# ============================================================

@main.group()
def param():
    """Parameter management."""
    pass


@param.command('get')
@click.argument('name')
def param_get(name: str):
    """Get parameter."""
    mav = get_mav()
    val = params_mod.ParamManager(mav).get(name)
    mav.close()
    if val is not None:
        click.echo(f"{name.upper()}={int(val) if val == int(val) else val}")
    else:
        click.echo(f"not found: {name}", err=True)
        sys.exit(1)


@param.command('set')
@click.argument('name')
@click.argument('value', type=float)
def param_set(name: str, value: float):
    """Set parameter."""
    mav = get_mav()
    ok_or_exit(params_mod.ParamManager(mav).set(name, value), f"{name.upper()} -> {value}")
    mav.close()


@param.command('list')
@click.argument('pattern', required=False)
@click.option('--count', '-c', is_flag=True)
def param_list(pattern: str, count: bool):
    """List parameters."""
    mav = get_mav()
    params = params_mod.ParamManager(mav).list(pattern)
    mav.close()
    if count:
        click.echo(len(params))
    else:
        for name, val in sorted(params.items()):
            click.echo(f"{name}={int(val) if val == int(val) else val}")


@param.command('save')
@click.argument('path')
def param_save(path: str):
    """Save parameters to file."""
    mav = get_mav()
    n = params_mod.ParamManager(mav).save(path)
    mav.close()
    click.echo(f"saved {n} params to {path}")


@param.command('load')
@click.argument('path')
@click.option('--dry', '-n', is_flag=True)
def param_load(path: str, dry: bool):
    """Load parameters from file."""
    mav = get_mav()
    results = params_mod.ParamManager(mav).load(path, dry)
    mav.close()
    for name, val, ok in results:
        click.echo(f"{name}={val} {'[ok]' if ok else '[FAILED]'}")


# ============================================================
# MISSION
# ============================================================

@main.group()
def mission():
    """Mission management."""
    pass


@mission.command('download')
@click.option('-o', '--output')
def mission_download(output: str):
    """Download mission."""
    mav = get_mav()
    mm = mission_mod.MissionManager(mav)
    items = mm.download()
    mav.close()
    if output:
        mm.save(items, output)
        click.echo(f"saved {len(items)} items to {output}")
    else:
        click.echo(f"{len(items)} items")
        for i, item in enumerate(items):
            click.echo(f"  {i}: cmd={item['command']} lat={item['lat']:.6f} lon={item['lon']:.6f} alt={item['alt']}m")


@mission.command('upload')
@click.argument('path')
def mission_upload(path: str):
    """Upload mission from file."""
    mav = get_mav()
    mm = mission_mod.MissionManager(mav)
    items = mm.load(path)
    ok_or_exit(mm.upload(items), f"uploaded {len(items)} items")
    mav.close()


@mission.command('clear')
def mission_clear():
    """Clear mission."""
    mav = get_mav()
    ok_or_exit(mission_mod.MissionManager(mav).clear(), "cleared")
    mav.close()


@mission.command('start')
def mission_start():
    """Start mission."""
    mav = get_mav()
    ok_or_exit(mission_mod.MissionManager(mav).start(), "started")
    mav.close()


@mission.command('current')
@click.argument('seq', type=int, required=False)
def mission_current(seq: int):
    """Get/set current mission item."""
    mav = get_mav()
    mm = mission_mod.MissionManager(mav)
    if seq is not None:
        ok_or_exit(mm.set_current(seq), f"current -> {seq}")
    else:
        click.echo(f"current: {mm.get_current()}")
    mav.close()


# ============================================================
# GEOFENCE
# ============================================================

@main.group()
def fence():
    """Geofence management."""
    pass


@fence.command('download')
@click.option('-o', '--output')
def fence_download(output: str):
    """Download geofence."""
    mav = get_mav()
    gf = fence_mod.Geofence(mav)
    items = gf.download()
    mav.close()
    if output:
        gf.save(items, output)
        click.echo(f"saved {len(items)} items")
    else:
        for i, item in enumerate(items):
            click.echo(f"  {i}: {item['type']} lat={item.get('lat', '?')} lon={item.get('lon', '?')}")


@fence.command('upload')
@click.argument('path')
def fence_upload(path: str):
    """Upload geofence from file."""
    mav = get_mav()
    gf = fence_mod.Geofence(mav)
    items = gf.load(path)
    ok_or_exit(gf.upload(items), f"uploaded {len(items)} items")
    mav.close()


@fence.command('clear')
def fence_clear():
    """Clear geofence."""
    mav = get_mav()
    ok_or_exit(fence_mod.Geofence(mav).clear(), "cleared")
    mav.close()


@fence.command('enable')
def fence_enable():
    """Enable geofence."""
    mav = get_mav()
    ok_or_exit(fence_mod.Geofence(mav).enable(), "enabled")
    mav.close()


@fence.command('disable')
def fence_disable():
    """Disable geofence."""
    mav = get_mav()
    ok_or_exit(fence_mod.Geofence(mav).disable(), "disabled")
    mav.close()


# ============================================================
# RALLY
# ============================================================

@main.group()
def rally():
    """Rally points management."""
    pass


@rally.command('download')
@click.option('-o', '--output')
def rally_download(output: str):
    """Download rally points."""
    mav = get_mav()
    r = rally_mod.Rally(mav)
    items = r.download()
    mav.close()
    if output:
        r.save(items, output)
        click.echo(f"saved {len(items)} points")
    else:
        for i, item in enumerate(items):
            click.echo(f"  {i}: lat={item['lat']:.6f} lon={item['lon']:.6f} alt={item['alt']}m")


@rally.command('upload')
@click.argument('path')
def rally_upload(path: str):
    """Upload rally points from file."""
    mav = get_mav()
    r = rally_mod.Rally(mav)
    items = r.load(path)
    ok_or_exit(r.upload(items), f"uploaded {len(items)} points")
    mav.close()


@rally.command('clear')
def rally_clear():
    """Clear rally points."""
    mav = get_mav()
    ok_or_exit(rally_mod.Rally(mav).clear(), "cleared")
    mav.close()


# ============================================================
# CAMERA & GIMBAL
# ============================================================

@main.group()
def cam():
    """Camera control."""
    pass


@cam.command('trigger')
def cam_trigger():
    """Trigger camera shutter."""
    mav = get_mav()
    ok_or_exit(cam_mod.Camera(mav).trigger(), "triggered")
    mav.close()


@cam.command('photo')
@click.option('-n', '--count', default=1)
@click.option('-i', '--interval', default=0.0)
def cam_photo(count: int, interval: float):
    """Take photo(s)."""
    mav = get_mav()
    ok_or_exit(cam_mod.Camera(mav).take_photo(interval, count), f"taking {count} photo(s)")
    mav.close()


@cam.command('video')
@click.argument('action', type=click.Choice(['start', 'stop']))
def cam_video(action: str):
    """Start/stop video."""
    mav = get_mav()
    c = cam_mod.Camera(mav)
    if action == 'start':
        ok_or_exit(c.start_video(), "recording")
    else:
        ok_or_exit(c.stop_video(), "stopped")
    mav.close()


@cam.command('info')
def cam_info():
    """Get camera info."""
    mav = get_mav()
    info = cam_mod.Camera(mav).get_camera_info()
    mav.close()
    if info:
        for k, v in info.items():
            click.echo(f"{k}={v}")


@main.group()
def gimbal():
    """Gimbal control."""
    pass


@gimbal.command('set')
@click.argument('pitch', type=float)
@click.option('--roll', '-r', default=0.0)
@click.option('--yaw', '-y', default=0.0)
def gimbal_set(pitch: float, roll: float, yaw: float):
    """Set gimbal angles (degrees)."""
    mav = get_mav()
    ok_or_exit(cam_mod.Camera(mav).gimbal_set_angles(pitch, roll, yaw), f"gimbal -> pitch={pitch}°")
    mav.close()


@gimbal.command('center')
def gimbal_center():
    """Center gimbal (look down)."""
    mav = get_mav()
    ok_or_exit(cam_mod.Camera(mav).gimbal_center(), "centered")
    mav.close()


@gimbal.command('forward')
def gimbal_forward():
    """Point gimbal forward."""
    mav = get_mav()
    ok_or_exit(cam_mod.Camera(mav).gimbal_forward(), "forward")
    mav.close()


# ============================================================
# CALIBRATION
# ============================================================

@main.group()
def cal():
    """Calibration commands."""
    pass


@cal.command('accel')
@click.option('--simple', '-s', is_flag=True)
def cal_accel(simple: bool):
    """Calibrate accelerometer."""
    mav = get_mav()
    ok_or_exit(cal_mod.Calibration(mav).calibrate_accel(simple), "accel cal started")
    mav.close()


@cal.command('gyro')
def cal_gyro():
    """Calibrate gyroscope."""
    mav = get_mav()
    ok_or_exit(cal_mod.Calibration(mav).calibrate_gyro(), "gyro cal started")
    mav.close()


@cal.command('compass')
@click.option('--relaxed', '-r', is_flag=True)
def cal_compass(relaxed: bool):
    """Calibrate compass."""
    mav = get_mav()
    ok_or_exit(cal_mod.Calibration(mav).calibrate_compass(relaxed), "compass cal started")
    mav.close()


@cal.command('level')
def cal_level():
    """Calibrate level."""
    mav = get_mav()
    ok_or_exit(cal_mod.Calibration(mav).calibrate_level(), "level cal")
    mav.close()


@cal.command('esc')
@click.confirmation_option(prompt='ESC cal will spin motors. Props removed?')
def cal_esc():
    """Calibrate ESCs."""
    mav = get_mav()
    ok_or_exit(cal_mod.Calibration(mav).calibrate_esc(), "ESC cal started")
    mav.close()


# ============================================================
# MOTOR TEST & SERVO
# ============================================================

@main.group()
def motor():
    """Motor test commands."""
    pass


@motor.command('test')
@click.argument('num', type=int)
@click.argument('throttle', type=float)
@click.option('-d', '--duration', default=1.0)
@click.confirmation_option(prompt='Motor test. Props removed?')
def motor_test(num: int, throttle: float, duration: float):
    """Test motor (num=1-8, throttle=0-100%)."""
    mav = get_mav()
    ok_or_exit(motors_mod.Motors(mav).test_motor(num, throttle, duration), f"motor {num} test")
    mav.close()


@motor.command('testall')
@click.argument('throttle', type=float)
@click.option('-d', '--duration', default=1.0)
@click.confirmation_option(prompt='Test ALL motors. Props removed?')
def motor_testall(throttle: float, duration: float):
    """Test all motors."""
    mav = get_mav()
    ok_or_exit(motors_mod.Motors(mav).test_all_motors(throttle, duration), "all motors test")
    mav.close()


@main.command()
@click.argument('num', type=int)
@click.argument('pwm', type=int)
def servo(num: int, pwm: int):
    """Set servo PWM (num=1-16, pwm=1000-2000)."""
    mav = get_mav()
    ok_or_exit(motors_mod.Motors(mav).set_servo(num, pwm), f"servo {num} -> {pwm}")
    mav.close()


@main.command()
@click.argument('num', type=int)
@click.argument('state', type=bool)
def relay(num: int, state: bool):
    """Set relay state."""
    mav = get_mav()
    ok_or_exit(motors_mod.Motors(mav).set_relay(num, state), f"relay {num} -> {'on' if state else 'off'}")
    mav.close()


# ============================================================
# LOGS
# ============================================================

@main.group()
def log():
    """Flight log management."""
    pass


@log.command('list')
def log_list():
    """List available logs."""
    mav = get_mav()
    logs = logs_mod.Logs(mav).list()
    mav.close()
    for l in logs:
        click.echo(f"  {l['id']}: {l['size']} bytes")


@log.command('download')
@click.argument('id', type=int)
@click.argument('output')
def log_download(id: int, output: str):
    """Download log to file."""
    mav = get_mav()
    ok, msg = logs_mod.Logs(mav).download(id, output)
    mav.close()
    if ok:
        click.echo(f"downloaded to {output}")
    else:
        click.echo(f"error: {msg}", err=True)


@log.command('erase')
@click.confirmation_option(prompt='Erase all logs?')
def log_erase():
    """Erase all logs."""
    mav = get_mav()
    ok_or_exit(logs_mod.Logs(mav).erase_all(), "logs erased")
    mav.close()


# ============================================================
# FAILSAFE
# ============================================================

@main.group()
def failsafe():
    """Failsafe configuration."""
    pass


@failsafe.command('status')
def failsafe_status():
    """Get failsafe status."""
    mav = get_mav()
    s = fs_mod.Failsafe(mav).get_status()
    mav.close()
    for k, v in s.items():
        click.echo(f"{k}: {v}")


@failsafe.command('config')
def failsafe_config():
    """Get all failsafe config."""
    mav = get_mav()
    cfg = fs_mod.Failsafe(mav).get_all_config()
    mav.close()
    for k, v in sorted(cfg.items()):
        click.echo(f"{k}={v}")


# ============================================================
# SENSORS & PREARM
# ============================================================

@main.command()
def prearm():
    """Check pre-arm status."""
    mav = get_mav()
    s = sensors_mod.Sensors(mav).get_prearm_status()
    mav.close()
    click.echo(f"prearm_ok={'yes' if s['prearm_ok'] else 'NO'} armed={'yes' if s['armed'] else 'no'}")
    if s.get('checks'):
        for k, v in s['checks'].items():
            click.echo(f"  {k}: {v}")


@main.command()
def sensors():
    """Get sensor health."""
    mav = get_mav()
    health = sensors_mod.Sensors(mav).get_sensor_health()
    mav.close()
    for name, st in health.items():
        status = 'OK' if st['healthy'] else 'FAIL'
        click.echo(f"  {name}: {status}")


# ============================================================
# TELEMETRY
# ============================================================

@main.group()
def telem():
    """Extended telemetry."""
    pass


@telem.command('wind')
def telem_wind():
    """Get wind estimate."""
    mav = get_mav()
    w = telem_mod.Telemetry(mav).get_wind()
    mav.close()
    if w:
        click.echo(f"dir={w['direction']}° speed={w['speed']}m/s")


@telem.command('rc')
def telem_rc():
    """Get RC channels."""
    mav = get_mav()
    rc = telem_mod.Telemetry(mav).get_rc_channels()
    mav.close()
    if rc:
        click.echo(f"rssi={rc.get('rssi', '?')} channels={rc.get('count', '?')}")
        for ch, val in rc.get('channels', {}).items():
            click.echo(f"  ch{ch}={val}")


@telem.command('esc')
def telem_esc():
    """Get ESC telemetry."""
    mav = get_mav()
    escs = telem_mod.Telemetry(mav).get_esc_status()
    mav.close()
    for e in escs:
        click.echo(f"  {e['index']}: {e['voltage']}V {e['current']}A {e['rpm']}rpm")


@telem.command('imu')
def telem_imu():
    """Get IMU data."""
    mav = get_mav()
    imu = telem_mod.Telemetry(mav).get_scaled_imu()
    mav.close()
    if imu:
        click.echo(f"accel: x={imu['accel']['x']} y={imu['accel']['y']} z={imu['accel']['z']} m/s²")
        click.echo(f"gyro: x={imu['gyro']['x']} y={imu['gyro']['y']} z={imu['gyro']['z']} °/s")


# ============================================================
# SYSTEM
# ============================================================

@main.command()
@click.confirmation_option(prompt='Reboot autopilot?')
def reboot():
    """Reboot autopilot."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).reboot(), "rebooting")
    mav.close()


@main.command()
@click.argument('cmd_id', type=int)
@click.argument('params', nargs=-1, type=float)
def cmd(cmd_id: int, params: tuple):
    """Send raw MAVLink command."""
    mav = get_mav()
    ok_or_exit(vehicle.Vehicle(mav).send_command(cmd_id, list(params)), f"cmd {cmd_id}")
    mav.close()


@main.command()
@click.option('-i', '--interval', default=1.0)
@click.option('-n', '--count', default=0)
def stream(interval: float, count: int):
    """Stream telemetry."""
    mav = get_mav()
    v = vehicle.Vehicle(mav)
    i = 0
    try:
        while count == 0 or i < count:
            s = v.get_status()
            parts = [
                'ARMED' if s.get('armed') else 'DISARMED',
                s.get('mode', '?'),
                f"alt={s.get('alt_rel', '?')}m",
                f"spd={s.get('groundspeed', '?')}m/s",
                f"bat={s.get('bat_pct', '?')}%"
            ]
            click.echo(" | ".join(parts))
            i += 1
            if count == 0 or i < count:
                time.sleep(interval)
    except KeyboardInterrupt:
        pass
    finally:
        mav.close()


if __name__ == '__main__':
    main()

# mav

CLI for MAVLink drones (ArduPilot/PX4).

## Install

```bash
pip install -e .
```

## Connect

```bash
mav connect /dev/ttyUSB0        # Serial
mav connect /dev/ttyACM0:115200 # Serial with baud
mav connect udp:14550           # UDP listen
mav connect sitl                # SITL default
```

## Commands

```bash
# Status
mav status              # Armed state, position, GPS
mav mode                # Current + available modes
mav mode LOITER         # Set mode
mav bat                 # Battery
mav gps                 # GPS fix, satellites
mav att                 # Attitude (roll/pitch/yaw)
mav vibe                # Vibration levels
mav ekf                 # EKF status
mav prearm              # Pre-arm checks

# Flight
mav arm                 # Arm (use -f to force)
mav disarm
mav takeoff 10          # Takeoff to 10m
mav land
mav rtl                 # Return to launch
mav goto 48.85 2.35 100 # Go to lat lon alt
mav setalt 50           # Change altitude
mav setspeed 5          # Set speed m/s
mav setyaw 180          # Set heading
mav pause               # Brake/hold position
mav estop               # Emergency stop

# Parameters
mav param get PARAM     # Get parameter
mav param set PARAM 1   # Set parameter
mav param search BATT   # Search parameters

# Mission
mav mission download    # Download waypoints
mav mission upload f.wp # Upload from file
mav mission start       # Start mission
mav mission clear

# Telemetry
mav stream              # Live status line
mav telem rc            # RC channels
mav telem imu           # IMU data
mav telem wind          # Wind estimate

# Calibration
mav cal accel           # Accelerometer
mav cal compass         # Compass
mav cal gyro            # Gyroscope
mav cal level           # Level horizon

# Other
mav home                # Home position
mav sethome             # Set home here
mav fence enable/disable
mav rally download/upload
mav motor test 1 50     # Test motor 1 at 50%
mav log list/download
mav reboot
```

## Output Format

Designed for token-efficient parsing:
```
armed=no mode=STABILIZE
pos=48.8566,2.3522 alt=100.5m hdg=180.0°
gps=3D sat=12 hdop=0.9
```

## Requirements

- Python 3.10+
- pymavlink
- click

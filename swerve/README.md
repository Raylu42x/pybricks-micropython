# Swerve drive programs

Pybricks programs for a LEGO 4-module coaxial swerve drive on two SPIKE Prime
hubs named `swerve-left` (leader, Xbox controller) and `swerve-right`.
They need this fork's firmware for the faster Bluetooth timing
(branch `agent/ble-tune-broadcast-timing`); stock firmware works but the link is
about 3x slower.

| File | What it does |
|---|---|
| `swerve.py` | The drive program. Run the same file on both hubs. |
| `swerve_config.py` | All settings: ports, signs, geometry, limits. |
| `swerve_math.py` | Kinematics, angle optimization, cosine scaling. No hardware. |
| `swerve_module.py` | One module: steering, drive, coupling compensation, speed sync. |
| `check_wiring.py` | Checks motor types on each port and the gyro direction. Nothing moves. |
| `calibrate.py` | Moves the motors (robot lifted) to check directions and coupling. |
| `test_swerve_math.py` | Tests for the math, run on a computer: `python3 swerve/test_swerve_math.py` |

Run on both hubs over USB with the host tool from branch `agent/tools-usb-hub-tool`:

    python tools/hubctl.py run --until swerve-left swerve-right swerve/swerve.py swerve-left swerve/swerve.py

Point all wheels forward by hand before starting: startup position is zero.

## How it works

The left hub reads the controller and computes the chassis motion (field-oriented,
heading hold, acceleration limit, speed sync, tilt stop). It broadcasts
`(seq, vx, vy, omega*10, flags)` every 10 ms; the right hub replies with its
slowest wheel's speed ratio. Both hubs run the same kinematics over all four
modules, so desaturation matches. The right hub stops its wheels if commands
stop for 250 ms.

Per module, every 10 ms: turn at most 90 degrees (flip wheel direction instead),
limit steering rate (the steering gears slip when fast), scale wheel speed by
cos(steering error) and don't drive past 45 degrees off, and add coupling
compensation so turning the module doesn't roll the wheel.

## Measured on the robot (2026-12-11)

- Module spacing: 142.9 mm square (5 5/8 in).
- Steering: all four motors reversed compared to the reference doc.
- Drive: left side reversed, as in the doc.
- Coupling: -1 on all modules.
- Gyro: `hub.imu.heading()` counts clockwise as positive, so `HEADING_SIGN = -1`.
- Drove on the floor with the Xbox controller. Speed sync dropped to about 0.65
  at times under load.

## Not done yet

- Tilt stop compiles but has not been tried on the robot.
- Stopping only the low wheel when tilted needs the tilt-to-corner mapping
  measured first (tip each corner by hand and log `hub.imu.tilt()`).
- Controller input lag not measured.
- Steering zero relies on pointing wheels by hand; no homing sensor.

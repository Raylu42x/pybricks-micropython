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
| `check_wiring.py` | Checks motor types, gyro direction and tilt corner directions. Nothing moves. |
| `check_corners.py` | Shows the lowest corner on the hub screen, to confirm three-wheel mode picks the right wheel. Nothing moves. |
| `calibrate.py` | Moves the motors (robot lifted) to check directions and coupling. |
| `test_swerve_math.py` | Tests for the math, run on a computer: `python3 swerve/test_swerve_math.py` |

Run on both hubs over USB with the host tool from branch `agent/tools-usb-hub-tool`:

    python tools/hubctl.py run --until swerve-left swerve-right swerve/swerve.py swerve-left swerve/swerve.py

Point all wheels forward by hand before starting: startup position is zero.
One program, modes switch by themselves from the left hub's gyro:

| Robot | Mode | Light |
|---|---|---|
| Right side up | drive | green |
| Upside down | wheels move whatever sits on them: left stick slides, right stick spins | blue |
| On its side / turning over | wheels stopped; new mode starts after 0.8 s still and sticks released | white |
| Leaning > 10 deg | all wheels stopped | red |
| Leaning toward one corner | that wheel came off: its module stops, drive on three at half speed | violet |

The three-wheel mode needs `TILT_FRONT_DOWN_SIGN` / `TILT_LEFT_DOWN_SIGN` from
`check_wiring.py` (tip the front-left corner down); until then a lean stops all
wheels.

To re-align while running (after a gear slip), hold View on the controller:
the steering goes limp, point every wheel forward by hand, release View.

## How it works

The left hub reads the controller and computes the chassis motion (field-oriented,
heading hold, acceleration limit, speed sync, tilt stop). It broadcasts
`(seq, vx, vy, omega*10, flags)` every 10 ms; the right hub replies with its
slowest wheel's speed ratio. Both hubs run the same kinematics over all four
modules, so desaturation matches. The right hub stops its wheels if commands
stop for 250 ms.

Per module, every 10 ms: turn at most 90 degrees (flip wheel direction instead),
limit steering rate (set near motor max: the user found speed doesn't affect
slipping), scale wheel speed by
cos(steering error) and don't drive past 45 degrees off, and add coupling
compensation so turning the module doesn't roll the wheel.

Slip warning: the steering motor's encoder sits before the gear that slips, so
a slip can't be measured directly. A module whose steering stays more than
20 degrees behind its target for 0.5 s while barely moving (under 30 deg/s) is
flagged (that's when gears get pushed
out of mesh); the right hub reports its flags to the left hub, which rumbles
and logs the module. Re-aligning with View clears the flags. Homing sensors
on ports E/F would be needed to correct slips automatically.

## Measured on the robot (2026-12-11)

- Module spacing: 142.9 mm square (5 5/8 in).
- Steering: all four motors reversed compared to the reference doc.
- Drive: left side reversed, as in the doc.
- Coupling: -1 on all modules.
- Gyro: `hub.imu.heading()` counts clockwise as positive, so `HEADING_SIGN = -1`.
- Drove on the floor with the Xbox controller. Speed sync dropped to about 0.65
  at times under load.
- Tilt stop: tripped at 10 deg pitch, wheels stopped, controller rumbled,
  resumed when level. Side (roll) lift not tried.
- Slip warning fired when steering was held, right-hub flags reached the left
  hub; View re-align worked on both hubs. Speeds set near motor max.

## Not done yet

- Stopping only the low wheel when tilted needs the tilt-to-corner mapping
  measured first (tip each corner by hand and log `hub.imu.tilt()`).
- Upside-down mode: worked when chosen at startup (all modules steered and
  drove); object directions not yet confirmed (`CONVEYOR_FLIP_AXIS`).
- Automatic mode switching and three-wheel mode compile but are untested.
  Tilt corner names confirmed correct for all four corners with
  check_corners.py (after flipping left/right).
- Slip warning "barely moving" check (added after false pairs of warnings in
  upside-down mode) is not yet tried on the robot.
- Controller input lag not measured.
- Steering zero relies on pointing wheels by hand; no homing sensor.

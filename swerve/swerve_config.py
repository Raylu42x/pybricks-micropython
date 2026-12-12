# Swerve drive settings, shared by both hubs. Values come from the
# "LEGO swerve drive reference" doc unless marked otherwise.
#
# Robot frame: x forward, y left, angles counterclockwise seen from above.
# Module angle 0 = wheel pointing forward, +90 = pointing left.

# --- Geometry ---------------------------------------------------------------

# Center-to-center distance between module pivots, in mm. Measured as a
# square, 5 5/8 inches (142.9 mm) on each side.
WHEELBASE_MM = 142.9  # front to back
TRACK_MM = 142.9  # left to right

WHEEL_CIRCUMFERENCE_MM = 175.9  # 56 mm wheel
DRIVE_GEAR = 28 / 20  # wheel turns per drive motor turn (1.4x speed-up)
STEER_RATIO = 60 / 20  # steer motor degrees per module degree (3:1)

# --- Modules ----------------------------------------------------------------

# Per hub: module name -> (steer port, drive port, steer sign, drive sign).
# Drive signs from the doc (left side reversed), confirmed by calibrate.py.
# Steering signs: the doc said normal, but calibrate.py showed all modules
# turning RIGHT when told +90 (left), so all steering is reversed.
# Ports are given as letters so this file also imports on a computer.
MODULES = {
    "swerve-left": {
        "FL": ("B", "A", -1, -1),
        "BL": ("D", "C", -1, -1),
    },
    "swerve-right": {
        "FR": ("A", "B", -1, 1),
        "BR": ("C", "D", -1, 1),
    },
}

# Module pivot positions (x forward, y left) in mm, from the robot center.
POSITIONS = {
    "FL": (WHEELBASE_MM / 2, TRACK_MM / 2),
    "FR": (WHEELBASE_MM / 2, -TRACK_MM / 2),
    "BL": (-WHEELBASE_MM / 2, TRACK_MM / 2),
    "BR": (-WHEELBASE_MM / 2, -TRACK_MM / 2),
}

# Coaxial coupling: the drive axle runs through the turntable, so turning a
# module also rolls its wheel. To cancel that, each drive motor turns this many
# degrees per degree the module turns (raw motor directions, no signs applied).
# Expected +1 or -1 from the gears (Z28 to Z28 is 1:1). 0 = no compensation.
# Measured 2026-12-11 with calibrate.py: all wheels stayed still with -1.
COUPLING = {"FL": -1, "BL": -1, "FR": -1, "BR": -1}

# --- Driving ----------------------------------------------------------------

MAX_WHEEL_SPEED = 700  # mm/s, about the Large motor max (720 no-load). Speed sync
# slows the robot if a wheel can't keep up under load.
MAX_ROTATION = 390  # deg/s robot spin at full stick (max for 700 mm/s wheels)
MAX_ACCEL = 1500  # mm/s^2, how fast the chassis speed may change
MAX_ROT_ACCEL = 720  # deg/s^2
MAX_STEER_RATE = 350  # module deg/s, about the Medium motor's max (370 no-load).
# The user found steering speed does not affect slipping, so it runs flat out.
STEER_HOLD_ERROR = 45  # deg. Wheels don't drive while steering is off more.
MIN_MODULE_SPEED = 8  # mm/s. Below this a module keeps its angle.
SLOW_MODE = 0.35  # speed factor while LB is held
STICK_EXPO = 2.0  # 1 = linear, 2 = finer control near the center

# Heading hold: when not turning, keep the heading where it was.
HEADING_HOLD = True
HEADING_KP = 4.0  # deg/s of correction per degree of heading error
HEADING_MAX_CORRECTION = 90  # deg/s
HEADING_SETTLE_MS = 300  # wait this long after turning before holding

# Multiplies hub.imu.heading() to get counterclockwise-positive heading.
# Measured 2026-12-11 with check_wiring.py: turning the robot CLOCKWISE by hand
# made the raw heading go up (+88), so the hub counts clockwise as positive
# (like Pybricks DriveBase) and needs flipping. Hub is mounted flat, top up.
HEADING_SIGN = -1

# Speed sync: if a wheel can't reach its commanded speed (weak motor, more
# load), slow the whole robot so all wheels stay in step.
SPEED_SYNC = True
SPEED_SYNC_MIN_CMD = 150  # mm/s. Only judge wheels commanded at least this.
SPEED_SYNC_FLOOR = 0.5  # never slow below this factor

# Slip warning: the steering motor's angle sensor sits before the gear that
# slips, so a slip itself can't be seen. What can be seen is the steering
# motor stuck far from its target (gear jammed or pushed out of mesh), which
# is when slips happen. Then the module is flagged until it is re-aligned.
SLIP_ERROR_DEG = 20  # module degrees behind target
SLIP_TIME_MS = 500  # for this long
SLIP_MIN_RATE = 30  # module deg/s. Slower than this counts as not moving.
# Without this check, fast direction changes gave false warnings in pairs
# (both modules on one hub) because the motor lags while catching up.

# Re-align: hold View, the steering goes limp, point every wheel forward by
# hand, release View: that becomes the new zero.

# Tilt stop: if the robot leans more than this (a wheel came off, it's being
# picked up, or it's tipping), all wheels stop. Driving resumes once it's level
# again for TILT_RESUME_MS and the sticks are released, so it can't lurch.
TILT_STOP = True
TILT_STOP_DEG = 10
TILT_RESUME_DEG = 5
TILT_RESUME_MS = 500

# Broken wheel: a wheel that comes off makes the robot lean toward that
# corner (pitch and roll both). After TILT_CORNER_MS of that, the robot drives
# on the other three wheels at BROKEN_WHEEL_SPEED. A lean of only pitch or only
# roll (a whole edge down, being picked up) keeps all wheels stopped.
BROKEN_WHEEL_MODE = True
TILT_CORNER_MS = 400  # the same corner must stay low this long
TILT_CORNER_MIN_DEG = 6  # less lean than this is never a missing wheel
TILT_CORNER_RATIO = 0.4  # smaller lean axis must be at least this much of the larger
BROKEN_WHEEL_MAX_DEG = 30  # leaning more than this = tipping over, stop all
BROKEN_WHEEL_SPEED = 0.5
# Which way the hub's tilt reads for each corner, measured with check_wiring.py
# (tip the front-left corner down). +1 or -1; 0 = not measured, then a broken
# wheel just stops all wheels.
# Measured 2026-12-11: front/back from check_wiring.py; left/right flipped
# after check_corners.py showed left and right swapped.
TILT_FRONT_DOWN_SIGN = -1  # sign of pitch when the front is lower
TILT_LEFT_DOWN_SIGN = 1  # sign of roll when the left side is lower

# Turning over: wait this long with the robot still before the new mode starts.
MODE_SETTLE_MS = 800

# Upside-down mode: flip the robot over (it switches by itself) and the
# wheels become a table that moves whatever sits on them. The sticks move the
# object (as seen from above, from where you stand) instead of the robot.
CONVEYOR_SPEED = 300  # mm/s at full stick; faster flings things off
CONVEYOR_ROTATION = 180  # deg/s at full stick
# Which way the robot was flipped: "x" = rolled over sideways (front still
# points away from you), "y" = flipped end over end. If the object moves
# backward when you push the stick forward, switch this.
CONVEYOR_FLIP_AXIS = "x"

# --- Link between hubs -------------------------------------------------------

COMMAND_CHANNEL = 1  # left hub -> right hub
STATUS_CHANNEL = 2  # right hub -> left hub
LINK_TIMEOUT_MS = 250  # right hub stops its wheels if commands stop
LOOP_MS = 10
DEBUG_MODULES = False  # print each module's target, angle, speed every second

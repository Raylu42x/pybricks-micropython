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

MAX_WHEEL_SPEED = 600  # mm/s. Large motor no-load is about 720 mm/s here.
MAX_ROTATION = 180  # deg/s robot spin at full stick
MAX_ACCEL = 1500  # mm/s^2, how fast the chassis speed may change
MAX_ROT_ACCEL = 720  # deg/s^2
MAX_STEER_RATE = 300  # module deg/s. The doc saw gear slipping when fast.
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

# Tilt stop: if the robot leans more than this (a wheel came off, it's being
# picked up, or it's tipping), all wheels stop. Driving resumes once it's level
# again for TILT_RESUME_MS and the sticks are released, so it can't lurch.
TILT_STOP = True
TILT_STOP_DEG = 10
TILT_RESUME_DEG = 5
TILT_RESUME_MS = 500

# --- Link between hubs -------------------------------------------------------

COMMAND_CHANNEL = 1  # left hub -> right hub
STATUS_CHANNEL = 2  # right hub -> left hub
LINK_TIMEOUT_MS = 250  # right hub stops its wheels if commands stop
LOOP_MS = 10

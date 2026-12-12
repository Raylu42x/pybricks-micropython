# Corner check. Nothing moves. Run on the left hub.
#
# Lift or push down any corner of the robot. The hub screen spells the corner
# that is LOWEST (FL, FR, BL, BR), the same one three-wheel mode would treat as
# having lost its wheel. "-" = level or only an edge down. Runs for 60 s.

from pybricks.hubs import PrimeHub
from pybricks.tools import StopWatch, wait

import swerve_config as cfg
from swerve_math import tilt_corner

hub = PrimeHub()
watch = StopWatch()
last = None
print("Tip the robot so one corner is lowest. The screen shows which one.")
while watch.time() < 60000:
    pitch, roll = hub.imu.tilt()
    lean = max(abs(pitch), abs(roll))
    corner = tilt_corner(pitch, roll, cfg.TILT_FRONT_DOWN_SIGN,
                         cfg.TILT_LEFT_DOWN_SIGN, cfg.TILT_CORNER_RATIO)
    if lean < cfg.TILT_CORNER_MIN_DEG:
        corner = None
    if corner != last:
        last = corner
        print("low corner:", corner or "-", " (pitch {:.0f}, roll {:.0f})".format(pitch, roll))
    if corner:
        hub.display.text(corner, on=300, off=50)
    else:
        hub.display.char("-")
        wait(100)

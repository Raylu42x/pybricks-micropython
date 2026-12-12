# Wiring check. Nothing moves. Run on both hubs.
#
# 1. Checks each port has the right motor type (Medium for steering, Large
#    for driving) as listed in swerve_config.MODULES.
# 2. On the left hub, prints the heading for 8 seconds: turn the robot LEFT
#    (counterclockwise) by hand about 90 degrees. "corrected" should go UP.

from pybricks.hubs import PrimeHub
from pybricks.iodevices import PUPDevice
from pybricks.parameters import Port
from pybricks.tools import wait

import swerve_config as cfg

PORTS = {"A": Port.A, "B": Port.B, "C": Port.C, "D": Port.D}
MEDIUM, LARGE = 48, 49  # LEGO device type IDs for SPIKE motors
TYPE_NAMES = {48: "Medium motor", 49: "Large motor"}

hub = PrimeHub()
name = hub.system.info()["name"]
print("hub:", name, " battery:", hub.battery.voltage(), "mV")

ok = True
for module, (steer, drive, steer_sign, drive_sign) in cfg.MODULES[name].items():
    for role, port, want in (("steer", steer, MEDIUM), ("drive", drive, LARGE)):
        try:
            got = PUPDevice(PORTS[port]).info()["id"]
        except OSError:
            got = None
        good = got == want
        ok = ok and good
        print("  {} {} on port {}: {} {}".format(
            module, role, port, TYPE_NAMES.get(got, "nothing" if got is None else "device " + str(got)),
            "OK" if good else "<-- expected " + TYPE_NAMES[want]))

print("wiring", "OK" if ok else "has PROBLEMS")

if name == "swerve-left":
    from pybricks.parameters import Icon
    from pybricks.tools import StopWatch
    print("hub up side:", hub.imu.up(), " gyro ready:", hub.imu.ready())
    print("Turn the robot LEFT (counterclockwise) by hand about 90 degrees now (20 s).")
    hub.display.icon(Icon.ARROW_LEFT)
    hub.imu.reset_heading(0)
    watch = StopWatch()
    peak_rate = 0
    final = 0
    while watch.time() < 20000:
        wait(100)
        rate = hub.imu.angular_velocity()
        peak_rate = max(peak_rate, max(abs(r) for r in rate))
        final = cfg.HEADING_SIGN * hub.imu.heading()
        if watch.time() % 1000 < 100:
            print("  heading raw {:6.1f}  corrected {:6.1f}  gyro x/y/z {:5.0f} {:5.0f} {:5.0f}".format(
                hub.imu.heading(), final, *rate))
        if abs(final) > 60:
            wait(1500)
            final = cfg.HEADING_SIGN * hub.imu.heading()
            break
    hub.display.off()
    print("peak gyro rate {:.0f} deg/s, final corrected heading {:.1f}".format(peak_rate, final))
    if final > 30:
        print("heading sign OK (corrected went up)")
    elif final < -30:
        print("heading sign WRONG: flip HEADING_SIGN in swerve_config.py")
    elif peak_rate > 30:
        print("robot moved but heading did not change: hub orientation needs setting (hub mounted on its side?)")
    else:
        print("no rotation seen: was the robot turned?")

    # Corner test: which way do pitch and roll read when the front-left corner
    # is low? Fills TILT_FRONT_DOWN_SIGN and TILT_LEFT_DOWN_SIGN.
    wait(1000)
    print("Now tip the robot so the FRONT-LEFT corner is lowest (lift the back-right")
    print("corner about 10 cm) and hold it there. 15 s.")
    hub.display.char("C")
    watch.reset()
    best = (0, 0, 0)
    while watch.time() < 15000:
        wait(100)
        pitch, roll = hub.imu.tilt()
        lean = max(abs(pitch), abs(roll))
        if lean > best[0]:
            best = (lean, pitch, roll)
        if watch.time() % 1000 < 100:
            print("  pitch {:5.1f}  roll {:5.1f}".format(pitch, roll))
    hub.display.off()
    lean, pitch, roll = best
    print("most lean {:.0f}: pitch {:.1f}, roll {:.1f}".format(lean, pitch, roll))
    if lean < 8:
        print("barely tilted: was the corner lifted?")
    elif min(abs(pitch), abs(roll)) < 0.4 * lean:
        print("only one axis tilted: that was an edge, not a corner. Try again.")
    else:
        print("put in swerve_config.py: TILT_FRONT_DOWN_SIGN = {}  TILT_LEFT_DOWN_SIGN = {}".format(
            1 if pitch > 0 else -1, 1 if roll > 0 else -1))

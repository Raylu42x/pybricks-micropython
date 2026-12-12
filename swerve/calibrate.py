# Calibration. MOTORS MOVE. Run on both hubs at the same time with the robot
# LIFTED so the wheels spin freely. Point all wheels forward by hand first.
#
# The hub screens show the step number. Watch the wheels:
#   1  All wheels turn to point LEFT, then back to forward.
#   2  All wheels roll FORWARD slowly (top of the wheel moves toward the front).
#   3  Each module turns one full circle with coupling compensation +1.
#   4  Same with compensation -1.
# In step 3 or 4, each wheel should stay still (not roll) in exactly one of
# them. That one is its COUPLING value (+1 or -1) for swerve_config.py.

from pybricks.hubs import PrimeHub
from pybricks.parameters import Color
from pybricks.tools import StopWatch, wait

import swerve_config as cfg
from swerve_module import DEG_PER_MM, Module

hub = PrimeHub()
print("hub up side:", hub.imu.up())
name = hub.system.info()["name"]
modules = [Module(n) for n in cfg.MODULES[name]]
clock = StopWatch()


def step(number, color, text):
    hub.display.char(str(number))
    hub.light.on(color)
    print("step {}: {}".format(number, text))


def steer_all(angle):
    for m in modules:
        m.steer.run_target(250, m.steer_sign * angle * cfg.STEER_RATIO, wait=False)
    while not all(m.steer.done() for m in modules):
        wait(10)


print(name, "calibration starts in 3 s. Robot lifted? Wheels pointing forward?")
hub.display.char("-")
wait(3000)

step(1, Color.BLUE, "wheels point LEFT")
steer_all(90)
for m in modules:
    print("  {} steer: module at {:.0f} deg (target 90)".format(m.name, m.angle()))
wait(2500)
steer_all(0)
wait(1000)

step(2, Color.YELLOW, "wheels roll FORWARD")
for m in modules:
    m.drive.run(m.drive_sign * 100 * DEG_PER_MM)
wait(1500)
for m in modules:
    print("  {} drive: motor at {:.0f} deg/s (target {:.0f}), load {:.0f}".format(
        m.name, m.drive.speed(), m.drive_sign * 100 * DEG_PER_MM, m.drive.load()))
wait(1500)
for m in modules:
    m.drive.stop()
wait(1000)

for number, color, coupling in ((3, Color.GREEN, 1), (4, Color.MAGENTA, -1)):
    step(number, color, "full turn, coupling {:+d}".format(coupling))
    starts = [(m.steer.angle(), m.drive.angle()) for m in modules]
    clock.reset()
    duration = 3000
    while clock.time() < duration:
        t = clock.time() / duration
        for m, (s0, d0) in zip(modules, starts):
            m.steer.track_target(s0 + t * 360 * cfg.STEER_RATIO)
            module_turn_raw = (m.steer.angle() - s0) / cfg.STEER_RATIO
            m.drive.track_target(d0 + coupling * module_turn_raw)
        wait(10)
    for m, (s0, d0) in zip(modules, starts):
        m.steer.run_target(250, s0 + 360 * cfg.STEER_RATIO)
        m.drive.stop()
    wait(1500)

hub.display.char("D")
hub.light.on(Color.WHITE)
print("done. Report: any wheel wrong in step 1 or 2, and for each wheel whether it stayed still in step 3 or 4.")
wait(1000)

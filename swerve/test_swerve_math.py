# Tests for swerve_math.py and swerve_config.py. Run on a computer:
#     python3 swerve/test_swerve_math.py

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import swerve_config as cfg  # noqa: E402
from swerve_math import (  # noqa: E402
    cosine_scale,
    expo,
    field_to_robot,
    module_states,
    optimize,
    slew,
    tilt_corner,
    wrap180,
)

SQUARE = {"FL": (80, 80), "FR": (80, -80), "BL": (-80, 80), "BR": (-80, -80)}
failures = 0


def check(name, got, want, tol=1e-6):
    global failures
    if isinstance(want, tuple):
        ok = all(
            (g is None and w is None) or (g is not None and w is not None and abs(g - w) <= tol)
            for g, w in zip(got, want)
        )
    elif want is None:
        ok = got is None
    else:
        ok = abs(got - want) <= tol
    if not ok:
        failures += 1
        print("FAIL", name, "got", got, "want", want)


def same_direction(a1, s1, a2, s2):
    """True if (angle, speed) pairs push the same way (allowing a flip)."""
    v1 = (s1 * math.cos(math.radians(a1)), s1 * math.sin(math.radians(a1)))
    v2 = (s2 * math.cos(math.radians(a2)), s2 * math.sin(math.radians(a2)))
    return abs(v1[0] - v2[0]) < 1e-6 and abs(v1[1] - v2[1]) < 1e-6


# wrap180
check("wrap 190", wrap180(190), -170)
check("wrap -190", wrap180(-190), 170)
check("wrap 180", wrap180(180), -180)
check("wrap 720+10", wrap180(730), 10)

# Straight forward: all modules at 0, same speed.
s = module_states(300, 0, 0, SQUARE, 600, 8)
for n in SQUARE:
    check("forward " + n, s[n], (0, 300))

# Straight left: all at +90.
s = module_states(0, 200, 0, SQUARE, 600, 8)
for n in SQUARE:
    check("left " + n, s[n], (90, 200))

# Spin in place counterclockwise. Matches the doc's table once flipped:
# FL -45 reverse, BL +45 reverse, FR +45 forward, BR -45 forward.
s = module_states(0, 0, 90, SQUARE, 600, 8)
doc = {"FL": (-45, -1), "BL": (45, -1), "FR": (45, 1), "BR": (-45, 1)}
for n, (angle, sign) in doc.items():
    a, sp = s[n]
    if not same_direction(a, sp, angle, sign * sp):
        failures += 1
        print("FAIL spin", n, s[n], "doc", doc[n])
    # Wheel speed = radius * omega
    check("spin speed " + n, sp, math.hypot(80, 80) * math.radians(90), 1e-6)

# Stopped: angle None so modules hold where they are.
s = module_states(0, 0, 0, SQUARE, 600, 8)
for n in SQUARE:
    check("stop " + n, s[n], (None, 0))

# Desaturation: too fast in total -> fastest wheel exactly at max, ratios kept.
s = module_states(600, 0, 180, SQUARE, 600, 8)
fastest = max(sp for _, sp in s.values())
check("desat max", fastest, 600, 1e-6)
unscaled = module_states(600, 0, 180, SQUARE, 1e9, 8)
ratio = s["FL"][1] / unscaled["FL"][1]
for n in SQUARE:
    check("desat ratio " + n, s[n][1] / unscaled[n][1], ratio, 1e-9)
    check("desat angle " + n, s[n][0], unscaled[n][0], 1e-9)

# Optimize: never turns more than 90.
check("opt small", optimize(30, 100, 0), (30, 100))
check("opt flip", optimize(170, 100, 0), (-10, -100))
check("opt flip neg", optimize(-120, 100, 0), (60, -100))
check("opt continuous", optimize(10, 100, 350), (370, 100))
check("opt exactly 90", optimize(90, 100, 0), (90, 100))
for target in range(-360, 361, 7):
    for current in range(-400, 401, 37):
        new, sp = optimize(target, 100, current)
        if abs(new - current) > 90 + 1e-9:
            failures += 1
            print("FAIL opt turn too big", target, current, new)
        if not same_direction(new, sp, target, 100):
            failures += 1
            print("FAIL opt direction", target, current, new, sp)

# Cosine scaling.
check("cos 0", cosine_scale(100, 0, 45), 100)
check("cos 30", cosine_scale(100, 30, 45), 100 * math.cos(math.radians(30)))
check("cos hold", cosine_scale(100, 50, 45), 0)
check("cos neg", cosine_scale(-100, -30, 45), -100 * math.cos(math.radians(30)))

# Field oriented: robot turned 90 left, "forward on the field" is robot right.
check("field 90", field_to_robot(100, 0, 90), (0, -100))
check("field 0", field_to_robot(100, 50, 0), (100, 50))
check("field -90", field_to_robot(100, 0, -90), (0, 100))

# Slew and expo.
check("slew up", slew(0, 100, 10), 10)
check("slew down", slew(100, 0, 10), 90)
check("slew close", slew(95, 100, 10), 100)
check("expo full", expo(100, 2), 1)
check("expo half", expo(50, 2), 0.25)
check("expo neg", expo(-50, 2), -0.25)
check("expo clamp", expo(130, 2), 1)

# Tilt corner.
for got, want in (
    (tilt_corner(10, 10, 1, 1, 0.4), "FL"),
    (tilt_corner(10, -10, 1, 1, 0.4), "FR"),
    (tilt_corner(-10, 10, 1, 1, 0.4), "BL"),
    (tilt_corner(-12, -8, 1, 1, 0.4), "BR"),
    (tilt_corner(10, 10, -1, 1, 0.4), "BL"),
    (tilt_corner(15, 2, 1, 1, 0.4), None),  # front edge down, not a corner
    (tilt_corner(10, 10, 0, 1, 0.4), None),  # not measured
):
    if got != want:
        failures += 1
        print("FAIL tilt_corner got", got, "want", want)

# Config sanity.
check("steer ratio", cfg.STEER_RATIO, 3)
check("drive gear", cfg.DRIVE_GEAR, 1.4)
names = [n for hub in cfg.MODULES.values() for n in hub]
if sorted(names) != ["BL", "BR", "FL", "FR"] or sorted(cfg.POSITIONS) != sorted(names):
    failures += 1
    print("FAIL module names", names)
ports = {}
for hub, mods in cfg.MODULES.items():
    used = [p for m in mods.values() for p in m[:2]]
    if len(set(used)) != len(used):
        failures += 1
        print("FAIL port used twice on", hub, used)

print("all tests passed" if not failures else "{} FAILURES".format(failures))
sys.exit(1 if failures else 0)

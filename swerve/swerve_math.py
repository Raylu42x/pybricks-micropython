# Swerve drive math with no hardware access, so it runs on the hubs and can be
# tested on a computer (see test_swerve_math.py).

try:
    from umath import atan2, cos, degrees, radians, sin, sqrt
except ImportError:
    from math import atan2, cos, degrees, radians, sin, sqrt


def wrap180(angle):
    """Wraps an angle in degrees to the range [-180, 180)."""
    return (angle + 180) % 360 - 180


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def slew(current, target, max_step):
    """Moves current toward target by at most max_step."""
    return current + clamp(target - current, -max_step, max_step)


def expo(stick, power):
    """Maps a stick value -100..100 to -1..1, finer near the center."""
    x = clamp(stick / 100, -1, 1)
    return (abs(x) ** power) * (1 if x >= 0 else -1)


def field_to_robot(vx, vy, heading):
    """Rotates a field-relative velocity into the robot frame.

    heading is the robot's heading in degrees, counterclockwise positive.
    """
    h = radians(heading)
    c, s = cos(h), sin(h)
    return vx * c + vy * s, -vx * s + vy * c


def module_states(vx, vy, omega, positions, max_speed, min_speed):
    """Inverse kinematics for all modules.

    Args:
        vx, vy: Robot velocity in mm/s (x forward, y left).
        omega: Robot rotation in deg/s, counterclockwise positive.
        positions: {name: (x, y)} module pivot positions in mm.
        max_speed: Wheel speed limit in mm/s. If any wheel would go faster,
            all wheels slow down by the same factor so the robot keeps its
            direction and turn rate in proportion.
        min_speed: Below this speed, angle is None (keep the current angle).

    Returns:
        {name: (angle, speed)} with angle in degrees (-180..180) or None and
        speed in mm/s (never negative).
    """
    w = radians(omega)
    raw = {}
    fastest = 0
    for name, (x, y) in positions.items():
        mvx = vx - w * y
        mvy = vy + w * x
        speed = sqrt(mvx * mvx + mvy * mvy)
        raw[name] = (mvx, mvy, speed)
        if speed > fastest:
            fastest = speed

    scale = max_speed / fastest if fastest > max_speed else 1

    states = {}
    for name, (mvx, mvy, speed) in raw.items():
        speed *= scale
        if speed < min_speed:
            states[name] = (None, 0)
        else:
            states[name] = (degrees(atan2(mvy, mvx)), speed)
    return states


def optimize(target, speed, current):
    """Picks the shortest way to point a module at target.

    A wheel pointing backward and driving in reverse is the same as pointing
    forward, so the module never needs to turn more than 90 degrees.

    Args:
        target: Wanted angle in degrees (any range).
        speed: Wanted speed (mm/s).
        current: The module's current continuous angle target in degrees.
            It can be outside -180..180 after turning around several times.

    Returns:
        (new continuous angle, speed), where speed may be negated.
    """
    delta = wrap180(target - current)
    if delta > 90:
        delta -= 180
        speed = -speed
    elif delta < -90:
        delta += 180
        speed = -speed
    return current + delta, speed


def cosine_scale(speed, error, hold_error):
    """Scales speed by how well the wheel points where it should.

    A wheel that is off by error degrees only pushes cos(error) of its speed
    in the right direction and scrubs sideways with the rest. Past hold_error
    it does not drive at all until steering catches up.
    """
    if abs(error) >= hold_error:
        return 0
    return speed * cos(radians(error))


def tilt_corner(pitch, roll, front_down_sign, left_down_sign, ratio):
    """Returns the low corner ("FL", "FR", "BL", "BR") for a diagonal lean.

    Returns None if the signs aren't measured (0) or if only one axis leans
    (a whole edge is down: picked up or tipping, not a lost wheel).
    """
    if not front_down_sign or not left_down_sign:
        return None
    f = front_down_sign * pitch
    l = left_down_sign * roll
    if min(abs(f), abs(l)) < ratio * max(abs(f), abs(l)):
        return None
    return ("F" if f > 0 else "B") + ("L" if l > 0 else "R")

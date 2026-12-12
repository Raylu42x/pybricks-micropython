# Swerve drive: run this same program on both hubs.
#
# The hub named "swerve-left" is the leader: it reads the Xbox controller,
# works out the robot motion and sends it to "swerve-right" over Bluetooth
# about 30 times per second. Both hubs then run the same math and drive their
# own two modules every 10 ms.
#
# Before starting, point all four wheels straight forward by hand.
#
# Controller (left hub):
#   Left stick    drive (forward/back/sideways)
#   Right stick   turn (left/right)
#   LB (hold)     slow mode
#   B             toggle field-oriented driving (on at start)
#   Y             reset heading: the way the robot faces now becomes "forward"
#   X             toggle heading hold (on at start)
#   A             point all wheels forward and stop
#
# Tilt stop: if the robot leans over TILT_STOP_DEG, all wheels stop (light
# red, controller rumbles). Level it, release the sticks, and it resumes.
#
# Lights: green = driving, cyan = waiting for the other hub,
#         orange = link lost (wheels stopped), red = controller lost.

from pybricks.hubs import PrimeHub
from pybricks.messaging import BLERadio
from pybricks.parameters import Button, Color
from pybricks.tools import StopWatch, wait

import swerve_config as cfg
from swerve_math import clamp, expo, field_to_robot, module_states, slew, wrap180
from swerve_module import Module

hub = PrimeHub()
NAME = hub.system.info()["name"]
if NAME not in cfg.MODULES:
    raise ValueError("hub name {} is not in swerve_config.MODULES".format(NAME))
LEADER = NAME == "swerve-left"

if LEADER:
    radio = BLERadio(broadcast_channel=cfg.COMMAND_CHANNEL, observe_channels=[cfg.STATUS_CHANNEL])
else:
    radio = BLERadio(broadcast_channel=cfg.STATUS_CHANNEL, observe_channels=[cfg.COMMAND_CHANNEL])

# Command message, left -> right: (seq, vx mm/s, vy mm/s, omega x10 deg/s, flags)
# Status message, right -> left: (last seq seen, slowest wheel speed ratio %)
FLAG_HOME = 1  # point wheels forward and stop
FLAG_STOP = 2  # tilted: let the wheels roll freely and hold steering

modules = [Module(n) for n in cfg.MODULES[NAME]]
positions = cfg.POSITIONS  # all four, so both hubs scale speeds the same way
clock = StopWatch()

print(NAME, "ready, modules:", [m.name for m in modules])


def drive_modules(vx, vy, omega):
    states = module_states(vx, vy, omega, positions, cfg.MAX_WHEEL_SPEED, cfg.MIN_MODULE_SPEED)
    for m in modules:
        angle, speed = states[m.name]
        m.set(angle, speed, cfg.LOOP_MS)


def local_speed_ratio():
    return min(m.speed_ratio for m in modules)


def stop_modules():
    for m in modules:
        m.stop()


# --- Right hub: follow commands ---------------------------------------------

def follower():
    last_seq = None
    last_rx = -10000
    vx = vy = omega = 0
    linked = False
    hub.light.on(Color.CYAN)
    while True:
        now = clock.time()
        data = radio.observe(cfg.COMMAND_CHANNEL)
        if data is not None and len(data) >= 5 and data[0] != last_seq:
            last_seq, vx, vy, w10, flags = data[:5]
            omega = w10 / 10
            last_rx = now

        if now - last_rx > cfg.LINK_TIMEOUT_MS:
            if linked:
                print("link lost: stopping wheels")
                hub.light.on(Color.ORANGE)
            linked = False
            stop_modules()
        else:
            if not linked:
                print("link up")
                hub.light.on(Color.GREEN)
            linked = True
            if flags & FLAG_STOP:
                stop_modules()
            elif flags & FLAG_HOME:
                for m in modules:
                    m.set(0, 0, cfg.LOOP_MS)
            else:
                drive_modules(vx, vy, omega)

        ratio = int(local_speed_ratio() * 100)
        radio.broadcast((last_seq if last_seq is not None else -1, ratio))
        wait(cfg.LOOP_MS)


# --- Left hub: controller, chassis control, send commands --------------------

def leader():
    from pybricks.iodevices import XboxController

    hub.light.on(Color.MAGENTA)
    print("connecting Xbox controller...")
    pad = XboxController(timeout=None)
    pad.rumble(power=40, duration=100, count=2)
    print("controller connected")

    hub.imu.reset_heading(0)
    field_oriented = True
    heading_hold = cfg.HEADING_HOLD
    heading_target = 0.0
    last_turn_ms = 0
    vx = vy = omega = 0.0
    seq = 0
    speed_scale = 1.0
    prev_buttons = set()
    last_status_seq = None
    last_status_ms = -10000
    right_ratio = 1.0
    linked = False
    last_report = 0
    tilted = False
    level_since = 0

    while True:
        now = clock.time()
        dt = cfg.LOOP_MS / 1000

        # Controller input. If it disconnects, stop everything.
        try:
            lx, ly = pad.joystick_left()
            rx, _ = pad.joystick_right()
            buttons = pad.buttons.pressed()
        except OSError:
            print("controller lost: stopping")
            hub.light.on(Color.RED)
            for _ in range(30):  # tell the right hub to stop too
                seq = (seq + 1) % 30000
                radio.broadcast((seq, 0, 0, 0, 0))
                stop_modules()
                wait(cfg.LOOP_MS)
            raise

        pressed = buttons - prev_buttons
        prev_buttons = buttons
        if Button.B in pressed:
            field_oriented = not field_oriented
            print("field oriented:", field_oriented)
        if Button.X in pressed:
            heading_hold = not heading_hold
            print("heading hold:", heading_hold)
        if Button.Y in pressed:
            hub.imu.reset_heading(0)
            heading_target = 0.0
            print("heading reset")

        heading = cfg.HEADING_SIGN * hub.imu.heading()  # counterclockwise positive

        # Sticks to wanted chassis motion. Stick up = forward, left = left,
        # right stick right = turn clockwise (negative omega).
        top = cfg.MAX_WHEEL_SPEED * (cfg.SLOW_MODE if Button.LB in buttons else 1)
        want_vx = expo(ly, cfg.STICK_EXPO) * top
        want_vy = -expo(lx, cfg.STICK_EXPO) * top
        want_omega = -expo(rx, cfg.STICK_EXPO) * cfg.MAX_ROTATION * (
            cfg.SLOW_MODE if Button.LB in buttons else 1)

        if field_oriented:
            want_vx, want_vy = field_to_robot(want_vx, want_vy, heading)

        # Heading hold: while not turning, steer back to the saved heading.
        if want_omega != 0 or not heading_hold:
            last_turn_ms = now
            heading_target = heading
        elif now - last_turn_ms < cfg.HEADING_SETTLE_MS:
            heading_target = heading  # let it coast to a stop first
        elif want_vx != 0 or want_vy != 0:
            error = wrap180(heading_target - heading)
            want_omega = clamp(cfg.HEADING_KP * error,
                               -cfg.HEADING_MAX_CORRECTION, cfg.HEADING_MAX_CORRECTION)

        if Button.A in buttons:
            want_vx = want_vy = want_omega = 0

        # Tilt stop.
        if cfg.TILT_STOP:
            pitch, roll = hub.imu.tilt()
            lean = max(abs(pitch), abs(roll))
            sticks_free = lx == 0 and ly == 0 and rx == 0
            if not tilted and lean > cfg.TILT_STOP_DEG:
                tilted = True
                print("TILTED (pitch {:.0f}, roll {:.0f}): wheels stopped".format(pitch, roll))
                hub.light.on(Color.RED)
                pad.rumble(power=80, duration=400, count=1)
            elif tilted:
                if lean > cfg.TILT_RESUME_DEG or not sticks_free:
                    level_since = now
                elif now - level_since > cfg.TILT_RESUME_MS:
                    tilted = False
                    print("level again: driving")
                    hub.light.on(Color.GREEN if linked else Color.CYAN)
            if tilted:
                want_vx = want_vy = want_omega = 0
                vx = vy = omega = 0
                heading_target = heading

        # Speed sync: if any wheel can't keep up, slow the whole robot.
        if cfg.SPEED_SYNC:
            slowest = min(local_speed_ratio(), right_ratio if linked else 1.0)
            target_scale = clamp(slowest / 0.9, cfg.SPEED_SYNC_FLOOR, 1.0)
            speed_scale += (target_scale - speed_scale) * (0.1 if target_scale < speed_scale else 0.01)
        want_vx *= speed_scale
        want_vy *= speed_scale

        # Smooth acceleration.
        vx = slew(vx, want_vx, cfg.MAX_ACCEL * dt)
        vy = slew(vy, want_vy, cfg.MAX_ACCEL * dt)
        omega = slew(omega, want_omega, cfg.MAX_ROT_ACCEL * dt)

        # Send to the right hub, then drive our own modules.
        seq = (seq + 1) % 30000
        flags = FLAG_STOP if tilted else FLAG_HOME if Button.A in buttons else 0
        radio.broadcast((seq, int(vx), int(vy), int(omega * 10), flags))

        if tilted:
            stop_modules()
        elif Button.A in buttons:
            for m in modules:
                m.set(0, 0, cfg.LOOP_MS)
        else:
            drive_modules(vx, vy, omega)

        # Status from the right hub.
        status = radio.observe(cfg.STATUS_CHANNEL)
        if status is not None and len(status) >= 2 and status[0] != last_status_seq:
            last_status_seq = status[0]
            right_ratio = status[1] / 100
            last_status_ms = now
        was_linked = linked
        linked = now - last_status_ms < 500
        if linked != was_linked:
            print("right hub", "linked" if linked else "NOT responding")
            hub.light.on(Color.GREEN if linked else Color.CYAN)

        if now - last_report > 2000:
            last_report = now
            print("heading {:.0f} vx {:.0f} vy {:.0f} w {:.0f} sync {:.2f} (L {:.2f} R {:.2f}) {}".format(
                heading, vx, vy, omega, speed_scale, local_speed_ratio(), right_ratio,
                "FO" if field_oriented else "robot"))

        wait(cfg.LOOP_MS)


if LEADER:
    leader()
else:
    follower()

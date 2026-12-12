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
#   View (hold)   re-align: steering goes limp on all four modules, point every
#                 wheel forward by hand, release View: that is the new zero
#
# Slip warning: if a steering motor stays stuck far from its target (the
# moment a gear slips), the controller rumbles three times, the light turns
# orange and the log names the module. Re-align with View to clear it.
#
# Modes switch by themselves (left hub's gyro decides):
#   Right side up   drive. Two short buzzes when it starts.
#   Upside down     the wheels move whatever sits on top of them: left stick
#                   slides it, right stick spins it. One long buzz.
#   On its side /   wheels stopped. The new mode starts once the robot has been
#   turning over    still for MODE_SETTLE_MS and the sticks are released.
#
# Tilt (driving only): leaning over TILT_STOP_DEG stops all wheels (one long
# buzz). If it keeps leaning toward one corner, that corner's wheel is off:
# its module stops and the robot drives on the other three at reduced speed
# (two buzzes; release the sticks first). Level again = all four wheels.
#
# Lights (left hub): green = driving, blue = upside down, white = turning
# over, red = tilted (stopped), violet = wheel off (three wheels), orange =
# slip warning, yellow = re-aligning, cyan = right hub not responding.

from pybricks.hubs import PrimeHub
from pybricks.messaging import BLERadio
from pybricks.parameters import Button, Color, Side
from pybricks.tools import StopWatch, wait

import swerve_config as cfg
from swerve_math import clamp, expo, field_to_robot, module_states, slew, tilt_corner, wrap180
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

# Command message, left -> right:
#   (seq, vx mm/s, vy mm/s, omega x10 deg/s, flags, disabled modules bitmask)
# Status message, right -> left: (last seq seen, slowest wheel speed ratio %,
#                                 slipped modules bitmask)
FLAG_HOME = 1  # point wheels forward and stop
FLAG_STOP = 2  # tilted: let the wheels roll freely and hold steering
FLAG_ALIGN = 4  # steering limp for aligning by hand; zero is set when it clears
SLIP_BIT = {"FL": 1, "FR": 2, "BL": 4, "BR": 8}

modules = [Module(n) for n in cfg.MODULES[NAME]]
positions = cfg.POSITIONS  # all four, so both hubs scale speeds the same way
clock = StopWatch()

print(NAME, "ready, modules:", [m.name for m in modules])


def local_speed_ratio():
    return min(m.speed_ratio for m in modules)


def stop_modules():
    for m in modules:
        m.stop()


def run_modules(flags, vx, vy, omega, disabled):
    """Drives this hub's modules from one command (same on both hubs)."""
    if flags & FLAG_ALIGN:
        for m in modules:
            m.limp()
        return
    if flags & FLAG_STOP:
        stop_modules()
        return
    if flags & FLAG_HOME:
        for m in modules:
            m.set(0, 0, cfg.LOOP_MS)
        return
    states = module_states(vx, vy, omega, positions, cfg.MAX_WHEEL_SPEED, cfg.MIN_MODULE_SPEED)
    for m in modules:
        if disabled & SLIP_BIT[m.name]:
            m.stop()  # wheel off: let it be, the other three drive
        else:
            angle, speed = states[m.name]
            m.set(angle, speed, cfg.LOOP_MS)


def module_report():
    return "  ".join("{} tgt {:.0f} at {:.0f} cmd {:.0f} drv {:.0f}".format(
        m.name, m.target, m.angle(), m.speed_cmd, m.drive.speed()) for m in modules)


def slip_mask():
    mask = 0
    for m in modules:
        if m.slipped:
            mask |= SLIP_BIT[m.name]
    return mask


def slip_names(mask):
    return [n for n, b in SLIP_BIT.items() if mask & b]


# --- Right hub: follow commands ---------------------------------------------

def follower():
    last_seq = None
    last_rx = -10000
    vx = vy = omega = 0
    linked = False
    flags = 0
    disabled = 0
    aligning = False
    reported = 0
    last_report = 0
    hub.light.on(Color.CYAN)
    while True:
        now = clock.time()
        data = radio.observe(cfg.COMMAND_CHANNEL)
        if data is not None and len(data) >= 5 and data[0] != last_seq:
            last_seq, vx, vy, w10, flags = data[:5]
            disabled = data[5] if len(data) >= 6 else 0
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
            if flags & FLAG_ALIGN:
                if not aligning:
                    print("aligning: steering limp")
                    hub.light.on(Color.YELLOW)
                aligning = True
            elif aligning:
                aligning = False
                for m in modules:
                    m.realign()
                reported = 0
                print("aligned: new zero set")
                hub.light.on(Color.GREEN)
            run_modules(flags, vx, vy, omega, disabled)

        mask = slip_mask()
        if mask & ~reported:
            print("SLIP? steering stuck on", slip_names(mask & ~reported))
            hub.light.on(Color.ORANGE)
        reported = mask

        if cfg.DEBUG_MODULES and now - last_report > 1000:
            last_report = now
            print(module_report())

        ratio = int(local_speed_ratio() * 100)
        radio.broadcast((last_seq if last_seq is not None else -1, ratio, mask))
        wait(cfg.LOOP_MS)


# --- Left hub: controller, chassis control, send commands --------------------

DRIVE = "drive"
FLIPPED = "upside down"


def leader():
    from pybricks.iodevices import XboxController

    hub.light.on(Color.MAGENTA)
    print("connecting Xbox controller...")
    pad = XboxController(timeout=None)
    pad.rumble(power=40, duration=100, count=2)
    print("controller connected")

    mode = None  # DRIVE, FLIPPED, or None while turning over / on its side
    pending = None
    pending_since = 0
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
    tilt_state = None  # None, "stopped" (all wheels) or "broken" (one wheel off)
    tilt_since = 0
    level_since = 0
    broken = None  # name of the module with the wheel off
    corner_seen = None
    corner_since = 0
    need_release = False
    aligning = False
    right_slips = 0
    known_slips = 0
    aligned_ms = -10000
    last_debug = 0
    light = None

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
                radio.broadcast((seq, 0, 0, 0, FLAG_STOP, 0))
                stop_modules()
                wait(cfg.LOOP_MS)
            raise
        sticks_free = lx == 0 and ly == 0 and rx == 0

        # Which way up is the robot? Switch modes by itself.
        up = hub.imu.up()
        want_mode = DRIVE if up == Side.TOP else FLIPPED if up == Side.BOTTOM else None
        if want_mode != mode:
            if mode is not None:
                print("turning over: wheels stopped")
                mode = None
            if want_mode != pending:
                pending = want_mode
                pending_since = now
            if pending is not None and now - pending_since > cfg.MODE_SETTLE_MS and sticks_free:
                mode = pending
                hub.imu.reset_heading(0)
                heading_target = 0.0
                field_oriented = mode == DRIVE
                heading_hold = cfg.HEADING_HOLD and mode == DRIVE
                tilt_state = None
                broken = None
                vx = vy = omega = 0
                print("mode:", mode)
                pad.rumble(power=50, duration=300 if mode == FLIPPED else 100,
                           count=1 if mode == FLIPPED else 2)
        else:
            pending = mode

        pressed = buttons - prev_buttons
        prev_buttons = buttons
        if Button.B in pressed and mode == DRIVE:
            field_oriented = not field_oriented
            print("field oriented:", field_oriented)
        if Button.X in pressed and mode == DRIVE:
            heading_hold = not heading_hold
            print("heading hold:", heading_hold)
        if Button.Y in pressed:
            hub.imu.reset_heading(0)
            heading_target = 0.0
            print("heading reset")

        heading = cfg.HEADING_SIGN * hub.imu.heading()  # counterclockwise positive

        # Sticks to wanted motion. Stick up = forward, left = left,
        # right stick right = turn clockwise (negative omega).
        slow = cfg.SLOW_MODE if Button.LB in buttons else 1
        want_vx = expo(ly, cfg.STICK_EXPO) * cfg.MAX_WHEEL_SPEED * slow
        want_vy = -expo(lx, cfg.STICK_EXPO) * cfg.MAX_WHEEL_SPEED * slow
        want_omega = -expo(rx, cfg.STICK_EXPO) * cfg.MAX_ROTATION * slow

        if mode == FLIPPED:
            # Upside down, the object on the wheels is the "ground": it moves
            # opposite to how the robot would drive, and being flipped mirrors
            # one axis and the turn direction. Together, one axis cancels out.
            scale = cfg.CONVEYOR_SPEED / cfg.MAX_WHEEL_SPEED
            want_vx *= scale
            want_vy *= scale
            want_omega *= cfg.CONVEYOR_ROTATION / cfg.MAX_ROTATION
            if cfg.CONVEYOR_FLIP_AXIS == "x":
                want_vx = -want_vx
            else:
                want_vy = -want_vy
        elif field_oriented:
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

        # Tilt (driving only): stop everything, then work out if a wheel came off.
        if cfg.TILT_STOP and mode == DRIVE:
            pitch, roll = hub.imu.tilt()
            lean = max(abs(pitch), abs(roll))
            if tilt_state is None and lean > cfg.TILT_STOP_DEG:
                tilt_state = "stopped"
                tilt_since = now
                level_since = now
                print("TILTED (pitch {:.0f}, roll {:.0f}): wheels stopped".format(pitch, roll))
                pad.rumble(power=80, duration=400, count=1)
            elif tilt_state is not None:
                corner = tilt_corner(pitch, roll, cfg.TILT_FRONT_DOWN_SIGN,
                                     cfg.TILT_LEFT_DOWN_SIGN, cfg.TILT_CORNER_RATIO)
                if lean < cfg.TILT_CORNER_MIN_DEG:
                    corner = None  # too level to be a missing wheel
                # The same corner must stay low for TILT_CORNER_MS.
                if corner != corner_seen:
                    corner_seen = corner
                    corner_since = now
                if lean > cfg.TILT_RESUME_DEG or not sticks_free:
                    level_since = now
                if now - level_since > cfg.TILT_RESUME_MS:
                    print("level again: driving on all four wheels")
                    tilt_state = None
                    broken = None
                elif (tilt_state == "stopped" and cfg.BROKEN_WHEEL_MODE and corner
                      and lean < cfg.BROKEN_WHEEL_MAX_DEG and now - corner_since > cfg.TILT_CORNER_MS):
                    tilt_state = "broken"
                    broken = corner
                    need_release = True
                    print("wheel off at", corner, "(pitch {:.0f}, roll {:.0f}): driving on three wheels,"
                          " release the sticks first".format(pitch, roll))
                    pad.rumble(power=80, duration=250, count=2)
                elif tilt_state == "broken" and lean > cfg.BROKEN_WHEEL_MAX_DEG:
                    # Only leaning a lot more ends three-wheel mode early; small
                    # wobbles while driving on three wheels are expected.
                    tilt_state = "stopped"
                    tilt_since = now
                    broken = None
                    print("leaning a lot more (tipping?): all wheels stopped")
                    pad.rumble(power=80, duration=400, count=1)
        if tilt_state == "broken":
            if sticks_free:
                need_release = False
            if need_release:
                want_vx = want_vy = want_omega = 0
            want_vx *= cfg.BROKEN_WHEEL_SPEED
            want_vy *= cfg.BROKEN_WHEEL_SPEED
            want_omega *= cfg.BROKEN_WHEEL_SPEED

        stopped = mode is None or tilt_state == "stopped"
        if stopped or Button.A in buttons:
            want_vx = want_vy = want_omega = 0
        if stopped:
            vx = vy = omega = 0
            heading_target = heading

        # Re-align: hold View, align wheels by hand, release.
        if Button.VIEW in buttons:
            if not aligning:
                print("aligning: steering limp, point all wheels forward, then release View")
            aligning = True
            want_vx = want_vy = want_omega = 0
            vx = vy = omega = 0
        elif aligning:
            aligning = False
            for m in modules:
                m.realign()
            known_slips = 0
            aligned_ms = now
            heading_target = heading
            print("aligned: new zero set")
            pad.rumble(power=40, duration=100, count=1)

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
        if aligning:
            flags = FLAG_ALIGN
        elif stopped:
            flags = FLAG_STOP
        elif Button.A in buttons:
            flags = FLAG_HOME
        else:
            flags = 0
        disabled = SLIP_BIT[broken] if broken else 0
        radio.broadcast((seq, int(vx), int(vy), int(omega * 10), flags, disabled))
        run_modules(flags, vx, vy, omega, disabled)

        # Status from the right hub.
        status = radio.observe(cfg.STATUS_CHANNEL)
        if status is not None and len(status) >= 2 and status[0] != last_status_seq:
            last_status_seq = status[0]
            right_ratio = status[1] / 100
            right_slips = status[2] if len(status) >= 3 else 0
            last_status_ms = now
        was_linked = linked
        linked = now - last_status_ms < 500
        if linked != was_linked:
            print("right hub", "linked" if linked else "NOT responding")

        # Slip warning for any module on either hub.
        slips = slip_mask() | right_slips
        if aligning or now - aligned_ms < 500:
            slips = slip_mask()  # right hub's report may still be from before
        new = slips & ~known_slips
        if new:
            print("SLIP? steering stuck on", slip_names(new), "- hold View to re-align")
            pad.rumble(power=70, duration=120, count=3)
        known_slips = slips

        # One light for the most important state.
        if not linked:
            color = Color.CYAN
        elif aligning:
            color = Color.YELLOW
        elif mode is None:
            color = Color.WHITE
        elif tilt_state == "stopped":
            color = Color.RED
        elif tilt_state == "broken":
            color = Color.VIOLET
        elif known_slips:
            color = Color.ORANGE
        elif mode == FLIPPED:
            color = Color.BLUE
        else:
            color = Color.GREEN
        if color != light:
            hub.light.on(color)
            light = color

        if now - last_report > 2000:
            last_report = now
            print("{} heading {:.0f} vx {:.0f} vy {:.0f} w {:.0f} sync {:.2f} (L {:.2f} R {:.2f}){}{}".format(
                mode or "turning over", heading, vx, vy, omega, speed_scale,
                local_speed_ratio(), right_ratio,
                " FO" if field_oriented and mode == DRIVE else "",
                " wheel off: " + broken if broken else ""))
        if cfg.DEBUG_MODULES and now - last_debug > 1000:
            last_debug = now
            print(module_report())

        wait(cfg.LOOP_MS)


if LEADER:
    leader()
else:
    follower()

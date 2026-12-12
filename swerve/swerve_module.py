# One swerve module (steer motor + drive motor) on a hub.

from pybricks.parameters import Port
from pybricks.pupdevices import Motor

import swerve_config as cfg
from swerve_math import clamp, cosine_scale, optimize

PORTS = {"A": Port.A, "B": Port.B, "C": Port.C, "D": Port.D, "E": Port.E, "F": Port.F}

# Drive motor degrees per mm of wheel travel.
DEG_PER_MM = 360 / cfg.WHEEL_CIRCUMFERENCE_MM / cfg.DRIVE_GEAR


class Module:
    def __init__(self, name):
        self.name = name
        hub_name = [h for h, mods in cfg.MODULES.items() if name in mods][0]
        steer_port, drive_port, self.steer_sign, self.drive_sign = cfg.MODULES[hub_name][name]
        self.coupling = cfg.COUPLING[name]

        self.steer = Motor(PORTS[steer_port], reset_angle=False)
        self.drive = Motor(PORTS[drive_port], reset_angle=False)

        # Modules are pointed straight forward by hand before starting.
        self.steer.reset_angle(0)
        self.drive.reset_angle(0)

        # Fast acceleration on the drive so coupling compensation keeps up.
        # Smooth driving comes from the chassis acceleration limit instead.
        self.drive.control.limits(acceleration=5000)

        self.target = 0.0  # continuous module angle target, degrees
        self.speed_cmd = 0.0  # last wheel speed command, mm/s
        self.speed_ratio = 1.0  # measured / commanded, for speed sync
        self.stuck_ms = 0  # how long steering has been far behind its target
        self.slipped = False  # latched until realign()

    # Module angle in degrees, counterclockwise positive.
    def angle(self):
        return self.steer_sign * self.steer.angle() / cfg.STEER_RATIO

    def set(self, angle, speed, dt_ms):
        """Points the module at angle (deg, or None to keep) at speed (mm/s)."""
        if angle is None:
            wanted = self.target
            speed = 0
        else:
            wanted, speed = optimize(angle, speed, self.target)

        # Limit how fast the module turns, to spare the steering gears.
        max_step = cfg.MAX_STEER_RATE * dt_ms / 1000
        self.target += clamp(wanted - self.target, -max_step, max_step)
        self.steer.track_target(self.steer_sign * self.target * cfg.STEER_RATIO)

        # Don't drive the wheel the wrong way while steering catches up.
        error = wanted - self.angle()
        speed = cosine_scale(speed, error, cfg.STEER_HOLD_ERROR)
        self.speed_cmd = speed

        # Coupling compensation: cancel the wheel roll caused by turning.
        module_rate_raw = self.steer.speed() / cfg.STEER_RATIO
        self.drive.run(self.drive_sign * speed * DEG_PER_MM + self.coupling * module_rate_raw)

        self._update_speed_ratio(module_rate_raw)
        self._check_slip(dt_ms)

    def _check_slip(self, dt_ms):
        # Stuck = far behind AND barely moving. A motor that is still catching
        # up after a fast direction change is moving quickly, so it's not stuck.
        moving = abs(self.steer.speed()) / cfg.STEER_RATIO > cfg.SLIP_MIN_RATE
        if abs(self.target - self.angle()) > cfg.SLIP_ERROR_DEG and not moving:
            self.stuck_ms += dt_ms
        else:
            self.stuck_ms = 0
        if self.stuck_ms >= cfg.SLIP_TIME_MS and not self.slipped:
            self.slipped = True
            return True
        return False

    def _update_speed_ratio(self, module_rate_raw):
        if abs(self.speed_cmd) < cfg.SPEED_SYNC_MIN_CMD:
            # Not enough to judge: drift back toward 1.
            self.speed_ratio += (1 - self.speed_ratio) * 0.02
            return
        wheel_rate = self.drive.speed() - self.coupling * module_rate_raw
        measured = self.drive_sign * wheel_rate / DEG_PER_MM
        ratio = clamp(measured / self.speed_cmd, 0, 1.2)
        self.speed_ratio += (ratio - self.speed_ratio) * 0.05

    def stop(self):
        """Lets the wheel roll freely and holds the steering where it is."""
        self.speed_cmd = 0
        self.speed_ratio = 1.0  # don't let a stopped wheel slow the others
        self.drive.stop()
        self.steer.hold()

    def limp(self):
        """Lets steering and wheel turn freely, for aligning by hand."""
        self.speed_cmd = 0
        self.steer.stop()
        self.drive.stop()

    def realign(self):
        """Makes the current steering position the new zero (wheel forward)."""
        self.steer.reset_angle(0)
        self.target = 0.0
        self.stuck_ms = 0
        self.slipped = False
        self.steer.hold()

    def home(self):
        """Turns back to 0 (wheel forward) the short way."""
        self.target = self.target - ((self.target + 180) % 360 - 180)
        self.steer.run_target(cfg.MAX_STEER_RATE * cfg.STEER_RATIO,
                              self.steer_sign * self.target * cfg.STEER_RATIO)

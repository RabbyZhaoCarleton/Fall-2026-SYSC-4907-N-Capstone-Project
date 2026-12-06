"""Mecanum wheel kinematics (no ROS imports, so it is unit-testable anywhere).

Same convention as the ESP32 firmware and motor_comms/PiLogic.py, and the same
formulas as web/js/kinematics.js (the GUI uses those to turn /cmd_vel into the
"commanded" speed of each wheel).

Wheel order everywhere: front_left, front_right, rear_left, rear_right.
Robot frame: x forward, y left, z up (REP 103). Positive wheel speed = the
wheel rolls the robot forward.

    inverse (body -> wheels), r = wheel radius, k = lx + ly:
        w_fl = (vx - vy - k*wz) / r
        w_fr = (vx + vy + k*wz) / r
        w_rl = (vx + vy - k*wz) / r
        w_rr = (vx - vy + k*wz) / r

    forward (wheels -> body), the exact inverse of the above:
        vx = r/4       * ( w_fl + w_fr + w_rl + w_rr)
        vy = r/4       * (-w_fl + w_fr + w_rl - w_rr)
        wz = r/(4*k)   * (-w_fl + w_fr - w_rl + w_rr)
"""

from dataclasses import dataclass


@dataclass
class MecanumGeometry:
    wheel_radius: float = 0.040   # m
    lx: float = 0.075             # m, half wheelbase
    ly: float = 0.10              # m, half track


def body_to_wheels(vx, vy, wz, g: MecanumGeometry):
    """Body velocity (m/s, m/s, rad/s) -> wheel speeds [fl, fr, rl, rr] in rad/s."""
    k = g.lx + g.ly
    r = g.wheel_radius
    return [
        (vx - vy - k * wz) / r,
        (vx + vy + k * wz) / r,
        (vx + vy - k * wz) / r,
        (vx - vy + k * wz) / r,
    ]


def wheels_to_body(w, g: MecanumGeometry):
    """Wheel speeds [fl, fr, rl, rr] in rad/s -> body velocity (vx, vy, wz)."""
    fl, fr, rl, rr = w
    k = g.lx + g.ly
    r = g.wheel_radius
    vx = r / 4.0 * (fl + fr + rl + rr)
    vy = r / 4.0 * (-fl + fr + rl - rr)
    wz = r / (4.0 * k) * (-fl + fr - rl + rr)
    return vx, vy, wz

// =============================================================================
// kinematics.js – mecanum wheel kinematics and small geometry helpers
//
// Same formulas as maze_gcs/kinematics.py, the ESP32 firmware and
// motor_comms/PiLogic.py. Wheel order everywhere: FL, FR, RL, RR.
// Robot frame (REP 103): x forward, y left, z up. A positive wheel speed rolls
// the robot forward.
// =============================================================================

export const WHEEL_KEYS = ['front_left', 'front_right', 'rear_left', 'rear_right'];
export const WHEEL_SHORT = { front_left: 'FL', front_right: 'FR', rear_left: 'RL', rear_right: 'RR' };
export const WHEEL_LABEL = {
  front_left: 'Front left', front_right: 'Front right', rear_left: 'Rear left', rear_right: 'Rear right',
};

/** Body velocity (m/s, m/s, rad/s) -> wheel speeds [fl, fr, rl, rr] in rad/s. */
export function bodyToWheels(vx, vy, wz, g) {
  const k = g.lx + g.ly, r = g.wheel_radius;
  return [
    (vx - vy - k * wz) / r,
    (vx + vy + k * wz) / r,
    (vx + vy - k * wz) / r,
    (vx - vy + k * wz) / r,
  ];
}

/** Wheel speeds [fl, fr, rl, rr] (rad/s) -> body velocity {vx, vy, wz}. */
export function wheelsToBody(w, g) {
  const [fl, fr, rl, rr] = w;
  const k = g.lx + g.ly, r = g.wheel_radius;
  return {
    vx: r / 4 * (fl + fr + rl + rr),
    vy: r / 4 * (-fl + fr + rl - rr),
    wz: r / (4 * k) * (-fl + fr - rl + rr),
  };
}

/** Plain-language description of a body motion, for Simple mode. */
export function describeMotion(vx, vy, wz) {
  const lin = Math.hypot(vx, vy);
  if (lin < 0.01 && Math.abs(wz) < 0.05) return 'Standing still';
  const parts = [];
  if (lin >= 0.01) {
    const ang = Math.atan2(vy, vx) * 180 / Math.PI;
    let dir;
    if (Math.abs(ang) < 22.5) dir = 'forward';
    else if (Math.abs(ang) > 157.5) dir = 'backward';
    else if (ang >= 67.5 && ang <= 112.5) dir = 'sideways left';
    else if (ang <= -67.5 && ang >= -112.5) dir = 'sideways right';
    else dir = `diagonally ${ang > 0 ? 'left' : 'right'}-${Math.abs(ang) < 90 ? 'forward' : 'backward'}`;
    parts.push(`Driving ${dir} at ${lin.toFixed(2)} m/s`);
  }
  if (Math.abs(wz) >= 0.05) parts.push(`${parts.length ? 'while turning' : 'Turning on the spot'} ${wz > 0 ? 'left' : 'right'} (${(wz * 180 / Math.PI).toFixed(0)}°/s)`);
  return parts.join(' ');
}

// ----------------------------------------------------------------- quaternions
export function yawFromQuat(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
export function rpyFromQuat(q) {
  const roll = Math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
  const s = 2 * (q.w * q.y - q.z * q.x);
  const pitch = Math.abs(s) >= 1 ? Math.sign(s) * Math.PI / 2 : Math.asin(s);
  return { roll, pitch, yaw: yawFromQuat(q) };
}
/** 2D transform {x, y, yaw} composition: a ∘ b (apply b, then a). */
export function compose(a, b) {
  const c = Math.cos(a.yaw), s = Math.sin(a.yaw);
  return { x: a.x + c * b.x - s * b.y, y: a.y + s * b.x + c * b.y, yaw: wrap(a.yaw + b.yaw) };
}
export function wrap(a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }
export const deg = (r) => r * 180 / Math.PI;

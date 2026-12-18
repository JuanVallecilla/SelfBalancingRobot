// Wheeled inverted pendulum: body pitch plus wheel travel along the floor.
//
// State: x (axle position, m), v (dx/dt), th (body pitch, rad, positive leaning
// toward +x, the way the HC-SR04 faces), w (dth/dt). Wheels roll without
// slipping. Includes the gear motors' rotor inertia, back-EMF and friction, the
// L298N's voltage drop, and floor/wall contact for the chassis.
import {
  CONTACT_POINTS,
  IMU_AT,
  MOTOR,
  SONAR_AT,
  WHEEL,
  WHEEL_RADIUS,
  bodyMassProperties,
} from './robot.js';

export const G = 9.81;
const DEG = Math.PI / 180;

const CONTACT_STIFFNESS = 5000; // N/m
const CONTACT_DAMPING = 40; // N s/m
const CONTACT_FRICTION = 0.6;

// Friction torque in one gearbox, opposing the wheel's turn relative to the body.
function gearFriction(omega) {
  const stick = MOTOR.coulombFriction +
    (MOTOR.staticFriction - MOTOR.coulombFriction) * Math.exp(-((omega / 0.5) ** 2));
  return -stick * Math.tanh(omega / 0.05) - MOTOR.viscous * omega;
}

// Average torque from one L298N channel. drive: +1/-1 = powered toward +x/-x,
// 0 = braking (both inputs equal), null = coasting. Between PWM pulses the
// current decays through the flyback diodes, so torque scales with duty.
export function motorTorque(drive, duty, omega, supplyVoltage) {
  if (drive === null || duty <= 0) return 0;
  const vs = Math.max(0, supplyVoltage - MOTOR.driverDrop);
  const current = (drive * vs - MOTOR.ke * omega) / MOTOR.resistance;
  return duty * MOTOR.efficiency * MOTOR.ke * current;
}

export class Physics {
  constructor({ batteryShift = 0, supplyVoltage = 6.0, wallX = 1.5 } = {}) {
    this.r = WHEEL_RADIUS;
    this.supplyVoltage = supplyVoltage;
    this.wallX = wallX;
    this.setBatteryShift(batteryShift);
    this.t = 0;
    // Resting on its front deck, the README's starting position.
    this.s = { x: 0, v: 0, th: 40 * DEG, w: 0 };
    this.acc = { x: 0, th: 0 }; // latest accelerations, for the accelerometer model
    // Inputs, held constant across a step
    this.drives = [{ drive: null, duty: 0 }, { drive: null, duty: 0 }];
    this.push = null; // { u, v, target: [x, y] } spring the user drags
    this.shove = null; // { u, v, fx, until } short horizontal push
    this.hand = null; // { th, x } a hand holding the robot at an angle
    this.motorTorqueNow = 0;
  }

  setBatteryShift(shift) {
    this.batteryShift = shift;
    const body = bodyMassProperties(shift);
    this.mb = body.mass;
    this.com = body.com;
    this.l = Math.hypot(body.com[0], body.com[1]);
    this.phi0 = Math.atan2(body.com[0], body.com[1]);
    this.Ib = body.inertia;
    this.Jm = 2 * MOTOR.rotorInertia;
    this.A = 2 * WHEEL.mass + this.mb + (2 * WHEEL.inertia + this.Jm) / (this.r * this.r);
    this.B = this.Ib + this.mb * this.l * this.l + this.Jm;
  }

  // Pitch at which the centre of mass sits right above the axle.
  get balanceAngle() {
    return -this.phi0;
  }

  point(u, v, s = this.s) {
    const c = Math.cos(s.th);
    const sn = Math.sin(s.th);
    return [s.x + u * c + v * sn, this.r + v * c - u * sn];
  }

  pointVelocity(u, v, s = this.s) {
    const c = Math.cos(s.th);
    const sn = Math.sin(s.th);
    return [s.v + s.w * (-u * sn + v * c), s.w * (-v * sn - u * c)];
  }

  // Specific force (what an accelerometer reads, m/s^2) at a body point, world frame.
  specificForce(u, v, s = this.s) {
    const c = Math.cos(s.th);
    const sn = Math.sin(s.th);
    const w2 = s.w * s.w;
    const ax = this.acc.x + this.acc.th * (-u * sn + v * c) + w2 * (-u * c - v * sn);
    const ay = this.acc.th * (-v * sn - u * c) + w2 * (-v * c + u * sn);
    return [ax, ay + G];
  }

  derivatives(s, out) {
    const { r, mb, l } = this;
    const c = Math.cos(s.th);
    const sn = Math.sin(s.th);
    let qx = 0;
    let qth = 0;

    const addForce = (u, v, fx, fy) => {
      qx += fx;
      qth += fx * (-u * sn + v * c) + fy * (-v * sn - u * c);
    };

    // Motors and gearboxes act between the wheels and the body.
    const omega = s.v / r - s.w;
    let tau = 0;
    for (const d of this.drives) tau += motorTorque(d.drive, d.duty, omega, this.supplyVoltage);
    this.motorTorqueNow = tau;
    tau += 2 * gearFriction(omega);
    qx += tau / r;
    qth -= tau;

    // Rolling resistance of the tyres.
    qx -= 0.04 * Math.tanh(s.v / 0.005) + 0.05 * s.v;

    // Chassis against the floor (y = 0) and the wall (x = wallX).
    for (const [u, v] of CONTACT_POINTS) {
      const px = s.x + u * c + v * sn;
      const py = r + v * c - u * sn;
      if (py < 0 || px > this.wallX) {
        const vx = s.v + s.w * (-u * sn + v * c);
        const vy = s.w * (-v * sn - u * c);
        if (py < 0) {
          const n = Math.max(0, -CONTACT_STIFFNESS * py - CONTACT_DAMPING * vy);
          addForce(u, v, -CONTACT_FRICTION * n * Math.tanh(vx / 0.01), n);
        }
        if (px > this.wallX) {
          const n = Math.max(0, CONTACT_STIFFNESS * (px - this.wallX) + CONTACT_DAMPING * vx);
          addForce(u, v, -n, -CONTACT_FRICTION * n * Math.tanh(vy / 0.01));
        }
      }
    }
    // Front of the wheels against the wall.
    if (s.x + r > this.wallX) qx -= Math.max(0, CONTACT_STIFFNESS * (s.x + r - this.wallX) + CONTACT_DAMPING * s.v);

    // The user's drag: a soft spring from a point on the body to the pointer.
    if (this.push) {
      const { u, v, target } = this.push;
      const px = s.x + u * c + v * sn;
      const py = r + v * c - u * sn;
      const vx = s.v + s.w * (-u * sn + v * c);
      const vy = s.w * (-v * sn - u * c);
      let fx = 60 * (target[0] - px) - 1.5 * vx;
      let fy = 60 * (target[1] - py) - 1.5 * vy;
      const mag = Math.hypot(fx, fy);
      if (mag > 6) {
        fx *= 6 / mag;
        fy *= 6 / mag;
      }
      this.push.force = [fx, fy];
      addForce(u, v, fx, fy);
    }

    if (this.shove && this.t < this.shove.until) addForce(this.shove.u, this.shove.v, this.shove.fx, 0);

    // A hand holding the robot: steers the pitch and keeps it from rolling away.
    if (this.hand) {
      qth += 2.5 * (this.hand.th - s.th) - 0.12 * s.w;
      qx -= 2 * s.v;
    }

    const psi = s.th + this.phi0;
    const cp = Math.cos(psi);
    const sp = Math.sin(psi);
    const C = mb * l * cp - this.Jm / r;
    const r1 = mb * l * sp * s.w * s.w + qx;
    const r2 = mb * G * l * sp + qth;
    const det = this.A * this.B - C * C;
    out.v = s.v;
    out.ax = (this.B * r1 - C * r2) / det;
    out.w = s.w;
    out.ath = (this.A * r2 - C * r1) / det;
    return out;
  }

  // One RK4 step of dt seconds.
  step(dt) {
    const s = this.s;
    const k1 = this.derivatives(s, {});
    const s2 = { x: s.x + 0.5 * dt * k1.v, v: s.v + 0.5 * dt * k1.ax, th: s.th + 0.5 * dt * k1.w, w: s.w + 0.5 * dt * k1.ath };
    const k2 = this.derivatives(s2, {});
    const s3 = { x: s.x + 0.5 * dt * k2.v, v: s.v + 0.5 * dt * k2.ax, th: s.th + 0.5 * dt * k2.w, w: s.w + 0.5 * dt * k2.ath };
    const k3 = this.derivatives(s3, {});
    const s4 = { x: s.x + dt * k3.v, v: s.v + dt * k3.ax, th: s.th + dt * k3.w, w: s.w + dt * k3.ath };
    const k4 = this.derivatives(s4, {});
    s.x += (dt / 6) * (k1.v + 2 * k2.v + 2 * k3.v + k4.v);
    s.v += (dt / 6) * (k1.ax + 2 * k2.ax + 2 * k3.ax + k4.ax);
    s.th += (dt / 6) * (k1.w + 2 * k2.w + 2 * k3.w + k4.w);
    s.w += (dt / 6) * (k1.ath + 2 * k2.ath + 2 * k3.ath + k4.ath);
    this.acc.x = k1.ax;
    this.acc.th = k1.ath;
    this.derivatives(s, {}); // refresh motorTorqueNow and push.force for readouts
    this.t += dt;
  }

  // Wheel speed relative to the body (rad/s), what the motors see.
  get wheelOmega() {
    return this.s.v / this.r - this.s.w;
  }

  imuSpecificForce() {
    return this.specificForce(IMU_AT[0], IMU_AT[1]);
  }

  // Distance (cm) from the HC-SR04 to whatever its beam hits first, or -1.
  sonarDistance() {
    const [sx, sy] = this.point(SONAR_AT[0], SONAR_AT[1]);
    const dirX = Math.cos(this.s.th);
    const dirY = -Math.sin(this.s.th);
    let best = Infinity;
    if (dirX > 0.05) best = Math.min(best, (this.wallX - sx) / dirX);
    // The floor shows up once the beam's lower edge (about 7 degrees down) reaches it.
    const down = Math.sin(this.s.th + 7 * DEG);
    if (down > 0.02 && sy > 0) best = Math.min(best, sy / down);
    if (best < 0.02 || best > 4) return -1;
    return best * 100;
  }
}

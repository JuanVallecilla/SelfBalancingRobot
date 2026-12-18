// The robot as built in the README photos: a round double-deck chassis on two
// 65 mm wheels, with 25GA 6 V 280 RPM gear motors, an L298N, an Arduino Mega,
// an MPU-6050 and an HC-SR04 on a cardboard mast.
//
// Body frame: u points forward (where the HC-SR04 looks), v up from the axle,
// w to the robot's left. Units: metres, kilograms, seconds.
//
// Masses and positions are estimates from the parts list and photos; the
// physics model derives the body's centre of mass and inertia from them, and
// the 3D view draws the same parts, so moving one moves both.

export const WHEEL_RADIUS = 0.0325;
export const WHEEL_WIDTH = 0.026;
export const TRACK = 0.17; // wheel centre to wheel centre
export const DECK_RADIUS = 0.07;
export const DECK_HEIGHTS = [0.016, 0.048, 0.08]; // underside of each acrylic deck above the axle
export const DECK_THICKNESS = 0.003;

// Parts that make up the body (everything except the two wheels).
// size: [u, v, w] extent of the box used for its inertia.
export const PARTS = [
  { id: 'motors', mass: 0.17, at: [0, 0], size: [0.025, 0.025, 0.13] },
  { id: 'deck0', mass: 0.045, at: [0, DECK_HEIGHTS[0] + 0.0015], disc: DECK_RADIUS },
  { id: 'deck1', mass: 0.045, at: [0, DECK_HEIGHTS[1] + 0.0015], disc: DECK_RADIUS },
  { id: 'deck2', mass: 0.045, at: [0, DECK_HEIGHTS[2] + 0.0015], disc: DECK_RADIUS },
  { id: 'standoffs', mass: 0.02, at: [0, 0.05], size: [0.1, 0.064, 0.1] },
  { id: 'batteryPack', mass: 0.105, at: [0, 0.027], size: [0.058, 0.015, 0.062] },
  { id: 'mega', mass: 0.037, at: [0, 0.058], size: [0.053, 0.015, 0.102] },
  { id: 'battery9v', mass: 0.046, at: [-0.03, 0.096], size: [0.017, 0.026, 0.048] },
  { id: 'l298n', mass: 0.033, at: [0.01, 0.0965], size: [0.043, 0.027, 0.043] },
  { id: 'breadboard', mass: 0.012, at: [0.012, 0.0875], size: [0.035, 0.009, 0.047] },
  { id: 'mast', mass: 0.018, at: [0.012, 0.13], size: [0.028, 0.095, 0.06] },
  { id: 'sonar', mass: 0.009, at: [0.03, 0.155], size: [0.012, 0.02, 0.045] },
  { id: 'wires', mass: 0.02, at: [0, 0.07], size: [0.1, 0.06, 0.1] },
];

// Where the MPU-6050 sits (on the mini breadboard) and where the HC-SR04 looks from.
export const IMU_AT = [0.012, 0.093];
export const SONAR_AT = [0.038, 0.155];

// Points that can touch the floor or the wall: deck rims, mast corners, sonar.
export const CONTACT_POINTS = [
  ...DECK_HEIGHTS.flatMap((v) => [
    [DECK_RADIUS, v],
    [-DECK_RADIUS, v],
    [DECK_RADIUS, v + DECK_THICKNESS],
    [-DECK_RADIUS, v + DECK_THICKNESS],
  ]),
  [-0.002, 0.178],
  [0.026, 0.178],
  [0.044, 0.165],
  [-0.06, 0.13],
];

// The 25GA-370 gear motors and the L298N, per motor, referred to the output shaft.
export const MOTOR = {
  resistance: 4.5, // ohm (about 1.3 A stall at 6 V)
  ke: 0.205, // V per rad/s: 280 RPM no-load at 6 V
  efficiency: 0.7, // gearbox
  rotorInertia: 3e-7 * 21 * 21, // kg m^2, rotor through the ~1:21 gearbox
  staticFriction: 0.022, // N m to break away (sets the PWM deadband)
  coulombFriction: 0.016, // N m while turning
  viscous: 2e-4, // N m per rad/s
  driverDrop: 1.8, // V lost across the L298N's transistors
};

export const WHEEL = { mass: 0.03, inertia: 1.9e-5 }; // each, inertia about the axle

// Mass properties of the body for a given 9 V battery shift (metres along u).
export function bodyMassProperties(batteryShift = 0) {
  let mass = 0;
  let mu = 0;
  let mv = 0;
  const parts = PARTS.map((p) =>
    p.id === 'battery9v' ? { ...p, at: [p.at[0] + batteryShift, p.at[1]] } : p,
  );
  for (const p of parts) {
    mass += p.mass;
    mu += p.mass * p.at[0];
    mv += p.mass * p.at[1];
  }
  const com = [mu / mass, mv / mass];
  let inertia = 0; // about the centre of mass, pitch axis (w)
  for (const p of parts) {
    const du = p.at[0] - com[0];
    const dv = p.at[1] - com[1];
    let own;
    if (p.disc) own = (p.mass * p.disc * p.disc) / 4;
    else own = (p.mass * (p.size[0] ** 2 + p.size[1] ** 2)) / 12;
    inertia += own + p.mass * (du * du + dv * dv);
  }
  return { mass, com, inertia };
}

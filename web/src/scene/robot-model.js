// 3D model of the robot from the README photos, built from primitives.
//
// Scene axes: x forward (the way the HC-SR04 looks), y up, z to the robot's
// right. The body group's local axes match the physics body frame
// (x = u forward, y = v up from the axle), so a grab point found by a raycast
// in body space can be handed to the physics as-is.
import * as THREE from 'three';
import { DECK_HEIGHTS, DECK_RADIUS, DECK_THICKNESS, PARTS, TRACK, WHEEL_RADIUS, WHEEL_WIDTH } from '../sim/robot.js';
import * as tex from './textures.js';

const part = (id) => PARTS.find((p) => p.id === id);

function box(w, h, d, material) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), material);
  m.castShadow = true;
  m.receiveShadow = true;
  return m;
}

function cylinder(r, length, material, segments = 24) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, length, segments), material);
  m.castShadow = true;
  m.receiveShadow = true;
  return m;
}

// Cylinder lying along z (axle direction).
function axleCylinder(r, length, material, segments = 28) {
  const m = cylinder(r, length, material, segments);
  m.rotation.x = Math.PI / 2;
  return m;
}

function wire(points, color, radius = 0.0009) {
  const curve = new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(...p)));
  const m = new THREE.Mesh(
    new THREE.TubeGeometry(curve, 40, radius, 6, false),
    new THREE.MeshStandardMaterial({ color, roughness: 0.55 }),
  );
  m.castShadow = true;
  return m;
}

function materials() {
  return {
    acrylic: new THREE.MeshPhysicalMaterial({
      color: 0xf4fbff,
      roughness: 0.08,
      transmission: 0.92,
      thickness: 0.003,
      ior: 1.49,
      transparent: true,
      opacity: 0.95,
      clearcoat: 1,
      clearcoatRoughness: 0.1,
    }),
    brass: new THREE.MeshStandardMaterial({ color: 0xc9a227, metalness: 0.9, roughness: 0.3 }),
    steel: new THREE.MeshStandardMaterial({ color: 0xc9ced3, metalness: 0.95, roughness: 0.28 }),
    darkSteel: new THREE.MeshStandardMaterial({ color: 0x5c6166, metalness: 0.8, roughness: 0.4 }),
    black: new THREE.MeshStandardMaterial({ color: 0x141414, roughness: 0.55 }),
    blackPlastic: new THREE.MeshStandardMaterial({ color: 0x1d1d1f, roughness: 0.35 }),
    blueTerm: new THREE.MeshStandardMaterial({ color: 0x1f7ae0, roughness: 0.4 }),
    rim: new THREE.MeshStandardMaterial({ color: 0x1565c0, metalness: 0.35, roughness: 0.32 }),
    cap: new THREE.MeshStandardMaterial({ color: 0x23262a, roughness: 0.45 }),
  };
}

function buildWheel(m) {
  const wheel = new THREE.Group();
  // Tyre: rounded profile turned around the axle.
  const r = WHEEL_RADIUS;
  const half = WHEEL_WIDTH / 2;
  const profile = [];
  const inner = 0.0235;
  profile.push(new THREE.Vector2(inner, -half));
  for (let i = 0; i <= 8; i++) {
    const a = -Math.PI / 2 + (i / 8) * (Math.PI / 2);
    profile.push(new THREE.Vector2(r - 0.004 + Math.cos(a) * 0.004, -half + 0.004 + Math.sin(a) * 0.004));
  }
  for (let i = 0; i <= 8; i++) {
    const a = (i / 8) * (Math.PI / 2);
    profile.push(new THREE.Vector2(r - 0.004 + Math.cos(a) * 0.004, half - 0.004 + Math.sin(a) * 0.004));
  }
  profile.push(new THREE.Vector2(inner, half));
  const treadTex = tex.tread();
  treadTex.repeat.set(4, 1);
  const tyreGeom = new THREE.LatheGeometry(profile, 72);
  const tyre = new THREE.Mesh(
    tyreGeom,
    new THREE.MeshStandardMaterial({ color: 0x2a2a2a, map: treadTex, bumpMap: treadTex, bumpScale: 2, roughness: 0.9 }),
  );
  tyre.rotation.x = Math.PI / 2; // lathe axis is y; the axle is z
  tyre.castShadow = true;
  tyre.receiveShadow = true;
  wheel.add(tyre);

  // Blue rim with spokes.
  const rimRing = axleCylinder(inner, WHEEL_WIDTH * 0.8, m.rim, 48);
  rimRing.scale.set(1, 1, 1);
  wheel.add(rimRing);
  const face = axleCylinder(0.02, 0.004, m.cap, 36);
  face.position.z = half - 0.004;
  wheel.add(face);
  for (let i = 0; i < 6; i++) {
    const spoke = box(0.004, 0.036, 0.003, m.rim);
    spoke.rotation.z = (i / 6) * Math.PI;
    spoke.position.z = half - 0.001;
    wheel.add(spoke);
  }
  const hub = axleCylinder(0.007, 0.008, m.steel);
  hub.position.z = half;
  wheel.add(hub);
  return wheel;
}

export function buildRobot() {
  const m = materials();
  const robot = new THREE.Group();
  const body = new THREE.Group();
  robot.add(body);
  const pickables = [];

  // --- motors (25GA gear motors on the axle line, under the bottom deck)
  for (const side of [-1, 1]) {
    const can = axleCylinder(0.0118, 0.042, m.steel);
    can.position.z = side * 0.028;
    body.add(can);
    const gearbox = axleCylinder(0.0125, 0.022, m.brass);
    gearbox.position.z = side * 0.06;
    body.add(gearbox);
    const bracket = box(0.03, 0.018, 0.003, m.darkSteel);
    bracket.position.set(0, 0.009, side * 0.048);
    body.add(bracket);
    const endcap = axleCylinder(0.0105, 0.004, m.black);
    endcap.position.z = side * 0.006;
    body.add(endcap);
  }

  // --- acrylic decks and brass standoffs
  for (const h of DECK_HEIGHTS) {
    const deck = cylinder(DECK_RADIUS, DECK_THICKNESS, m.acrylic, 72);
    deck.position.y = h + DECK_THICKNESS / 2;
    deck.castShadow = false;
    body.add(deck);
  }
  const standoffAt = [45, 135, 225, 315].map((a) => [Math.cos((a * Math.PI) / 180) * 0.056, Math.sin((a * Math.PI) / 180) * 0.056]);
  for (let i = 0; i < DECK_HEIGHTS.length - 1; i++) {
    const y0 = DECK_HEIGHTS[i] + DECK_THICKNESS;
    const y1 = DECK_HEIGHTS[i + 1];
    for (const [u, w] of standoffAt) {
      const s = cylinder(0.0028, y1 - y0, m.brass, 6);
      s.position.set(u, (y0 + y1) / 2, w);
      body.add(s);
    }
  }

  // --- 4xAA battery pack on the bottom deck
  const packPart = part('batteryPack');
  const pack = box(packPart.size[0], packPart.size[1], packPart.size[2], m.blackPlastic);
  pack.position.set(packPart.at[0], packPart.at[1], 0);
  body.add(pack);
  const switchKnob = box(0.006, 0.004, 0.003, new THREE.MeshStandardMaterial({ color: 0xeeeeee, roughness: 0.5 }));
  switchKnob.position.set(packPart.at[0] - 0.02, packPart.at[1], 0.0325);
  body.add(switchKnob);

  // --- Arduino Mega on the middle deck, long side across the robot
  const megaPart = part('mega');
  const mega = new THREE.Group();
  const pcbMat = new THREE.MeshStandardMaterial({ map: tex.megaBoard(), roughness: 0.5 });
  const sideMat = new THREE.MeshStandardMaterial({ color: 0x151a1c, roughness: 0.6 });
  const megaPcb = new THREE.Mesh(new THREE.BoxGeometry(0.0533, 0.0016, 0.1016), [sideMat, sideMat, pcbMat, sideMat, sideMat, sideMat]);
  megaPcb.castShadow = true;
  megaPcb.receiveShadow = true;
  // texture runs along the board's length: rotate the UVs by mapping width to z
  pcbMat.map.center.set(0.5, 0.5);
  pcbMat.map.rotation = Math.PI / 2;
  mega.add(megaPcb);
  const usb = box(0.012, 0.011, 0.016, m.steel);
  usb.position.set(0.012, 0.0065, -0.047);
  mega.add(usb);
  const jack = box(0.009, 0.011, 0.014, m.black);
  jack.position.set(-0.014, 0.0065, -0.046);
  mega.add(jack);
  for (const u of [-0.024, 0.024]) {
    const header = box(0.0026, 0.0085, 0.08, m.black);
    header.position.set(u, 0.005, 0.008);
    mega.add(header);
  }
  mega.position.set(megaPart.at[0], DECK_HEIGHTS[1] + DECK_THICKNESS + 0.004, 0);
  body.add(mega);

  // --- top deck: cardboard mast with the HC-SR04, L298N, breadboard + MPU-6050, 9 V battery
  const topY = DECK_HEIGHTS[2] + DECK_THICKNESS;
  const mastPart = part('mast');
  const cardboardMat = new THREE.MeshStandardMaterial({ map: tex.cardboard(), roughness: 0.95 });
  const mastHeight = 0.095;
  const mast = box(mastPart.size[0], mastHeight, 0.056, cardboardMat);
  mast.position.set(mastPart.at[0], topY + mastHeight / 2, 0);
  body.add(mast);

  const sonar = new THREE.Group();
  const sonarMat = new THREE.MeshStandardMaterial({ map: tex.sonarBoard(), roughness: 0.45 });
  const sonarBlue = new THREE.MeshStandardMaterial({ color: 0x1f4fa3, roughness: 0.45 });
  const sonarPcb = new THREE.Mesh(new THREE.BoxGeometry(0.0016, 0.02, 0.045), [sonarMat, sonarBlue, sonarBlue, sonarBlue, sonarBlue, sonarBlue]);
  sonarPcb.castShadow = true;
  sonar.add(sonarPcb);
  // material[0] is the +x face; flip so the label reads correctly from the front
  sonarMat.map.center.set(0.5, 0.5);
  for (const w of [-0.0135, 0.0135]) {
    const can = cylinder(0.008, 0.012, m.steel, 32);
    can.rotation.z = Math.PI / 2;
    can.position.set(0.0068, 0, w);
    sonar.add(can);
    const mesh = cylinder(0.0068, 0.0006, new THREE.MeshStandardMaterial({ color: 0x3a3d40, roughness: 0.9 }), 32);
    mesh.rotation.z = Math.PI / 2;
    mesh.position.set(0.0128, 0, w);
    sonar.add(mesh);
  }
  const crystal = box(0.002, 0.0045, 0.011, m.steel);
  crystal.position.set(0.0018, 0.006, 0);
  sonar.add(crystal);
  sonar.position.set(mastPart.at[0] + mastPart.size[0] / 2 + 0.0008, part('sonar').at[1], 0);
  body.add(sonar);

  // L298N on the robot's left (scene -z)
  const l298Part = part('l298n');
  const l298 = new THREE.Group();
  const l298Pcb = box(0.043, 0.0016, 0.043, new THREE.MeshStandardMaterial({ map: tex.modulePcb('#1a1a1a', 'L298N', 'motor driver'), roughness: 0.5 }));
  l298.add(l298Pcb);
  const sink = new THREE.Group();
  for (let i = 0; i < 7; i++) {
    const fin = box(0.0016, 0.024, 0.016, m.black);
    fin.position.set(-0.009 + i * 0.003, 0.0125, 0);
    sink.add(fin);
  }
  const sinkBase = box(0.022, 0.003, 0.016, m.black);
  sinkBase.position.y = 0.002;
  sink.add(sinkBase);
  sink.position.set(-0.006, 0, 0.004);
  l298.add(sink);
  for (const [u, w, n] of [[0.017, 0.012, 2], [0.017, -0.012, 2], [-0.017, 0, 3]]) {
    const term = box(0.008, 0.01, 0.005 * n, m.blueTerm);
    term.position.set(u, 0.0058, w);
    l298.add(term);
  }
  for (const w of [-0.014, 0.014]) {
    const cap = cylinder(0.004, 0.011, m.blackPlastic, 16);
    cap.position.set(0.006, 0.0063, w);
    l298.add(cap);
  }
  l298.position.set(l298Part.at[0], topY + 0.0008, -0.05);
  body.add(l298);

  // breadboard with the MPU-6050 on the robot's right (scene +z)
  const bbPart = part('breadboard');
  const bbMat = new THREE.MeshStandardMaterial({ map: tex.breadboard(), roughness: 0.6 });
  const bbSide = new THREE.MeshStandardMaterial({ color: 0x2f9e44, roughness: 0.6 });
  const bb = new THREE.Mesh(new THREE.BoxGeometry(0.035, 0.0085, 0.047), [bbSide, bbSide, bbMat, bbSide, bbSide, bbSide]);
  bb.castShadow = true;
  bb.receiveShadow = true;
  bb.position.set(bbPart.at[0], topY + 0.00425, 0.048);
  body.add(bb);
  const mpu = box(0.016, 0.0016, 0.021, new THREE.MeshStandardMaterial({ map: tex.modulePcb('#1e4f9c', 'MPU', '6050'), roughness: 0.5 }));
  mpu.position.set(bbPart.at[0], topY + 0.0085 + 0.004, 0.048);
  body.add(mpu);
  const mpuChip = box(0.004, 0.0012, 0.004, m.black);
  mpuChip.position.set(bbPart.at[0], topY + 0.0085 + 0.0054, 0.048);
  body.add(mpuChip);

  // 9 V battery lying across the back of the top deck (moves with the weight slider)
  const nine = new THREE.Group();
  const labelMat = new THREE.MeshStandardMaterial({ map: tex.ninevoltLabel(), roughness: 0.45 });
  const nineBody = new THREE.Mesh(new THREE.BoxGeometry(0.017, 0.026, 0.048), [
    m.blackPlastic, labelMat, m.blackPlastic, m.blackPlastic, labelMat, labelMat,
  ]);
  nineBody.castShadow = true;
  nine.add(nineBody);
  const snap = box(0.012, 0.014, 0.004, m.black);
  snap.position.z = 0.026;
  nine.add(snap);
  const ninePart = part('battery9v');
  nine.position.set(ninePart.at[0], ninePart.at[1], 0);
  body.add(nine);

  // --- jumper wires (the photo has plenty)
  const megaTop = DECK_HEIGHTS[1] + DECK_THICKNESS + 0.013;
  const wires = [
    // HC-SR04 down the mast front to the Mega
    [[0.03, 0.143, 0.006], [0.033, 0.12, 0.006], [0.035, 0.09, 0.012], [0.03, 0.07, 0.02], [0.022, megaTop, 0.02]],
    [[0.03, 0.143, 0.002], [0.034, 0.118, 0.0], [0.038, 0.088, -0.004], [0.032, 0.066, -0.01], [0.024, megaTop, -0.01]],
    [[0.03, 0.143, -0.002], [0.033, 0.12, -0.008], [0.036, 0.095, -0.02], [0.03, 0.068, -0.026], [0.024, megaTop, -0.03]],
    [[0.03, 0.143, -0.006], [0.032, 0.12, -0.016], [0.034, 0.1, -0.03], [0.026, 0.07, -0.038], [0.024, megaTop, -0.04]],
    // Mega to L298N inputs
    [[-0.024, megaTop, -0.02], [-0.04, 0.075, -0.03], [-0.05, 0.095, -0.05], [-0.017, topY + 0.008, -0.05]],
    [[-0.024, megaTop, -0.024], [-0.045, 0.078, -0.036], [-0.056, 0.1, -0.06], [-0.017, topY + 0.008, -0.054]],
    [[-0.024, megaTop, -0.028], [-0.05, 0.07, -0.05], [-0.06, 0.095, -0.07], [-0.017, topY + 0.008, -0.058]],
    // MPU-6050 to the Mega
    [[0.012, topY + 0.009, 0.06], [0.03, 0.1, 0.075], [0.05, 0.075, 0.07], [0.024, megaTop, 0.035]],
    [[0.012, topY + 0.009, 0.056], [0.035, 0.105, 0.068], [0.055, 0.08, 0.06], [0.024, megaTop, 0.031]],
    // motor leads from the L298N terminals down past the decks
    [[0.02, topY + 0.008, -0.064], [0.06, 0.08, -0.075], [0.074, 0.03, -0.07], [0.03, 0.01, -0.058]],
    [[0.02, topY + 0.008, -0.068], [0.064, 0.074, -0.08], [0.078, 0.026, -0.068], [0.03, 0.012, -0.06]],
    [[-0.02, topY + 0.008, -0.04], [-0.07, 0.07, -0.03], [-0.075, 0.025, 0.03], [-0.03, 0.01, 0.058]],
    // battery pack to the L298N
    [[-0.02, 0.03, 0.03], [-0.074, 0.05, 0.02], [-0.07, 0.09, -0.04], [-0.02, topY + 0.008, -0.042]],
  ];
  const colors = [0xd32f2f, 0x1e88e5, 0x212121, 0xfdd835, 0xff7043, 0x43a047, 0x8e24aa, 0xd32f2f, 0x212121, 0xd32f2f, 0x212121, 0xd32f2f, 0x212121];
  wires.forEach((pts, i) => body.add(wire(pts, colors[i % colors.length])));

  // --- wheels (outside the body so they spin with the floor, not with the pitch)
  const wheels = [];
  for (const side of [-1, 1]) {
    const w = buildWheel(m);
    w.position.z = side * (TRACK / 2);
    if (side < 0) w.rotation.y = Math.PI; // rim face outward on both sides
    const spinner = new THREE.Group();
    spinner.add(w);
    spinner.position.z = 0;
    robot.add(spinner);
    wheels.push(spinner);
  }

  body.traverse((o) => o.isMesh && pickables.push(o));
  wheels.forEach((w) => w.traverse((o) => o.isMesh && pickables.push(o)));

  return {
    group: robot,
    body,
    pickables,
    nineVolt: nine,
    ninevoltHome: ninePart.at[0],
    // x: axle position (m), th: pitch (rad, + leans forward)
    update(x, th) {
      robot.position.set(x, WHEEL_RADIUS, 0);
      body.rotation.z = -th;
      const spin = -x / WHEEL_RADIUS;
      for (const w of wheels) w.rotation.z = spin;
    },
    setBatteryShift(shift) {
      nine.position.x = ninePart.at[0] + shift;
    },
  };
}

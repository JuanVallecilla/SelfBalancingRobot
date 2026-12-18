// The room: wooden floor with a tape measure along the robot's path, a back
// wall, and the wall in front that the HC-SR04 sees. Camera follows the robot.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { buildRobot } from './robot-model.js';
import * as tex from './textures.js';

export function createStage(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = THREE.AgXToneMapping;
  renderer.toneMappingExposure = 1.15;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x2a2723);
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.55;

  const camera = new THREE.PerspectiveCamera(32, 1, 0.01, 30);
  camera.position.set(0.32, 0.2, 0.62);

  const controls = new OrbitControls(camera, canvas);
  controls.target.set(0, 0.085, 0);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 0.25;
  controls.maxDistance = 3;
  controls.maxPolarAngle = Math.PI * 0.49;
  controls.enablePan = false;

  // Lights: warm key with soft shadows, cool fill, bounce from the floor.
  const hemi = new THREE.HemisphereLight(0xfff4e6, 0x6b4a2e, 0.9);
  scene.add(hemi);
  const key = new THREE.DirectionalLight(0xfff1dc, 3.2);
  key.position.set(-0.6, 1.4, 0.9);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.camera.left = -0.6;
  key.shadow.camera.right = 0.6;
  key.shadow.camera.top = 0.6;
  key.shadow.camera.bottom = -0.6;
  key.shadow.camera.near = 0.1;
  key.shadow.camera.far = 4;
  key.shadow.bias = -0.0004;
  key.shadow.normalBias = 0.002;
  key.shadow.radius = 4;
  scene.add(key);
  scene.add(key.target);
  const rim = new THREE.DirectionalLight(0xcfe3ff, 1.1);
  rim.position.set(1.2, 0.8, -1.0);
  scene.add(rim);

  // Floor
  const floorTex = tex.woodFloor();
  floorTex.repeat.set(24, 6);
  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(24, 6),
    new THREE.MeshStandardMaterial({ map: floorTex, roughness: 0.62, metalness: 0 }),
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.x = -9; // from 21 m behind the start to 3 m ahead
  floor.receiveShadow = true;
  scene.add(floor);

  // Tape measure along the path, zero at the starting spot, in front of the robot.
  const tapeTex = tex.tapeMeasure();
  tapeTex.repeat.set(8, 1);
  const tape = new THREE.Mesh(
    new THREE.PlaneGeometry(8, 0.022),
    new THREE.MeshStandardMaterial({ map: tapeTex, roughness: 0.45 }),
  );
  tape.rotation.x = -Math.PI / 2;
  tape.position.set(-1, 0.0006, 0.135); // -5 m to +3 m, metre marks on whole metres
  tape.receiveShadow = true;
  scene.add(tape);

  // Walls
  const paint = new THREE.MeshStandardMaterial({ color: 0xe9e4dc, roughness: 0.92 });
  const backWall = new THREE.Mesh(new THREE.PlaneGeometry(24, 2.4), paint);
  backWall.position.set(-9, 1.2, -0.75);
  backWall.receiveShadow = true;
  scene.add(backWall);
  const skirting = new THREE.Mesh(new THREE.BoxGeometry(24, 0.07, 0.012), new THREE.MeshStandardMaterial({ color: 0xf6f4f0, roughness: 0.5 }));
  skirting.position.set(-9, 0.035, -0.744);
  skirting.receiveShadow = true;
  scene.add(skirting);

  const frontWall = new THREE.Group();
  const fw = new THREE.Mesh(new THREE.PlaneGeometry(6, 2.4), paint);
  fw.rotation.y = -Math.PI / 2;
  fw.position.set(0, 1.2, 2.25);
  fw.receiveShadow = true;
  frontWall.add(fw);
  const fwSkirting = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.07, 6), skirting.material);
  fwSkirting.position.set(-0.006, 0.035, 2.25);
  frontWall.add(fwSkirting);
  scene.add(frontWall);

  // Robot
  const robot = buildRobot();
  scene.add(robot.group);

  // Drag feedback: a band from the grabbed point to the pointer.
  const bandMat = new THREE.LineBasicMaterial({ color: 0x2dd4bf });
  const band = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]), bandMat);
  band.visible = false;
  band.frustumCulled = false;
  scene.add(band);
  const knob = new THREE.Mesh(new THREE.SphereGeometry(0.004, 16, 12), new THREE.MeshBasicMaterial({ color: 0x2dd4bf }));
  knob.visible = false;
  scene.add(knob);

  // Sonar beam: a faint cone to whatever the HC-SR04 is hitting.
  const beam = new THREE.Mesh(
    new THREE.ConeGeometry(1, 1, 24, 1, true),
    new THREE.MeshBasicMaterial({ color: 0x2dd4bf, transparent: true, opacity: 0.07, depthWrite: false, side: THREE.DoubleSide }),
  );
  beam.visible = false;
  scene.add(beam);

  let portrait = null;
  function resize() {
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    // On a phone the overlays cover the top and bottom of the view: step back,
    // widen the lens and lift the picture into the clear middle band.
    const tall = camera.aspect < 1 || w < 600;
    camera.fov = tall ? 40 : 32;
    if (tall) camera.setViewOffset(w, h, 0, h * 0.08, w, h);
    else camera.clearViewOffset();
    if (tall !== portrait) {
      portrait = tall;
      const offset = camera.position.clone().sub(controls.target).setLength(tall ? 0.95 : 0.72);
      camera.position.copy(controls.target).add(offset);
    }
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvas);
  resize();

  let followX = 0;
  const tmp = new THREE.Vector3();

  return {
    renderer,
    scene,
    camera,
    controls,
    robot,
    setWall(x) {
      frontWall.position.x = x;
      frontWall.visible = x < 5;
    },
    // Keep the robot in view without fighting the user's orbit.
    follow(x, dt) {
      const k = 1 - Math.exp(-dt * 2.5);
      const next = followX + (x - followX) * k;
      const dx = next - followX;
      followX = next;
      controls.target.x += dx;
      camera.position.x += dx;
      key.position.x += dx;
      key.target.position.set(followX, 0, 0);
      rim.position.x += dx;
    },
    snapFollow(x) {
      const dx = x - followX;
      followX = x;
      controls.target.x += dx;
      camera.position.x += dx;
      key.position.x += dx;
      key.target.position.set(followX, 0, 0);
      rim.position.x += dx;
    },
    showBand(from, to) {
      band.visible = knob.visible = Boolean(from);
      if (!from) return;
      band.geometry.setFromPoints([from, to]);
      knob.position.copy(to);
    },
    showBeam(origin, direction, length) {
      beam.visible = length > 0;
      if (!beam.visible) return;
      const spread = Math.tan((7.5 * Math.PI) / 180) * length;
      beam.scale.set(spread, length, spread);
      tmp.copy(direction).multiplyScalar(length / 2).add(origin);
      beam.position.copy(tmp);
      beam.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), direction);
    },
    render() {
      controls.update();
      renderer.render(scene, camera);
    },
  };
}

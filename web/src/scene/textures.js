// Small procedural textures drawn on canvases: no image downloads needed.
import * as THREE from 'three';

function canvas(w, h, draw) {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  draw(c.getContext('2d'), w, h);
  return c;
}

function texture(c, { srgb = true, repeat } = {}) {
  const t = new THREE.CanvasTexture(c);
  if (srgb) t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  if (repeat) {
    t.wrapS = t.wrapT = THREE.RepeatWrapping;
    t.repeat.set(repeat[0], repeat[1]);
  }
  return t;
}

// Deterministic noise so the floor looks the same on every load.
function rng(seed) {
  let s = seed;
  return () => {
    s = (s * 16807) % 2147483647;
    return (s - 1) / 2147483646;
  };
}

// Oak floorboards running along x, 1 m x 1 m per tile.
export function woodFloor() {
  const random = rng(7);
  const c = canvas(1024, 1024, (g, w, h) => {
    const boards = 8; // 12.5 cm wide boards
    const bh = h / boards;
    for (let i = 0; i < boards; i++) {
      const offset = random() * w;
      const segments = [offset - w, offset, offset + w * 0.55];
      for (let k = 0; k < segments.length; k++) {
        const x0 = segments[k];
        const len = k === 1 ? w * 0.55 : w;
        const hue = 28 + random() * 8;
        const light = 46 + random() * 12;
        g.fillStyle = `hsl(${hue} 42% ${light}%)`;
        g.fillRect(x0, i * bh, len, bh);
        // grain
        for (let j = 0; j < 26; j++) {
          const y = i * bh + random() * bh;
          g.strokeStyle = `hsla(${hue - 4} 45% ${light - 14}% / ${0.12 + random() * 0.18})`;
          g.lineWidth = 0.6 + random() * 1.6;
          g.beginPath();
          g.moveTo(x0, y);
          for (let x = 0; x <= len; x += 32) {
            g.lineTo(x0 + x, y + Math.sin((x + offset) * 0.012 + j) * (1 + random() * 2.5));
          }
          g.stroke();
        }
        // end joint
        g.fillStyle = 'rgba(40, 22, 10, 0.55)';
        g.fillRect(x0, i * bh, 2, bh);
      }
      // gap between boards
      g.fillStyle = 'rgba(35, 20, 9, 0.7)';
      g.fillRect(0, i * bh, w, 2);
    }
  });
  return texture(c, { repeat: [1, 1] });
}

// Yellow tape measure, 1 m per tile, ticks every centimetre.
export function tapeMeasure() {
  const c = canvas(2048, 64, (g, w, h) => {
    g.fillStyle = '#f2c230';
    g.fillRect(0, 0, w, h);
    g.fillStyle = '#1b1b1b';
    for (let cm = 0; cm < 100; cm++) {
      const x = (cm / 100) * w;
      const tall = cm % 10 === 0 ? 30 : cm % 5 === 0 ? 20 : 12;
      g.fillRect(x, 0, 2, tall);
      if (cm % 10 === 0 && cm) {
        g.font = 'bold 22px system-ui, sans-serif';
        g.fillText(String(cm), x + 5, 56);
      }
    }
    g.fillStyle = '#c62828';
    g.font = 'bold 24px system-ui, sans-serif';
    g.fillText('m', 6, 56);
  });
  return texture(c, { repeat: [1, 1] });
}

// Arduino Mega 2560 (Elegoo, black board), top face. 1016 x 533 px = 101.6 x 53.3 mm.
export function megaBoard() {
  const c = canvas(1016, 533, (g, w, h) => {
    g.fillStyle = '#151a1c';
    g.fillRect(0, 0, w, h);
    g.strokeStyle = 'rgba(255,255,255,0.08)';
    for (let i = 0; i < 40; i++) {
      g.beginPath();
      g.moveTo(120 + i * 18, 60);
      g.lineTo(150 + i * 18, h - 60);
      g.stroke();
    }
    // header outlines along both long edges
    g.fillStyle = '#0a0a0a';
    g.fillRect(170, 12, 800, 26);
    g.fillRect(250, h - 38, 720, 26);
    g.fillRect(w - 56, 80, 36, 380);
    // chip
    g.fillStyle = '#202426';
    g.fillRect(470, 200, 140, 140);
    g.strokeStyle = '#8a8f93';
    g.strokeRect(470, 200, 140, 140);
    // silkscreen
    g.fillStyle = '#e8e8e8';
    g.font = 'bold 44px system-ui, sans-serif';
    g.fillText('MEGA2560', 640, 300);
    g.font = '26px system-ui, sans-serif';
    g.fillText('ELEGOO  R3', 650, 340);
    g.font = '18px ui-monospace, monospace';
    for (let i = 0; i < 18; i++) g.fillText(String(22 + i * 2), 186 + i * 44, 64);
    g.fillText('DIGITAL', 900, 64);
    g.fillText('ANALOG IN', 300, h - 52);
    // power LED
    g.fillStyle = '#3ddc84';
    g.beginPath();
    g.arc(420, 120, 9, 0, Math.PI * 2);
    g.fill();
  });
  return texture(c);
}

// Generic module PCB with some text, e.g. the L298N or MPU-6050.
export function modulePcb(color, label, sub = '') {
  const c = canvas(256, 256, (g, w, h) => {
    g.fillStyle = color;
    g.fillRect(0, 0, w, h);
    g.strokeStyle = 'rgba(255,255,255,0.18)';
    g.lineWidth = 3;
    g.strokeRect(8, 8, w - 16, h - 16);
    g.fillStyle = 'rgba(255,255,255,0.85)';
    g.font = 'bold 30px system-ui, sans-serif';
    g.fillText(label, 22, h - 50);
    if (sub) {
      g.font = '20px system-ui, sans-serif';
      g.fillText(sub, 22, h - 22);
    }
    g.fillStyle = 'rgba(210,190,120,0.9)';
    for (let i = 0; i < 6; i++) {
      g.beginPath();
      g.arc(30 + i * 36, 30, 7, 0, Math.PI * 2);
      g.fill();
    }
  });
  return texture(c);
}

// HC-SR04 front: blue board with its labels (between and under the transducers).
export function sonarBoard() {
  const c = canvas(450, 200, (g, w, h) => {
    g.fillStyle = '#1f4fa3';
    g.fillRect(0, 0, w, h);
    g.fillStyle = '#f4f4f4';
    g.font = 'bold 30px system-ui, sans-serif';
    g.fillText('HC-SR04', 160, 92);
    g.font = 'bold 26px system-ui, sans-serif';
    g.fillText('T', 34, 182);
    g.fillText('R', 400, 182);
    g.font = '15px system-ui, sans-serif';
    ['Vcc', 'Trig', 'Echo', 'Gnd'].forEach((t, i) => g.fillText(t, 150 + i * 42, 150));
  });
  return texture(c);
}

// Green mini breadboard with its hole grid.
export function breadboard() {
  const c = canvas(256, 350, (g, w, h) => {
    g.fillStyle = '#2f9e44';
    g.fillRect(0, 0, w, h);
    g.fillStyle = '#1d5f2a';
    g.fillRect(w / 2 - 6, 0, 12, h);
    g.fillStyle = '#123a1a';
    for (let col = 0; col < 10; col++) {
      for (let row = 0; row < 17; row++) {
        const x = 24 + col * 21 + (col >= 5 ? 14 : 0);
        g.fillRect(x, 14 + row * 19.5, 8, 8);
      }
    }
  });
  return texture(c);
}

// Corrugated cardboard with a bit of printed stamp, like the mast in the photo.
export function cardboard() {
  const random = rng(3);
  const c = canvas(256, 512, (g, w, h) => {
    g.fillStyle = '#a77b4f';
    g.fillRect(0, 0, w, h);
    for (let i = 0; i < 400; i++) {
      g.fillStyle = `rgba(${90 + random() * 60}, ${60 + random() * 40}, 30, 0.12)`;
      g.fillRect(random() * w, random() * h, 2 + random() * 6, 1 + random() * 3);
    }
    g.strokeStyle = 'rgba(60,40,20,0.85)';
    g.lineWidth = 5;
    g.strokeRect(150, 330, 90, 80);
    g.beginPath();
    g.moveTo(150, 370);
    g.lineTo(240, 370);
    g.stroke();
    g.fillStyle = 'rgba(30,20,10,0.85)';
    g.font = 'bold 22px system-ui, sans-serif';
    g.save();
    g.translate(126, 470);
    g.rotate(-Math.PI / 2);
    g.fillText('MADE IN USA', 0, 0);
    g.restore();
  });
  return texture(c);
}

// 9 V battery label wrapped around its long side.
export function ninevoltLabel() {
  const c = canvas(512, 256, (g, w, h) => {
    g.fillStyle = '#121212';
    g.fillRect(0, 0, w, h);
    g.fillStyle = '#d4a017';
    g.fillRect(0, 0, w * 0.32, h);
    g.fillStyle = '#121212';
    g.font = 'bold 96px system-ui, sans-serif';
    g.fillText('9V', 18, 160);
    g.fillStyle = '#d4a017';
    g.font = 'bold 40px system-ui, sans-serif';
    g.fillText('ALKALINE', 200, 150);
  });
  return texture(c);
}

// Tyre tread: dark rubber with blocky labyrinth lugs. Used as colour and bump.
export function tread() {
  const c = canvas(512, 64, (g, w, h) => {
    g.fillStyle = '#1c1c1c';
    g.fillRect(0, 0, w, h);
    g.fillStyle = '#0a0a0a';
    const lugs = 28;
    for (let i = 0; i < lugs; i++) {
      const x = (i / lugs) * w;
      g.fillRect(x, 6, 6, 22);
      g.fillRect(x + 6, 22, 10, 6);
      g.fillRect(x + 8, 36, 6, 22);
      g.fillRect(x - 2, 36, 10, 6);
    }
  });
  return texture(c, { repeat: [1, 1] });
}

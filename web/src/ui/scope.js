// Scrolling plot of the last few seconds: tilt, the sketch's target angle and the motor drive.

export const TRACES = [
  { key: 'tilt', label: 'Tilt', color: '#2dd4bf', axis: 'deg', width: 2 },
  { key: 'target', label: 'Target', color: '#e9edf0', axis: 'deg', width: 1.2, dash: [5, 4] },
  { key: 'drive', label: 'Motor PWM', color: '#f5a524', axis: 'pwm', width: 1.2 },
];

export function createScope(canvas, legendEl) {
  const ctx = canvas.getContext('2d');
  const shown = Object.fromEntries(TRACES.map((t) => [t.key, true]));
  const span = 8; // seconds shown
  let degRange = 6;

  for (const t of TRACES) {
    const b = document.createElement('button');
    b.type = 'button';
    b.setAttribute('aria-pressed', 'true');
    b.innerHTML = `<i style="background:${t.color}"></i>${t.label}`;
    b.addEventListener('click', () => {
      shown[t.key] = !shown[t.key];
      b.setAttribute('aria-pressed', String(shown[t.key]));
    });
    legendEl.append(b);
  }

  function resize() {
    const r = canvas.getBoundingClientRect();
    const dpr = Math.min(globalThis.devicePixelRatio || 1, 2);
    canvas.width = Math.max(1, Math.round(r.width * dpr));
    canvas.height = Math.max(1, Math.round(r.height * dpr));
  }

  return {
    // history entries: { t, tilt, target, setpoint, drive }
    draw(history, now) {
      const r = canvas.getBoundingClientRect();
      const dpr = Math.min(globalThis.devicePixelRatio || 1, 2);
      if (canvas.width !== Math.round(r.width * dpr) || canvas.height !== Math.round(r.height * dpr)) resize();
      const w = canvas.width / dpr;
      const h = canvas.height / dpr;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      const left = 44;
      const right = 46;
      const top = 40;
      const bottom = 20;
      const pw = w - left - right;
      const ph = h - top - bottom;
      const t0 = now - span;
      const points = history.filter((p) => p.t >= t0);

      // Auto-range the angle axis with a little hysteresis.
      let peak = 2;
      for (const p of points) {
        peak = Math.max(peak, Math.abs(p.tilt));
        if (Number.isFinite(p.target)) peak = Math.max(peak, Math.abs(p.target - p.setpoint));
      }
      const wanted = peak > 20 ? 40 : peak > 10 ? 20 : peak > 4 ? 10 : peak > 2 ? 4 : 2;
      if (wanted > degRange || wanted < degRange * 0.4) degRange = wanted;

      const xOf = (t) => left + ((t - t0) / span) * pw;
      const yDeg = (d) => top + ph / 2 - (d / degRange) * (ph / 2);
      const yPwm = (v) => top + ph / 2 - (v / 255) * (ph / 2);

      // grid
      ctx.strokeStyle = 'rgba(255,255,255,0.07)';
      ctx.lineWidth = 1;
      ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
      ctx.fillStyle = 'rgba(233,237,240,0.55)';
      ctx.textBaseline = 'middle';
      for (const f of [-1, -0.5, 0, 0.5, 1]) {
        const y = top + ph / 2 - f * (ph / 2);
        ctx.beginPath();
        ctx.moveTo(left, y);
        ctx.lineTo(left + pw, y);
        ctx.stroke();
        ctx.textAlign = 'right';
        const deg = f * degRange;
        ctx.fillText(`${deg > 0 ? '+' : deg < 0 ? '−' : ''}${Math.abs(deg)}°`, left - 6, y);
        ctx.textAlign = 'left';
        ctx.fillStyle = 'rgba(245,165,36,0.6)';
        ctx.fillText(String(Math.round(f * 255)), left + pw + 6, y);
        ctx.fillStyle = 'rgba(233,237,240,0.55)';
      }
      ctx.textAlign = 'left';
      ctx.textBaseline = 'alphabetic';
      for (let s = Math.max(0, Math.ceil(t0)); s <= now; s++) {
        const x = xOf(s);
        ctx.beginPath();
        ctx.moveTo(x, top);
        ctx.lineTo(x, top + ph);
        ctx.stroke();
        ctx.fillText(`${s}s`, x + 3, h - 6);
      }
      ctx.fillStyle = 'rgba(233,237,240,0.7)';
      ctx.font = '600 12px system-ui, sans-serif';
      ctx.fillText('Scope', 12, 18);

      ctx.save();
      ctx.beginPath();
      ctx.rect(left, top, pw, ph);
      ctx.clip();
      for (const trace of TRACES) {
        if (!shown[trace.key] || points.length < 2) continue;
        ctx.strokeStyle = trace.color;
        ctx.lineWidth = trace.width;
        ctx.setLineDash(trace.dash || []);
        ctx.beginPath();
        let pen = false; // lifted over gaps (NaN), e.g. no target before the sketch is ready
        for (const p of points) {
          const value = trace.key === 'target' ? p.target - p.setpoint : p[trace.key];
          if (!Number.isFinite(value)) {
            pen = false;
            continue;
          }
          const y = trace.axis === 'pwm' ? yPwm(value) : yDeg(value);
          if (pen) ctx.lineTo(xOf(p.t), y);
          else ctx.moveTo(xOf(p.t), y);
          pen = true;
        }
        ctx.stroke();
      }
      ctx.restore();
      ctx.setLineDash([]);
    },
  };
}

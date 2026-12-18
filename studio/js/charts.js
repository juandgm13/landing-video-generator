// Tiny canvas chart toolkit: HiDPI surfaces, scales, ticks and styling.

export const C = {
  grid: "rgba(148,163,184,0.10)", axis: "rgba(148,163,184,0.35)", text: "#8b9bb2", textHi: "#e6edf6",
  accent: "#38bdf8", approach: "#38bdf8", flare: "#f59e0b", rollout: "#a78bfa",
  label: "#3ddc84", cesium: "#ff4fa3", runway: "#3b4a5f", runwayEdge: "#64748b", ground: "#22303f",
  env: "rgba(56,189,248,0.10)", nominal: "rgba(230,237,246,0.55)", warn: "#fbbf24",
};
export const PHASE_COLOR = { approach: C.approach, flare: C.flare, rollout: C.rollout };
export const FONT = "11px Inter, 'Segoe UI', system-ui, sans-serif";
export const MONO = "11px ui-monospace, Consolas, monospace";

export class Surface {
  constructor(canvas, draw) {
    this.c = canvas; this.draw = draw; this.w = 0; this.h = 0; this.pending = false;
    new ResizeObserver(() => this.resize()).observe(canvas);
  }
  resize() {
    const r = this.c.getBoundingClientRect();
    if (!r.width || !r.height) return;
    const dpr = window.devicePixelRatio || 1;
    this.w = r.width; this.h = r.height;
    this.c.width = Math.round(r.width * dpr); this.c.height = Math.round(r.height * dpr);
    this.dpr = dpr; this.render();
  }
  invalidate() {
    if (this.pending) return;
    this.pending = true;
    requestAnimationFrame(() => { this.pending = false; this.render(); });
  }
  render() {
    if (!this.w) { this.resize(); if (!this.w) return; }
    const ctx = this.c.getContext("2d");
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    ctx.clearRect(0, 0, this.w, this.h);
    this.draw(ctx, this.w, this.h);
  }
}

export function scale(d0, d1, r0, r1) {
  const k = (r1 - r0) / ((d1 - d0) || 1);
  const f = (v) => r0 + (v - d0) * k;
  f.inv = (p) => d0 + (p - r0) / k;
  f.k = k; f.d = [d0, d1]; f.r = [r0, r1];
  return f;
}

export function ticks(a, b, count = 6) {
  if (!(b > a)) return [a];
  const raw = (b - a) / count, p = 10 ** Math.floor(Math.log10(raw)), m = raw / p;
  const s = (m < 1.5 ? 1 : m < 3 ? 2 : m < 7 ? 5 : 10) * p;
  const out = [];
  for (let v = Math.ceil(a / s) * s; v <= b + s * 1e-6; v += s) out.push(+v.toFixed(10));
  return out;
}

export function fmtDist(v) {
  if (Math.abs(v) < 1e-6) return "THR";
  return Math.abs(v) >= 1000 ? (v / 1000).toFixed(Math.abs(v) % 1000 ? 1 : 0) + " km" : v.toFixed(0);
}

export function gridX(ctx, x, top, bottom, values, label = fmtDist) {
  ctx.font = FONT; ctx.textAlign = "center"; ctx.textBaseline = "top";
  for (const v of values) {
    const px = Math.round(x(v)) + 0.5;
    ctx.strokeStyle = Math.abs(v) < 1e-6 ? C.axis : C.grid; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(px, top); ctx.lineTo(px, bottom); ctx.stroke();
    if (label) { ctx.fillStyle = C.text; ctx.fillText(label(v), px, bottom + 4); }
  }
}

export function gridY(ctx, y, left, right, values, label = (v) => v) {
  ctx.font = FONT; ctx.textAlign = "right"; ctx.textBaseline = "middle";
  for (const v of values) {
    const py = Math.round(y(v)) + 0.5;
    ctx.strokeStyle = Math.abs(v) < 1e-9 ? C.axis : C.grid; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(left, py); ctx.lineTo(right, py); ctx.stroke();
    if (label) { ctx.fillStyle = C.text; ctx.fillText(label(v), left - 6, py); }
  }
}

export function phaseBands(ctx, x, top, bottom, keys, labels = true) {
  const bands = [["approach", keys.x0, keys.xf], ["flare", keys.xf, keys.xtd], ["rollout", keys.xtd, keys.xend]];
  ctx.font = FONT; ctx.textBaseline = "top"; ctx.textAlign = "left";
  for (const [ph, a, b] of bands) {
    if (!(b > a)) continue;
    const pa = x(Math.max(a, keys.x0)), pb = x(b);
    ctx.fillStyle = PHASE_COLOR[ph] + "0d"; ctx.fillRect(pa, top, pb - pa, bottom - top);
    ctx.fillStyle = PHASE_COLOR[ph] + "cc"; ctx.fillRect(pa, top, pb - pa, 2);
    if (labels && pb - pa > 44) { ctx.fillStyle = PHASE_COLOR[ph]; ctx.fillText(ph, pa + 5, top + 5); }
  }
}

export function phaseLine(ctx, pts, phases, width = 2) {
  // pts: [[px, py], ...]; draws segments colored by phase
  ctx.lineWidth = width; ctx.lineJoin = "round"; ctx.lineCap = "round";
  let i = 0;
  while (i < pts.length - 1) {
    const ph = phases[i]; ctx.strokeStyle = PHASE_COLOR[ph] || C.accent; ctx.beginPath(); ctx.moveTo(...pts[i]);
    let j = i + 1;
    while (j < pts.length) { ctx.lineTo(...pts[j]); if (phases[j] !== ph) break; j++; }
    ctx.stroke(); i = Math.min(j, pts.length - 1); if (j >= pts.length) break;
  }
}

export function handle(ctx, px, py, color, hot, label) {
  ctx.beginPath(); ctx.arc(px, py, hot ? 8 : 6, 0, Math.PI * 2);
  ctx.fillStyle = hot ? color : "#0b1320"; ctx.fill();
  ctx.lineWidth = 2; ctx.strokeStyle = color; ctx.stroke();
  if (hot) { ctx.beginPath(); ctx.arc(px, py, 13, 0, Math.PI * 2); ctx.strokeStyle = color + "55"; ctx.lineWidth = 4; ctx.stroke(); }
  if (label) {
    ctx.font = FONT; ctx.fillStyle = color; ctx.textAlign = "center"; ctx.textBaseline = "bottom";
    ctx.fillText(label, px, py - 10);
  }
}

export function dashed(ctx, x1, y1, x2, y2, color, dash = [4, 4], width = 1) {
  ctx.save(); ctx.setLineDash(dash); ctx.strokeStyle = color; ctx.lineWidth = width;
  ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke(); ctx.restore();
}

export function polyline(ctx, xs, ys, color, width = 1.5, dash = null) {
  ctx.save(); if (dash) ctx.setLineDash(dash);
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.beginPath();
  xs.forEach((x, i) => (i ? ctx.lineTo(x, ys[i]) : ctx.moveTo(x, ys[i])));
  ctx.stroke(); ctx.restore();
}

// Clip a polygon by the half-plane a*x + b*y + c >= 0
export function clipHalf(poly, a, b, c) {
  const out = [], f = (p) => a * p[0] + b * p[1] + c;
  for (let i = 0; i < poly.length; i++) {
    const P = poly[(i + poly.length - 1) % poly.length], Q = poly[i], fp = f(P), fq = f(Q);
    if (fq >= 0) { if (fp < 0) out.push(lerp(P, Q, fp / (fp - fq))); out.push(Q); }
    else if (fp >= 0) out.push(lerp(P, Q, fp / (fp - fq)));
  }
  return out;
}
const lerp = (P, Q, t) => [P[0] + (Q[0] - P[0]) * t, P[1] + (Q[1] - P[1]) * t];

export function fillPoly(ctx, pts, color) {
  if (pts.length < 3) return;
  ctx.fillStyle = color; ctx.beginPath();
  pts.forEach((p, i) => (i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])));
  ctx.closePath(); ctx.fill();
}

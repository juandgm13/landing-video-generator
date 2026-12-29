// Trajectory visualization: side profile, top view, attitude strips and camera view.
import { $, el, state, on, emit, api, setConfig, fmt, clamp, tooltip, setRangeFill } from "./core.js";
import { C, PHASE_COLOR, FONT, MONO, Surface, scale, ticks, gridX, gridY, phaseBands, phaseLine, handle,
         dashed, polyline, clipHalf, fillPoly, fmtDist } from "./charts.js";

const PAD = { l: 56, r: 18, t: 22, b: 22 };
const D2R = Math.PI / 180, KT = 1.943844;

// Key points computed from the config directly (instant feedback while dragging)
export function keysFromConfig(cfg) {
  const t = cfg.trajectory, tg = Math.tan(t.glide_slope_deg * D2R);
  const x0 = -t.start_dist_m, xf = t.aim_point_m - t.flare_height_m / tg, xtd = t.aim_point_m + t.flare_float_m;
  return { x0, xf, aim: t.aim_point_m, xtd, xend: xtd + Math.max(t.rollout_m, 0), eye: t.eye_height_m,
           tg, hf: t.flare_height_m, h0: t.eye_height_m + (t.aim_point_m - x0) * tg };
}

const smooth = (v) => { v = clamp(v, 0, 1); return v * v * (3 - 2 * v); };
const taperAt = (k, xv) => smooth((k.xtd - xv) / ((k.xtd - k.x0) || 1));      // noise fade towards touchdown
const hNom = (k, xv) => k.eye + (k.aim - xv) * k.tg;                           // glide path height (before the flare)
const coneX = (k) => k.x0 + 0.12 * (k.xf - k.x0);                             // where the cone handles sit
const keypoints = () => (state.config && state.config.trajectory.keypoints) || [];
const KP_COLOR = "#f472b6";

function diamond(ctx, px, py, color, hot, label) {
  const r = hot ? 8 : 6;
  ctx.beginPath(); ctx.moveTo(px, py - r); ctx.lineTo(px + r, py); ctx.lineTo(px, py + r); ctx.lineTo(px - r, py); ctx.closePath();
  ctx.fillStyle = hot ? color : "#0b1320"; ctx.fill(); ctx.lineWidth = 2; ctx.strokeStyle = color; ctx.stroke();
  if (label) { ctx.font = FONT; ctx.fillStyle = color; ctx.textAlign = "center"; ctx.textBaseline = "bottom"; ctx.fillText(label, px, py - r - 3); }
}

function coneEdges(ctx, xs, up, lo, label, lx, ly) {
  polyline(ctx, xs, up, "rgba(56,189,248,.75)", 1.3);
  polyline(ctx, xs, lo, "rgba(56,189,248,.75)", 1.3);
  if (label) {
    ctx.font = "600 11px Inter, system-ui"; ctx.fillStyle = "#7dd3fc"; ctx.textAlign = "left"; ctx.textBaseline = "bottom";
    ctx.fillText(label, lx, ly);
  }
}

let frozen = null;          // domains frozen while dragging
let drag = null, hot = null;
let surfaces = {};

function xDomain(keys) {
  if (frozen) return frozen.x;
  const a = keys.x0, b = keys.xend, pad = (b - a) * 0.025;
  return [a - pad, b + pad];
}

// ---------------------------------------------------------------- profile
function drawProfile(ctx, w, h) {
  const sim = state.sim, cfg = state.config;
  if (!sim || !cfg) return;
  const k = keysFromConfig(cfg), [xa, xb] = xDomain(k);
  const S = sim.samples, P = sim.profile;
  const hmax = frozen ? frozen.h : Math.max(k.h0 + (P.v_env[0] || 0), ...S.map(s => s.h), k.hf + k.eye) * 1.25 + 2;
  const x = scale(xa, xb, PAD.l, w - PAD.r), y = scale(0, hmax, h - PAD.b, PAD.t);
  surfaces.profile.x = x; surfaces.profile.y = y;

  phaseBands(ctx, x, PAD.t, h - PAD.b, k);
  gridX(ctx, x, PAD.t, h - PAD.b, ticks(xa, xb, Math.max(3, w / 110)));
  gridY(ctx, y, PAD.l, w - PAD.r, ticks(0, hmax, Math.max(2, h / 55)), v => v.toFixed(0));
  ctx.save(); ctx.font = FONT; ctx.fillStyle = C.text; ctx.translate(13, (PAD.t + h - PAD.b) / 2); ctx.rotate(-Math.PI / 2);
  ctx.textAlign = "center"; ctx.fillText("height (m)", 0, 0); ctx.restore();

  // ground and runway
  const gy = y(0);
  ctx.fillStyle = C.ground; ctx.fillRect(PAD.l, gy, x(0) - PAD.l, 3);
  const L = sim.runway.length_m;
  ctx.fillStyle = C.runwayEdge; ctx.fillRect(x(0), gy - 1, Math.min(x(L), w - PAD.r) - x(0), 5);

  // vertical envelope and nominal path
  const ex = P.x.map(x), up = P.h.map((v, i) => y(v + P.v_env[i])), lo = P.h.map((v, i) => y(Math.max(k.eye, v - P.v_env[i])));
  ctx.fillStyle = C.env; ctx.beginPath();
  ex.forEach((px, i) => (i ? ctx.lineTo(px, up[i]) : ctx.moveTo(px, up[i])));
  for (let i = ex.length - 1; i >= 0; i--) ctx.lineTo(ex[i], lo[i]);
  ctx.closePath(); ctx.fill();
  const vd = cfg.trajectory.vertical_dev_m;
  coneEdges(ctx, ex, up, lo, vd > 0 ? `cone ±${vd.toFixed(vd < 10 ? 1 : 0)} m` : "",
            x(coneX(k)) + 10, y(hNom(k, coneX(k)) + vd * taperAt(k, coneX(k))) - 6);
  dashed(ctx, x(k.xf), y(k.hf + k.eye), x(k.aim), y(k.eye), C.nominal, [2, 4]);   // glide path to the aim point
  polyline(ctx, ex, P.h.map(y), C.nominal, 1.2, [6, 5]);

  // key markers
  const marks = [["Flare", k.xf, C.flare], ["Aim", k.aim, C.textHi], ["Touchdown", k.xtd, C.rollout]];
  ctx.font = FONT; ctx.textAlign = "center"; ctx.textBaseline = "bottom";
  for (const [name, mx, col] of marks) {
    if (mx < xa || mx > xb) continue;
    dashed(ctx, x(mx), PAD.t + 16, x(mx), gy, col + "66", [2, 3]);
  }

  // actual path
  phaseLine(ctx, S.map(s => [x(s.x), y(s.h)]), S.map(s => s.phase), 2.2);

  // glide slope label
  const gx = k.x0 + 0.3 * (k.xf - k.x0), gy2 = k.eye + (k.aim - gx) * k.tg;
  ctx.font = "600 12px Inter, system-ui"; ctx.fillStyle = C.textHi; ctx.textAlign = "left"; ctx.textBaseline = "top";
  ctx.fillText(`${cfg.trajectory.glide_slope_deg.toFixed(1)}° glide slope`, x(gx) + 6, y(gy2) + 10);

  // cursor
  const c = S[state.cursor];
  if (c) {
    ctx.strokeStyle = "rgba(230,237,246,.5)"; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x(c.x) + .5, PAD.t); ctx.lineTo(x(c.x) + .5, h - PAD.b); ctx.stroke();
    ctx.beginPath(); ctx.arc(x(c.x), y(c.h), 4.5, 0, Math.PI * 2); ctx.fillStyle = "#fff"; ctx.fill();
    ctx.strokeStyle = PHASE_COLOR[c.phase]; ctx.lineWidth = 2; ctx.stroke();
  }

  // handles
  for (const hd of profileHandles(k)) {
    const on = hot === hd.id || drag?.id === hd.id;
    if (hd.shape === "diamond") diamond(ctx, x(hd.x), y(hd.y), hd.color, on, hd.label);
    else handle(ctx, x(hd.x), y(hd.y), hd.color, on, hd.label);
  }
}

function profileHandles(k) {
  return [
    { id: "start", x: k.x0, y: k.h0, color: C.approach, label: "Start" },
    { id: "flare", x: k.xf, y: k.hf + k.eye, color: C.flare, label: "Flare" },
    { id: "aim", x: k.aim, y: k.eye, color: C.textHi, label: "Aim" },
    { id: "touchdown", x: k.xtd, y: k.eye, color: C.rollout, label: "TD" },
    { id: "end", x: k.xend, y: k.eye, color: C.rollout, label: "End" },
    { id: "vcone", x: coneX(k), y: hNom(k, coneX(k)) + state.config.trajectory.vertical_dev_m * taperAt(k, coneX(k)),
      color: "#7dd3fc", label: "" },
    ...keypoints().map((p, i) => ({ id: `kp:${i}`, x: -p.dist_m, y: hNom(k, -p.dist_m) + (+p.vertical_m || 0),
                                    color: KP_COLOR, label: p.name || `KP${i + 1}`, shape: "diamond" })),
  ];
}

const HANDLE_INFO = {
  start: (c) => `start ${c.trajectory.start_dist_m.toFixed(0)} m · glide slope ${c.trajectory.glide_slope_deg.toFixed(1)}°`,
  flare: (c) => `flare height ${c.trajectory.flare_height_m.toFixed(1)} m`,
  aim: (c) => `aim point ${c.trajectory.aim_point_m.toFixed(0)} m`,
  touchdown: (c) => `float ${c.trajectory.flare_float_m.toFixed(0)} m`,
  end: (c) => `rollout ${c.trajectory.rollout_m.toFixed(0)} m`,
  lateral: (c) => `lateral deviation (cone) ±${c.trajectory.lateral_dev_m.toFixed(1)} m`,
  vcone: (c) => `vertical deviation (cone) ±${c.trajectory.vertical_dev_m.toFixed(1)} m`,
};
function handleInfo(id) {
  const m = /^kpl?:(\d+)$/.exec(id);
  if (m) {
    const p = keypoints()[+m[1]]; if (!p) return "";
    return `${p.name} · ${(+p.dist_m).toFixed(0)} m before thr · vertical ${(+p.vertical_m).toFixed(1)} m · lateral ${(+p.lateral_m).toFixed(1)} m` +
           " (double-click adds, Delete removes)";
  }
  return HANDLE_INFO[id] ? HANDLE_INFO[id](state.config) : "";
}

function setKeypoint(i, patch, commit = false) {
  const list = keypoints().map(p => ({ ...p }));
  if (!list[i]) return;
  Object.assign(list[i], patch);
  setConfig("trajectory.keypoints", list, { commit });
}

function kpDist(k, xv) {      // keep keypoints between the start and the flare, rounded to 10 m
  return clamp(Math.round(-xv / 10) * 10, Math.ceil((-k.xf + 1) / 10) * 10, Math.floor((-k.x0 - 1) / 10) * 10);
}

function dragProfile(id, xv, yv) {
  const t = state.config.trajectory, k = keysFromConfig(state.config), r5 = (v) => Math.round(v / 5) * 5;
  if (id === "start") {
    setConfig("trajectory.start_dist_m", clamp(Math.round(-xv / 10) * 10, 100, 50000), { commit: false });
    const gs = Math.atan2(yv - k.eye, t.aim_point_m - xv) / D2R;
    setConfig("trajectory.glide_slope_deg", +clamp(gs, 0.5, 15).toFixed(1), { commit: false });
  } else if (id === "flare") setConfig("trajectory.flare_height_m", +clamp(yv - k.eye, 0.5, 200).toFixed(1), { commit: false });
  else if (id === "aim") setConfig("trajectory.aim_point_m", clamp(r5(xv), 0, 5000), { commit: false });
  else if (id === "touchdown") setConfig("trajectory.flare_float_m", clamp(r5(xv - t.aim_point_m), 0, 5000), { commit: false });
  else if (id === "end") setConfig("trajectory.rollout_m", clamp(Math.round((xv - k.xtd) / 10) * 10, 0, 10000), { commit: false });
  else if (id === "vcone") {
    const tp = Math.max(0.05, taperAt(k, coneX(k)));
    setConfig("trajectory.vertical_dev_m", +clamp(Math.abs(yv - hNom(k, coneX(k))) / tp, 0, 500).toFixed(1), { commit: false });
  } else if (id.startsWith("kp:")) {
    const d = kpDist(k, xv);
    setKeypoint(+id.slice(3), { dist_m: d, vertical_m: +(yv - hNom(k, -d)).toFixed(1) });
  }
}

// ---------------------------------------------------------------- top view
function drawPlan(ctx, w, h) {
  const sim = state.sim, cfg = state.config;
  if (!sim || !cfg) return;
  const k = keysFromConfig(cfg), [xa, xb] = xDomain(k), S = sim.samples, P = sim.profile;
  const rw = sim.runway;
  const ymax = frozen ? frozen.y : Math.max(cfg.trajectory.lateral_dev_m * 1.3, rw.width_m * 0.9, ...S.map(s => Math.abs(s.y) * 1.2), 5);
  const x = scale(xa, xb, PAD.l, w - PAD.r), y = scale(-ymax, ymax, PAD.t - 8, h - PAD.b);   // +y (right) is down
  surfaces.plan.x = x; surfaces.plan.y = y;
  const ex = Math.abs(y.k / x.k);
  $("planScale").textContent = `lateral scale ×${ex >= 10 ? ex.toFixed(0) : ex.toFixed(1)} · right of the centerline is down`;

  phaseBands(ctx, x, PAD.t - 8, h - PAD.b, k, false);
  gridX(ctx, x, PAD.t - 8, h - PAD.b, ticks(xa, xb, Math.max(3, w / 110)));
  gridY(ctx, y, PAD.l, w - PAD.r, ticks(-ymax, ymax, Math.max(2, h / 45)), v => (v > 0 ? "R " : v < 0 ? "L " : "") + Math.abs(v).toFixed(0));

  // extended centerline
  dashed(ctx, PAD.l, y(0), x(0), y(0), "rgba(230,237,246,.25)", [8, 6]);
  // runway
  const cxy = rw.corners_xy.map(([a, b]) => [x(a), y(b)]);
  fillPoly(ctx, cxy, C.runway);
  ctx.strokeStyle = C.runwayEdge; ctx.lineWidth = 1; ctx.beginPath();
  cxy.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.closePath(); ctx.stroke();
  dashed(ctx, x(0), y(0), x(rw.length_m), y(0), "rgba(255,255,255,.6)", [10, 8]);
  // threshold bar
  ctx.fillStyle = "rgba(255,255,255,.75)"; ctx.fillRect(x(0) - 1, y(-rw.width_m / 2), 2.5, y(rw.width_m / 2) - y(-rw.width_m / 2));

  // lateral envelope
  const pxs = P.x.map(x);
  ctx.fillStyle = C.env; ctx.beginPath();
  pxs.forEach((px, i) => (i ? ctx.lineTo(px, y(-P.l_env[i])) : ctx.moveTo(px, y(-P.l_env[i]))));
  for (let i = pxs.length - 1; i >= 0; i--) ctx.lineTo(pxs[i], y(P.l_env[i]));
  ctx.closePath(); ctx.fill();
  const ld = cfg.trajectory.lateral_dev_m;
  coneEdges(ctx, pxs, P.l_env.map(v => y(-v)), P.l_env.map(v => y(v)), ld > 0 ? `cone ±${ld.toFixed(ld < 10 ? 1 : 0)} m` : "",
            x(coneX(k)) + 10, y(-ld * taperAt(k, coneX(k))) - 6);

  phaseLine(ctx, S.map(s => [x(s.x), y(s.y)]), S.map(s => s.phase), 2);
  const c = S[state.cursor];
  if (c) {
    ctx.strokeStyle = "rgba(230,237,246,.5)"; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x(c.x) + .5, PAD.t - 8); ctx.lineTo(x(c.x) + .5, h - PAD.b); ctx.stroke();
    // little aircraft symbol oriented by crab
    ctx.save(); ctx.translate(x(c.x), y(c.y)); ctx.rotate(c.crab * D2R * Math.min(ex, 8));
    ctx.fillStyle = "#fff"; ctx.strokeStyle = PHASE_COLOR[c.phase]; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(8, 0); ctx.lineTo(-6, -5); ctx.lineTo(-3, 0); ctx.lineTo(-6, 5); ctx.closePath(); ctx.fill(); ctx.stroke();
    ctx.restore();
  }
  const xc = coneX(k);
  handle(ctx, x(xc), y(-cfg.trajectory.lateral_dev_m * taperAt(k, xc)), "#7dd3fc", hot === "lateral" || drag?.id === "lateral", "");
  keypoints().forEach((p, i) => diamond(ctx, x(-p.dist_m), y(+p.lateral_m || 0), KP_COLOR,
                                        hot === `kpl:${i}` || drag?.id === `kpl:${i}`, p.name || `KP${i + 1}`));
}

// ---------------------------------------------------------------- attitude strips
const STRIPS = [
  { key: "pitch", name: "Pitch", unit: "°", min: 2, color: "#7dd3fc" },
  { key: "roll", name: "Roll", unit: "°", min: 2, color: "#c4b5fd", sym: true },
  { key: "crab", name: "Crab", unit: "°", min: 1, color: "#fca5a5", sym: true },
  { key: "v", name: "Speed", unit: "kt", min: 10, color: "#86efac", f: v => v * KT },
];
function drawAtt(ctx, w, h) {
  const sim = state.sim, cfg = state.config;
  if (!sim || !cfg) return;
  const k = keysFromConfig(cfg), [xa, xb] = xDomain(k), S = sim.samples;
  const x = scale(xa, xb, PAD.l, w - PAD.r);
  surfaces.att.x = x;
  const top = 6, bottom = h - PAD.b, gap = 8, sh = (bottom - top - gap * (STRIPS.length - 1)) / STRIPS.length;
  phaseBands(ctx, x, top, bottom, k, false);
  gridX(ctx, x, top, bottom, ticks(xa, xb, Math.max(3, w / 110)));
  const c = S[state.cursor];
  STRIPS.forEach((st, i) => {
    const y0 = top + i * (sh + gap), vals = S.map(s => (st.f ? st.f(s[st.key]) : s[st.key]));
    let a = Math.min(...vals), b = Math.max(...vals);
    if (st.sym) { const m = Math.max(Math.abs(a), Math.abs(b), st.min / 2); a = -m; b = m; }
    else if (b - a < st.min) { const mid = (a + b) / 2; a = mid - st.min / 2; b = mid + st.min / 2; }
    const pad = (b - a) * 0.12, y = scale(a - pad, b + pad, y0 + sh, y0);
    ctx.fillStyle = "rgba(255,255,255,.015)"; ctx.fillRect(PAD.l, y0, w - PAD.l - PAD.r, sh);
    gridY(ctx, y, PAD.l, w - PAD.r, st.sym ? [a, 0, b] : [a, b], v => v.toFixed(Math.abs(b - a) < 5 ? 1 : 0));
    polyline(ctx, S.map(s => x(s.x)), vals.map(y), st.color, 1.6);
    ctx.font = "600 11px Inter, system-ui"; ctx.fillStyle = st.color; ctx.textAlign = "left"; ctx.textBaseline = "top";
    ctx.fillText(`${st.name} ${st.unit}`, PAD.l + 6, y0 + 3);
    if (c) {
      const v = st.f ? st.f(c[st.key]) : c[st.key];
      ctx.beginPath(); ctx.arc(x(c.x), y(v), 3.5, 0, Math.PI * 2); ctx.fillStyle = st.color; ctx.fill();
      ctx.font = MONO; ctx.textAlign = "right"; ctx.fillStyle = C.textHi;
      ctx.fillText(v.toFixed(st.key === "v" ? 0 : 2), w - PAD.r - 4, y0 + 3);
    }
  });
  if (c) { ctx.strokeStyle = "rgba(230,237,246,.45)"; ctx.beginPath(); ctx.moveTo(x(c.x) + .5, top); ctx.lineTo(x(c.x) + .5, bottom); ctx.stroke(); }
}

// ---------------------------------------------------------------- camera view
function drawCam(ctx, w, h) {
  const sim = state.sim;
  if (!sim) return;
  const c = sim.samples[state.cursor]; if (!c) return;
  const iw = sim.image.width, ih = sim.image.height, s = Math.min(w / iw, h / ih);
  const ox = (w - iw * s) / 2, oy = (h - ih * s) / 2, P = (p) => [ox + p[0] * s, oy + p[1] * s];
  ctx.save(); ctx.beginPath(); ctx.rect(ox, oy, iw * s, ih * s); ctx.clip();
  // ground everywhere, then sky on the sky side of the horizon
  const pal = sim.scene ? sim.scene.palette : null;
  const rgb = (c, k = 1) => `rgb(${c.map(v => Math.round(v * k)).join(",")})`;
  const g = ctx.createLinearGradient(0, oy, 0, oy + ih * s);
  g.addColorStop(0, pal ? rgb(pal.ground) : "#2a3526"); g.addColorStop(1, pal ? rgb(pal.ground, 0.7) : "#1a2219");
  ctx.fillStyle = g; ctx.fillRect(ox, oy, iw * s, ih * s);
  const hz = c.horizon;
  const rect = [[0, 0], [iw, 0], [iw, ih], [0, ih]];
  if (hz && hz.sky) {
    const [x1, y1] = hz.p1, [x2, y2] = hz.p2;
    let a = y1 - y2, b = x2 - x1, cc = -(a * x1 + b * y1);
    if (a * hz.sky[0] + b * hz.sky[1] + cc < 0) { a = -a; b = -b; cc = -cc; }
    const sky = clipHalf(rect, a, b, cc).map(P);
    // gradient perpendicular to the horizon, from the horizon color to the zenith color
    const n = Math.hypot(a, b) || 1, hx = P([(x1 + x2) / 2, (y1 + y2) / 2]), span = 0.6 * ih * s;
    const sg = ctx.createLinearGradient(hx[0], hx[1], hx[0] + a / n * span, hx[1] + b / n * span);
    sg.addColorStop(0, pal ? rgb(pal.sky_horizon) : "#a9c8e8"); sg.addColorStop(1, pal ? rgb(pal.sky_top) : "#3d6d9e");
    fillPoly(ctx, sky, sg);
    if (pal && pal.stars) {   // a few fixed stars on the sky side
      ctx.fillStyle = "rgba(255,255,255,.7)";
      for (let k = 0; k < 70; k++) {
        const sx = (k * 7919 % 997) / 997 * iw, sy = (k * 104729 % 991) / 991 * ih;
        if (a * sx + b * sy + cc > 20) { const q = P([sx, sy]); ctx.fillRect(q[0], q[1], 1, 1); }
      }
    }
    ctx.strokeStyle = "rgba(255,255,255,.35)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(...P(hz.p1)); ctx.lineTo(...P(hz.p2)); ctx.stroke();
  }
  // runway lights (projected by the server for the frame under the cursor)
  const lit = sim.scene && sim.scene.lights_on;
  if (lit && lightCache.i === c.i && lightCache.key === simKey && lightCache.env) {
    const E = lightCache.env, k = sim.scene.light_intensity || 1;     // city, street and OSM airport lights
    for (let j = 0; j < E.u.length; j++) {
      const [px, py] = P([E.u[j], E.v[j]]);
      ctx.fillStyle = E.palette[E.c[j]];
      if (E.near[j]) { ctx.beginPath(); ctx.arc(px, py, Math.max(0.7, 1.1 * k * s * 2), 0, 7); ctx.fill(); }
      else ctx.fillRect(px, py, 1, 1);
    }
  }
  if (lit && lightCache.i === c.i && lightCache.key === simKey) {
    const LC = { white: "255,244,214", yellow: "255,205,80", green: "60,255,140", red: "255,50,40", papi_white: "255,250,235", papi_red: "255,40,30" };
    const k = sim.scene.light_intensity || 1, night = !pal || pal.bloom;
    for (const [u, v, col, r] of lightCache.lights) {
      const [px, py] = P([u, v]), rr = Math.max(0.6, r * k * s * 1.6);
      if (night) { ctx.fillStyle = `rgba(${LC[col]},.18)`; ctx.beginPath(); ctx.arc(px, py, rr * 3, 0, 7); ctx.fill(); }
      ctx.fillStyle = `rgb(${LC[col]})`; ctx.beginPath(); ctx.arc(px, py, rr, 0, 7); ctx.fill();
    }
  }
  // runway polygon (labels)
  if (c.poly.length) {
    const pts = c.poly.map(P);
    fillPoly(ctx, pts, lit ? "rgba(61,220,132,.08)" : "rgba(61,220,132,.22)");
    ctx.strokeStyle = C.label; ctx.lineWidth = 1.6; ctx.beginPath();
    pts.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.closePath(); ctx.stroke();
  }
  ctx.font = "600 10px Inter, system-ui";
  c.uv.forEach((q, i) => {
    if (!q) return;
    const [px, py] = P(q);
    ctx.beginPath(); ctx.arc(px, py, 2.6, 0, Math.PI * 2); ctx.fillStyle = "#ff5a5a"; ctx.fill();
    ctx.fillStyle = "#ffd1d1"; ctx.textAlign = "left"; ctx.textBaseline = "bottom"; ctx.fillText(i + 1, px + 4, py - 2);
  });
  // reticle
  const cx = ox + iw * s / 2, cy = oy + ih * s / 2;
  ctx.strokeStyle = "rgba(255,255,255,.5)"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(cx - 10, cy); ctx.lineTo(cx - 3, cy); ctx.moveTo(cx + 3, cy); ctx.lineTo(cx + 10, cy);
  ctx.moveTo(cx, cy - 10); ctx.lineTo(cx, cy - 3); ctx.moveTo(cx, cy + 3); ctx.lineTo(cx, cy + 10); ctx.stroke();
  ctx.restore();
}

// lights for the camera view: one request in flight, the latest cursor wins
let lightCache = { i: -1, key: "", lights: [] }, simKey = "", lightBusy = false, lightWanted = null;
async function fetchLights() {
  const sim = state.sim;
  if (!sim || !sim.scene || !sim.scene.lights_on) return;
  const c = sim.samples[state.cursor]; if (!c) return;
  if (lightCache.i === c.i && lightCache.key === simKey) return;
  if (lightBusy) { lightWanted = true; return; }
  lightBusy = true;
  const key = simKey;
  try {
    const r = await api("frame", { method: "POST", body: { config: state.config, i: c.i } });
    if (key === simKey) { lightCache = { i: r.i, key, lights: r.lights, env: r.env }; surfaces.cam.invalidate(); }
  } catch (e) { /* the thumbnail just shows no lights */ }
  finally { lightBusy = false; if (lightWanted) { lightWanted = false; fetchLights(); } }
}

// ---------------------------------------------------------------- readouts
function updateReadouts() {
  const sim = state.sim;
  const scrub = $("scrub");
  if (!sim) return;
  const c = sim.samples[state.cursor]; if (!c) return;
  scrub.max = sim.samples.length - 1; scrub.value = state.cursor; setRangeFill(scrub);
  $("scrubLabel").textContent = `frame ${c.i} · ${c.t.toFixed(1)} / ${sim.summary.duration_s.toFixed(1)} s`;
  $("camInfo").textContent = `${sim.image.width}×${sim.image.height} · HFOV ${sim.image.hfov_deg}°`;
  const rows = [
    ["Phase", `<span class="phase-tag ${c.phase}">${c.phase}</span>`], ["Dist. to thr", `${fmt(-c.x, 0)} m`],
    ["Height", `${fmt(c.h, 1)} m`], ["Lateral", `${fmt(c.y, 1)} m`],
    ["Glide dev", c.glide_dev === "" ? "–" : `${fmt(c.glide_dev, 1)} m`], ["Speed", `${fmt(c.v * KT, 0)} kt`],
    ["Pitch", `${fmt(c.pitch, 2)}°`], ["Roll", `${fmt(c.roll, 2)}°`], ["Heading", `${fmt(c.hdg, 1)}°`],
  ];
  $("camReadout").innerHTML = rows.map(([k, v]) => `<div><small>${k}</small><b>${v}</b></div>`).join("");
  const sm = sim.summary;
  $("simSummary").innerHTML = [
    `<span class="chip">Frames<b>${sm.frames}</b></span>`, `<span class="chip">Duration<b>${sm.duration_s.toFixed(1)} s</b></span>`,
    `<span class="chip">Video<b>${sm.fps} fps</b></span>`,
    ...["approach", "flare", "rollout"].map(p => `<span class="chip ${p}">${p}<b>${sm.phases_s[p].toFixed(1)} s</b></span>`),
    `<span class="chip">Full runway visible<b>${sm.visible_pct.toFixed(0)}%</b></span>`,
  ].join("");
  const warns = [...(sim.warnings || []), ...(state.simError ? [state.simError] : [])];
  $("simWarnings").innerHTML = warns.map(w => `<div class="notice warn">${w}</div>`).join("");
}

function redrawAll() {
  Object.values(surfaces).forEach(s => s.invalidate());
  updateReadouts();
}

export function setCursor(i) {
  if (!state.sim) return;
  state.cursor = clamp(Math.round(i), 0, state.sim.samples.length - 1);
  redrawAll();
  fetchLights();
  emit("cursor");
}

function nearestSample(xv) {
  const S = state.sim.samples; let best = 0, bd = Infinity;
  for (let i = 0; i < S.length; i++) { const d = Math.abs(S[i].x - xv); if (d < bd) { bd = d; best = i; } }
  return best;
}

// ---------------------------------------------------------------- interaction
function bindChart(surface, kind) {
  const cv = surface.c;
  const local = (e) => { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  const handles = () => {
    if (!state.config || !surface.x) return [];
    const k = keysFromConfig(state.config);
    if (kind === "profile") return profileHandles(k).map(hd => ({ id: hd.id, px: surface.x(hd.x), py: surface.y(hd.y) }));
    if (kind === "plan") return [
      { id: "lateral", px: surface.x(coneX(k)), py: surface.y(-state.config.trajectory.lateral_dev_m * taperAt(k, coneX(k))) },
      ...keypoints().map((p, i) => ({ id: `kpl:${i}`, px: surface.x(-p.dist_m), py: surface.y(+p.lateral_m || 0) })),
    ];
    return [];
  };
  const hit = (px, py) => {
    let best = null, bd = 12;
    for (const hd of handles()) { const d = Math.hypot(hd.px - px, hd.py - py); if (d < bd) { bd = d; best = hd.id; } }
    return best;
  };
  cv.addEventListener("pointerdown", (e) => {
    const [px, py] = local(e), id = hit(px, py);
    if (id) {
      const k = keysFromConfig(state.config);
      const pr = surfaces.profile, pl = surfaces.plan;
      frozen = { x: xDomain(k), h: pr.y ? pr.y.d[1] : 100, y: pl.y ? pl.y.d[1] : 50 };
      drag = { id, kind }; cv.setPointerCapture(e.pointerId); e.preventDefault();
    } else if (surface.x) { setCursor(nearestSample(surface.x.inv(px))); cv.setPointerCapture(e.pointerId); drag = { id: "cursor" }; }
  });
  cv.addEventListener("pointermove", (e) => {
    const [px, py] = local(e);
    if (drag && drag.id === "cursor") { setCursor(nearestSample(surface.x.inv(px))); return; }
    if (drag) {
      if (drag.kind === "profile") dragProfile(drag.id, surface.x.inv(px), surface.y.inv(py));
      else if (drag.id === "lateral") {
        const k = keysFromConfig(state.config), tp = Math.max(0.05, taperAt(k, coneX(k)));
        setConfig("trajectory.lateral_dev_m", +clamp(Math.abs(surface.y.inv(py)) / tp, 0, 1000).toFixed(1), { commit: false });
      } else if (drag.id.startsWith("kpl:")) {
        const k = keysFromConfig(state.config);
        setKeypoint(+drag.id.slice(4), { dist_m: kpDist(k, surface.x.inv(px)), lateral_m: +surface.y.inv(py).toFixed(1) });
      }
      tooltip(handleInfo(drag.id), e.clientX, e.clientY);
      redrawAll();
      return;
    }
    const id = hit(px, py);
    if (id !== hot) { hot = id; redrawAll(); }
    cv.style.cursor = id ? "grab" : "crosshair";
    tooltip(id ? handleInfo(id) : "", e.clientX, e.clientY);
  });
  const end = () => {
    if (drag && drag.id !== "cursor") { frozen = null; setConfig("trajectory.seed", state.config.trajectory.seed); redrawAll(); }
    drag = null; tooltip("");
  };
  cv.addEventListener("pointerup", end);
  if (kind === "profile") cv.addEventListener("dblclick", (e) => {
    if (!surface.x || !state.config) return;
    const [px, py] = local(e), k = keysFromConfig(state.config), xv = surface.x.inv(px);
    if (xv >= k.xf || xv <= k.x0) { tooltip("Keypoints go between the start and the flare", e.clientX, e.clientY); return; }
    const list = keypoints().map(p => ({ ...p })), d = kpDist(k, xv);
    let n = list.length + 1; while (list.some(p => p.name === `KP${n}`)) n++;
    list.push({ name: `KP${n}`, dist_m: d, vertical_m: +(surface.y.inv(py) - hNom(k, -d)).toFixed(1), lateral_m: 0 });
    setConfig("trajectory.keypoints", list);
  });
  cv.addEventListener("pointercancel", end);
  cv.addEventListener("pointerleave", () => { if (!drag) { hot = null; tooltip(""); redrawAll(); } });
}

// ---------------------------------------------------------------- playback
let playing = false, playT0 = 0, playStart = 0;
function togglePlay(force) {
  playing = force ?? !playing;
  $("btnPlay").innerHTML = playing
    ? '<svg viewBox="0 0 16 16"><path d="M5 3.5h2v9H5zM9 3.5h2v9H9z" class="fillp"/></svg>'
    : '<svg viewBox="0 0 16 16"><path d="M5 3.5v9l7-4.5z" class="fillp"/></svg>';
  if (!playing || !state.sim) return;
  const S = state.sim.samples;
  if (state.cursor >= S.length - 1) state.cursor = 0;
  playStart = S[state.cursor].t; playT0 = performance.now();
  const tick = () => {
    if (!playing || !state.sim) return;
    const S2 = state.sim.samples, t = playStart + (performance.now() - playT0) / 1000 * +$("playSpeed").value;
    let i = state.cursor; while (i < S2.length - 1 && S2[i + 1].t <= t) i++;
    setCursor(i);
    if (i >= S2.length - 1) { togglePlay(false); return; }
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);
}

export function isTrajVisible() { return state.step === "trajectory" || state.step === "camera"; }

export function initTrajectory() {
  surfaces.profile = new Surface($("cvProfile"), drawProfile);
  surfaces.plan = new Surface($("cvPlan"), drawPlan);
  surfaces.att = new Surface($("cvAtt"), drawAtt);
  surfaces.cam = new Surface($("cvCam"), drawCam);
  bindChart(surfaces.profile, "profile");
  bindChart(surfaces.plan, "plan");
  bindChart(surfaces.att, "att");
  $("scrub").addEventListener("input", (e) => { togglePlay(false); setCursor(+e.target.value); });
  $("btnPlay").onclick = () => togglePlay();
  on("sim", () => {
    if (state.sim) $("cvCam").style.aspectRatio = `${state.sim.image.width} / ${state.sim.image.height}`;
    simKey = JSON.stringify(state.config);
    redrawAll();
    fetchLights();
  });
  on("config", () => Object.values(surfaces).forEach(s => s.invalidate()));
  document.addEventListener("keydown", (e) => {
    if (!isTrajVisible() || e.target.closest("input, select, textarea")) return;
    const m = hot && /^kpl?:(\d+)$/.exec(hot);
    if (m && (e.key === "Delete" || e.key === "Backspace")) {
      e.preventDefault();
      setConfig("trajectory.keypoints", keypoints().filter((_, i) => i !== +m[1])); hot = null; tooltip(""); return;
    }
    if (e.code === "Space") { e.preventDefault(); togglePlay(); }
    else if (e.key === "ArrowRight") setCursor(state.cursor + (e.shiftKey ? 10 : 1));
    else if (e.key === "ArrowLeft") setCursor(state.cursor - (e.shiftKey ? 10 : 1));
  });
}

export function resizeTrajectory() { Object.values(surfaces).forEach(s => s.resize()); redrawAll(); }

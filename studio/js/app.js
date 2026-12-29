// Approach Studio main module: navigation, runs, runway, plan, output and the job console.
import { $, el, api, state, on, emit, loadConfig, setConfig, saveNow, refreshStatus, undo, redo, toast,
         copyText, runUrl, deepCopy, fmt, setRangeFill, getPath } from "./core.js";
import { TRAJECTORY, CAMERA, SCENE, RUNWAY_MANUAL, buildGroups, buildField, refreshForms, boundRows } from "./forms.js";
import { initTrajectory, resizeTrajectory, setCursor } from "./trajectory.js";
import { initCesium, setMode as setCesiumMode } from "./cesium.js";
import { initRunwayFinder, openRunwayFinder, refineCornerHeights } from "./runwaydb.js";
import { Surface, scale, C, PHASE_COLOR, FONT, phaseLine, fillPoly, dashed } from "./charts.js";

const STEPS = {
  run: { title: "Run", sub: "Create a run folder or open an existing one." },
  runway: { title: "Runway", sub: "Mark the 4 runway corners on the 3D map, or type the runway data by hand." },
  trajectory: { title: "Trajectory", sub: "Shape the approach, flare, touchdown and rollout. Everything updates live." },
  camera: { title: "Camera & time", sub: "Field of view, image size, time of day (day, dusk or night) and airport lights." },
  plan: { title: "Plan & preview", sub: "Run approach_gen.py plan: labels, poses for CesiumJS and a schematic preview." },
  render: { title: "Render", sub: "Render every planned camera pose with CesiumJS. Frames are saved to the run folder." },
  output: { title: "Overlay & video", sub: "Draw the labels over the frames to check them, and encode the videos." },
};
const ORDER = Object.keys(STEPS);
const deepMerge = (base, over) => {
  const out = deepCopy(base);
  const walk = (b, o) => { for (const [k, v] of Object.entries(o || {})) {
    if (v && typeof v === "object" && !Array.isArray(v) && b[k] && typeof b[k] === "object" && !Array.isArray(b[k])) walk(b[k], v);
    else b[k] = deepCopy(v);
  } };
  walk(out, over); return out;
};

// =====================================================================================
// navigation
// =====================================================================================
function showStep(name) {
  if (name !== "run" && !state.run) { toast("Create or open a run first.", "warn"); name = "run"; }
  state.step = name;
  document.querySelectorAll(".step").forEach(s => s.classList.toggle("active", s.dataset.step === name));
  document.querySelectorAll("#steps li").forEach(li => li.classList.toggle("active", li.dataset.step === name));
  $("stepTitle").textContent = STEPS[name].title;
  $("stepSub").textContent = STEPS[name].sub;
  if (name === "trajectory" || name === "camera") {
    $(name === "trajectory" ? "slotTraj" : "slotCam").append($("trajViz"));
    requestAnimationFrame(resizeTrajectory);
  }
  if (name === "runway") { requestAnimationFrame(() => rwySurface.resize()); placeCesiumForRunway(); }
  if (name === "render") { $("slotRender").append($("cesiumStage")); setCesiumMode("pose"); }
  if (name === "plan") loadPlanView();
  if (name === "output") loadOutputView();
  if (name === "run") loadRuns();
  renderTopActions();
  location.hash = name;
}

function renderTopActions() {
  const box = $("topActions"); box.innerHTML = "";
  const i = ORDER.indexOf(state.step), next = ORDER[i + 1];
  if (state.step === "trajectory" || state.step === "camera") {
    box.append(el("button", { class: "btn", onclick: () => { showStep("plan"); runPlan(); } }, "Generate plan"));
  }
  if (next && state.run) box.append(el("button", { class: "btn primary", onclick: () => showStep(next) }, `Next: ${STEPS[next].title} →`));
}

function updateNav() {
  const st = state.status, cfg = state.config, sim = state.sim;
  const set = (step, cls, txt) => {
    const li = document.querySelector(`#steps li[data-step="${step}"]`);
    li.classList.remove("done", "stale"); if (cls) li.classList.add(cls);
    li.classList.toggle("disabled", step !== "run" && !state.run);
    $("st-" + step).textContent = txt;
  };
  $("runName").textContent = state.run || "No run selected";
  set("run", state.run ? "done" : "", state.run || "Create or open");
  if (!state.run || !cfg) { ORDER.slice(1).forEach(s => set(s, "", $("st-" + s).textContent)); return; }
  const corners = cfg.runway.corners_llh;
  set("runway", corners ? "done" : "", corners ? `4 corners · ${sim ? sim.runway.length_m.toFixed(0) + " m" : ""}` : `Manual · ${cfg.runway.name || ""}`);
  set("trajectory", st?.has_config ? "done" : "", sim ? `${sim.summary.frames} frames · ${sim.summary.duration_s.toFixed(1)} s` : "Path and deviations");
  set("camera", st?.has_config ? "done" : "", `${cfg.camera.plan_width}×${cfg.camera.plan_height} · ${cfg.camera.hfov_deg}°` +
      (sim && sim.scene ? ` · ${sim.scene.light_condition}` : ""));
  if (!st) return;
  set("plan", st.has_plan ? (st.plan_stale ? "stale" : "done") : "", st.has_plan ? (st.plan_stale ? "Out of date: regenerate" : `${st.planned_frames} frames planned`) : "Not generated");
  const nf = st.frames.cesium_frames || 0;
  set("render", st.planned_frames && nf >= st.planned_frames ? "done" : "", nf ? `${nf} / ${st.planned_frames} frames` : "No frames yet");
  const vids = Object.keys(st.videos).filter(v => v !== "preview.mp4");
  set("output", vids.length ? "done" : "", vids.length ? vids.join(", ") : (st.frames.cesium_frames_overlay ? "Overlay drawn" : "Not built"));
}

// =====================================================================================
// runs and configs
// =====================================================================================
async function loadRuns() {
  let runs = [];
  try { runs = await api("runs"); } catch (e) { toast(e.message, "err"); }
  const grid = $("runGrid"); grid.innerHTML = "";
  if (!runs.length) grid.append(el("div", { class: "empty card" }, "No runs yet. Create your first one on the left."));
  for (const r of runs) {
    const nf = r.frames.cesium_frames || 0, vids = Object.keys(r.videos).filter(v => v !== "preview.mp4");
    const badges = [
      r.has_plan ? el("span", { class: "badge " + (r.plan_stale ? "warn" : "ok") }, r.plan_stale ? "plan out of date" : `plan · ${r.planned_frames}`) : el("span", { class: "badge" }, "no plan"),
      nf ? el("span", { class: "badge " + (nf >= r.planned_frames ? "ok" : "") }, `frames ${nf}/${r.planned_frames}`) : null,
      vids.length ? el("span", { class: "badge ok" }, `${vids.length} video${vids.length > 1 ? "s" : ""}`) : null,
    ];
    const thumb = el("div", { class: "thumb" }, r.thumbnail ? "" : "no frames");
    if (r.thumbnail) thumb.style.backgroundImage = `url("${r.thumbnail}")`;
    grid.append(el("div", { class: "run-card" + (r.name === state.run ? " current" : ""), onclick: () => openRun(r.name, true) },
      thumb, el("div", { class: "body" }, el("div", { class: "title" }, r.name),
        el("div", { class: "badges" }, ...badges),
        el("div", { class: "muted small", style: "margin-top:6px" }, new Date(r.modified * 1000).toLocaleString()))));
  }
}

async function loadConfigList() {
  let list = [];
  try { list = await api("configs"); } catch (e) {}
  const base = $("newRunBase"), cl = $("cfgList");
  base.innerHTML = ""; cl.innerHTML = "";
  base.append(el("option", { value: "" }, "Built-in defaults (CONFIG)"));
  for (const c of list) {
    base.append(el("option", { value: c.name }, `${c.name}  (${c.file})`));
    cl.append(el("option", { value: c.name }, `${c.name}  (${c.file})`));
  }
  if (list.some(c => c.name === "cesium_test")) base.value = "cesium_test";
}

async function openRun(name, navigate = false) {
  state.run = name;
  try { localStorage.setItem("studio.run", name); } catch (e) {}
  let cfg;
  try { cfg = await api(`runs/${encodeURIComponent(name)}/config`); }
  catch (e) { cfg = {}; }
  loadConfig(deepMerge(state.defaults, cfg));
  await saveNow();
  await refreshStatus();
  emit("run");
  planLoadedFor = null; outLoadedFor = null;
  if (navigate) showStep(state.config.runway.corners_llh ? "trajectory" : "runway");
  else renderTopActions();
}

async function createRun() {
  const name = $("newRunName").value.trim();
  if (!/^[A-Za-z0-9][A-Za-z0-9_.-]{0,79}$/.test(name)) { toast("Use letters, digits, '_', '-' or '.' for the run name.", "warn"); return; }
  let cfg = deepCopy(state.defaults);
  if ($("newRunBase").value) cfg = deepMerge(cfg, await api(`configs/${encodeURIComponent($("newRunBase").value)}`));
  try {
    const st = (await api("runs").catch(() => [])).find(r => r.name === name);
    if (st && st.has_config && !confirm(`Run "${name}" already exists. Open it instead?`)) return;
    if (!st || !st.has_config) await api(`runs/${encodeURIComponent(name)}`, { method: "POST", body: { config: cfg } });
    $("newRunName").value = "";
    toast(`Run ${name} ready`, "ok");
    await openRun(name, true);
  } catch (e) { toast(e.message, "err"); }
}

// =====================================================================================
// runway step
// =====================================================================================
let rwySurface, cornerInputs = [];
function buildRunwayParams() {
  const box = $("runwayParams"); box.innerHTML = "";
  const g1 = el("div", { class: "group" }, el("h4", {}, "Runway corners"));
  g1.append(el("div", { id: "cornerState" }), el("div", { id: "rwyHeightCheck" }));
  g1.append(el("div", { class: "corner-head" }, el("span"), el("span", {}, "lat"), el("span", {}, "lon"), el("span", {}, "height m")));
  cornerInputs = [];
  ["threshold-left", "threshold-right", "far-right", "far-left"].forEach((n, i) => {
    const ins = [0, 1, 2].map(() => el("input", { type: "number", step: "any" }));
    ins.forEach(inp => inp.addEventListener("change", applyCornerInputs));
    cornerInputs.push(ins);
    g1.append(el("div", { class: "corner-row", title: n }, el("span", { class: "n" }, i + 1), ...ins));
  });
  const ta = el("textarea", { class: "hidden", placeholder: 'Paste the corners JSON, e.g.\n{"runway": {"corners_llh": [[lat, lon, h], ...]}}' });
  const applyBtn = el("button", { class: "btn small hidden" }, "Apply");
  applyBtn.onclick = () => {
    try {
      let v = JSON.parse(ta.value);
      while (v && !Array.isArray(v) && typeof v === "object") v = v.runway ?? v.corners_llh;
      if (!Array.isArray(v) || v.length !== 4 || v.some(p => !Array.isArray(p) || p.length !== 3 || p.some(x => !Number.isFinite(+x))))
        throw new Error("Expected 4 corners of [lat, lon, height_m]");
      setConfig("runway.corners_llh", v.map(p => p.map(Number)));
      ta.classList.add("hidden"); applyBtn.classList.add("hidden"); toast("Corners applied", "ok");
    } catch (e) { toast("Could not read the corners: " + e.message, "err"); }
  };
  g1.append(el("div", { class: "row gap-s mt-s" },
    el("button", { class: "btn small primary", onclick: () => openRunwayFinder() }, "Find runway…"),
    el("button", { class: "btn small", onclick: () => { $("runwayTabs").querySelector('[data-tab="map"]').click(); } }, "Mark on 3D map"),
    el("button", { class: "btn small", onclick: () => { ta.classList.toggle("hidden"); applyBtn.classList.toggle("hidden"); } }, "Paste JSON"),
    el("button", { class: "btn small ghost danger-text", onclick: () => setConfig("runway.corners_llh", null) }, "Clear")));
  g1.append(ta, applyBtn);
  g1.append(el("button", { class: "btn small ghost mt-s", title: "Replace the corner heights with heights sampled from the loaded 3D map",
                           onclick: () => refineCornerHeights() }, "Refine heights from the 3D map"));
  g1.append(el("p", { class: "muted small mt-s" }, "Order, looking in the landing direction: 1 threshold-left, 2 threshold-right, 3 far-right, 4 far-left. Mark them with the same 3D source you will render with."));
  box.append(g1);

  const g2 = el("details", { class: "group", open: true }, el("summary", {}, el("h4", {}, "Manual runway")));
  g2.append(el("p", { id: "manualNote", class: "muted small" }));
  RUNWAY_MANUAL.forEach(f => g2.append(buildField(f)));
  box.append(g2);
  box.append(el("div", { class: "group" }, el("h4", {}, "Derived runway"), el("div", { id: "rwyDerived", class: "kv" })));
}

function applyCornerInputs() {
  const vals = cornerInputs.map(r => r.map(i => i.value === "" ? null : +i.value));
  if (vals.flat().every(v => v === null)) return setConfig("runway.corners_llh", null);
  if (vals.flat().some(v => v === null || !Number.isFinite(v))) return;   // wait until complete
  setConfig("runway.corners_llh", vals);
}

function updateRunwayPanel() {
  if (!state.config || !cornerInputs.length) return;
  const c = state.config.runway.corners_llh;
  cornerInputs.forEach((row, i) => row.forEach((inp, j) => {
    if (document.activeElement !== inp) inp.value = c ? c[i][j] : "";
  }));
  $("cornerState").innerHTML = c
    ? '<div class="notice ok">4 corners set: the runway is derived from them.</div>'
    : '<div class="notice info">No corners yet: the manual values below are used.</div>';
  $("manualNote").textContent = c ? "Ignored while corners are set (heading, size and threshold come from the corners)." : "";
  boundRows("runway.").forEach(b => b.row.classList.toggle("disabled", !!c && b.path !== "runway.name"));
  const s = state.sim;
  if (s) {
    const r = s.runway;
    $("rwyDerived").innerHTML = [
      ["Source", r.from_corners ? "corners" : "manual"], ["True heading", `${r.heading_true_deg.toFixed(2)}°`],
      ["Length × width", `${r.length_m.toFixed(0)} × ${r.width_m.toFixed(0)} m`], ["Elevation diff", `${r.far_end_delta_alt_m >= 0 ? "+" : ""}${r.far_end_delta_alt_m.toFixed(1)} m`],
      ["Threshold", `${r.thr[0].toFixed(6)}, ${r.thr[1].toFixed(6)}`], ["Thr. elevation", `${r.thr[2].toFixed(1)} m`],
    ].map(([k, v]) => `<span>${k}</span><span>${v}</span>`).join("") +
      (s.warnings || []).map(w => `<div class="notice warn" style="grid-column:1/-1">${w}</div>`).join("");
  }
}

function drawRunwaySchematic(ctx, w, h) {
  const s = state.sim; if (!s) return;
  const r = s.runway, hd = r.heading_true_deg * Math.PI / 180;
  const toEN = ([x, y]) => [x * Math.sin(hd) + y * Math.cos(hd), x * Math.cos(hd) - y * Math.sin(hd)];
  const corners = r.corners_xy.map(toEN);
  const xmin = -Math.max(0.5 * r.length_m, 600);
  const path = s.samples.filter(p => p.x >= xmin).map(p => toEN([p.x, p.y]));
  const all = [...corners, ...path, toEN([xmin, 0])];
  const es = all.map(p => p[0]), ns = all.map(p => p[1]);
  let [e0, e1, n0, n1] = [Math.min(...es), Math.max(...es), Math.min(...ns), Math.max(...ns)];
  const pad = 40, k = Math.min((w - 2 * pad) / (e1 - e0 || 1), (h - 2 * pad) / (n1 - n0 || 1));
  const ce = (e0 + e1) / 2, cn = (n0 + n1) / 2;
  const P = ([e, n]) => [w / 2 + (e - ce) * k, h / 2 - (n - cn) * k];
  // grid
  const stepM = [50, 100, 200, 500, 1000, 2000][[50, 100, 200, 500, 1000, 2000].findIndex(m => m * k > 60)] || 5000;
  ctx.strokeStyle = C.grid; ctx.lineWidth = 1;
  const eA = ce - w / 2 / k, eB = ce + w / 2 / k, nA = cn - h / 2 / k, nB = cn + h / 2 / k;
  for (let e = Math.ceil(eA / stepM) * stepM; e <= eB; e += stepM) { const [px] = P([e, 0]); ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, h); ctx.stroke(); }
  for (let n = Math.ceil(nA / stepM) * stepM; n <= nB; n += stepM) { const [, py] = P([0, n]); ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(w, py); ctx.stroke(); }
  // extended centerline
  dashed(ctx, ...P(toEN([xmin * 3, 0])), ...P(toEN([0, 0])), "rgba(230,237,246,.25)", [8, 6]);
  // runway
  const pc = corners.map(P);
  fillPoly(ctx, pc, C.runway);
  ctx.strokeStyle = C.runwayEdge; ctx.lineWidth = 1.2; ctx.beginPath(); pc.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.closePath(); ctx.stroke();
  dashed(ctx, ...P(toEN([0, 0])), ...P(toEN([r.length_m, 0])), "rgba(255,255,255,.7)", [12, 10], 1.5);
  ctx.strokeStyle = "#fff"; ctx.lineWidth = 3; ctx.beginPath(); ctx.moveTo(...pc[0]); ctx.lineTo(...pc[1]); ctx.stroke();
  // airport lights (layout)
  const LC = { white: "#fff4d6", yellow: "#ffcd50", green: "#3cff8c", red: "#ff3228", papi_white: "#ffffff" };
  for (const [lx, ly, col] of s.lights_xy || []) {
    const q = P(toEN([lx, ly]));
    ctx.fillStyle = LC[col] || (String(col).startsWith("#") ? col : "#fff"); ctx.fillRect(q[0] - 1, q[1] - 1, 2, 2);
  }
  // approach path
  phaseLine(ctx, path.map(P), s.samples.filter(p => p.x >= xmin).map(p => p.phase), 2);
  const cur = s.samples[state.cursor];
  // corners
  ctx.font = "600 12px Inter, system-ui";
  const o = P(toEN([0, 0])), rv = P(toEN([0, 1])), rl = Math.hypot(rv[0] - o[0], rv[1] - o[1]) || 1;
  const rx = (rv[0] - o[0]) / rl, ry = (rv[1] - o[1]) / rl, fv = P(toEN([1, 0])), fl = Math.hypot(fv[0] - o[0], fv[1] - o[1]) || 1;
  const fx = (fv[0] - o[0]) / fl, fy = (fv[1] - o[1]) / fl;
  pc.forEach((p0, i) => {
    const side = (i === 1 || i === 2) ? 1 : -1, along = i < 2 ? -1 : 1;
    const p = [p0[0] + 16 * (side * rx + along * fx), p0[1] + 16 * (side * ry + along * fy)];
    ctx.strokeStyle = "#fbbf24"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(...p0); ctx.lineTo(...p); ctx.stroke();
    ctx.beginPath(); ctx.arc(...p, 9, 0, Math.PI * 2); ctx.fillStyle = "#fbbf24"; ctx.fill();
    ctx.fillStyle = "#2a1d00"; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText(i + 1, ...p);
  });
  // labels
  const mid = P(toEN([r.length_m / 2, r.width_m / 2 + 8 / k + 20 / k]));
  ctx.save(); ctx.translate(...mid);
  let ang = hd - Math.PI / 2; if (Math.cos(ang) < 0) ang += Math.PI;
  ctx.rotate(ang); ctx.fillStyle = C.textHi; ctx.font = "600 12px Inter, system-ui"; ctx.textAlign = "center";
  ctx.fillText(`${r.name || "runway"} · ${r.length_m.toFixed(0)} × ${r.width_m.toFixed(0)} m · ${r.heading_true_deg.toFixed(1)}° true`, 0, 0);
  ctx.restore();
  // approach arrow label
  const ap = P(toEN([xmin * 0.85, 0]));
  ctx.fillStyle = C.approach; ctx.font = FONT; ctx.textAlign = "center"; ctx.fillText("approach →", ap[0], ap[1] - 12);
  // north arrow + scale bar
  ctx.save(); ctx.translate(w - 34, 44); ctx.strokeStyle = C.textHi; ctx.fillStyle = C.textHi; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(0, 16); ctx.lineTo(0, -16); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, -20); ctx.lineTo(-6, -8); ctx.lineTo(6, -8); ctx.closePath(); ctx.fill();
  ctx.font = "600 12px Inter, system-ui"; ctx.textAlign = "center"; ctx.fillText("N", 0, 32); ctx.restore();
  const sb = stepM * k;
  ctx.fillStyle = C.textHi; ctx.fillRect(20, h - 24, sb, 3); ctx.font = FONT; ctx.textAlign = "left";
  ctx.fillText(stepM >= 1000 ? `${stepM / 1000} km` : `${stepM} m`, 20, h - 30);
}

function placeCesiumForRunway() {
  const tab = $("runwayTabs").querySelector(".active").dataset.tab;
  if (tab === "map") { $("slotRunwayMap").append($("cesiumStage")); setCesiumMode("pick"); }
}

// =====================================================================================
// jobs / console
// =====================================================================================
let currentJob = null, es = null;
function cmdFor(mode, opts = {}) {
  const out = `runs/${state.run}`;
  const a = [mode, "--out", out, "--config", `${out}/config.json`];
  if (mode === "plan" && opts.preview) a.push("--preview");
  if (mode === "overlay" || mode === "video") a.push("--frames", opts.frames || "cesium_frames");
  if (mode === "overlay") a.push("--labels", opts.labels || "labels_plan.csv");
  if (mode === "video" && opts.overlay) a.push("--overlay");
  return "python approach_gen.py " + a.join(" ");
}

function updateCmdChips() {
  if (!state.run) return;
  const frames = $("oFrames").value || "cesium_frames", labels = $("oLabels").value;
  const cmds = {
    plan: cmdFor("plan", { preview: $("optPreview").checked }),
    overlay: cmdFor("overlay", { frames, labels }),
    video: cmdFor("video", { frames }),
    videoOv: cmdFor("video", { frames, overlay: true }),
  };
  document.querySelectorAll(".cmd[data-cmd]").forEach(box => {
    const c = cmds[box.dataset.cmd]; box.innerHTML = "";
    box.append(el("span", { title: c }, c), el("button", { title: "Copy command", onclick: () => copyText(c) }, "⧉"));
  });
}

function logLine(t) {
  const cls = t.startsWith("$ ") ? "cmdline" : /\[warning\]|WARNING/i.test(t) ? "warnline" : /error|traceback|exception/i.test(t) ? "errline" : "";
  const line = el("div", { class: cls }, t);
  const log = $("jobLog"), atEnd = log.scrollTop + log.clientHeight >= log.scrollHeight - 30;
  log.append(line); if (atEnd) log.scrollTop = log.scrollHeight;
}

function setJobUI(info) {
  $("jobPill").className = "pill " + info.status; $("jobPill").textContent = info.status;
  $("jobTitle").textContent = info.command;
  $("jobCancel").disabled = info.status !== "running";
  document.querySelectorAll("#btnPlan, #btnOverlay, #btnVideo, #btnVideoOv, #btnAllOut").forEach(b => b.disabled = info.status === "running");
}

function startJob(mode, options = {}) {
  return followJob(() => api("jobs", { method: "POST", body: { run: state.run, mode, options, config: state.config } }), mode);
}

// starts a job with `post()` and shows its live log in the console; resolves with the final job info
export function followJob(post, label) {
  const mode = label;
  return new Promise(async (resolve) => {
    let info;
    try { info = await post(); }
    catch (e) { toast(e.message, "err", 6000); return resolve(null); }
    currentJob = info; $("jobLog").innerHTML = ""; $("jobBar").style.width = "0"; $("jobProg").textContent = "";
    $("console").classList.remove("collapsed"); setJobUI(info);
    if (es) es.close();
    es = new EventSource(`/api/jobs/${info.id}/events`);
    es.addEventListener("log", (e) => logLine(JSON.parse(e.data)));
    es.addEventListener("progress", (e) => {
      const p = JSON.parse(e.data); if (!p) return;
      $("jobBar").style.width = `${(100 * p[0] / p[1]).toFixed(1)}%`;
      $("jobProg").textContent = `${p[2]} ${p[0]}/${p[1]}`;
    });
    es.addEventListener("end", async (e) => {
      const fin = JSON.parse(e.data); es.close(); es = null; currentJob = fin; setJobUI(fin);
      if (fin.status === "done") { $("jobBar").style.width = "100%"; toast(`${mode} finished`, "ok"); }
      else toast(`${mode} ${fin.status} (exit code ${fin.code})`, "err", 6000);
      await refreshStatus();
      emit("job-end", fin);
      resolve(fin);
    });
    es.onerror = () => {};   // EventSource reconnects by itself while the job runs
  });
}

// =====================================================================================
// plan step
// =====================================================================================
let planLoadedFor = null, labelRows = [], labelCols = [];
const LCOLS = [["frame", "frame", 0], ["t_s", "t s", 2], ["phase", "phase"], ["dist_to_thr_m", "dist m", 0], ["height_above_rwy_m", "height m", 1],
  ["lateral_dev_m", "lateral m", 1], ["glide_dev_m", "gs dev m", 1], ["pitch_deg", "pitch°", 2], ["roll_deg", "roll°", 2],
  ["hdg_true_deg", "hdg°", 1], ["all_corners_visible", "full"], ["keypoint", "keypoint"]];

async function runPlan() {
  await saveNow();
  const fin = await startJob("plan", { preview: $("optPreview").checked });
  if (fin && fin.status === "done") { planLoadedFor = null; loadPlanView(); }
}

async function loadPlanView() {
  const st = state.status; if (!st) return;
  $("planStale").classList.toggle("hidden", !st.plan_stale);
  const v = st.videos["preview.mp4"];
  $("planInfo").innerHTML = (st.has_plan ? [
    ["Planned frames", st.planned_frames], ["Image", `${state.config.camera.plan_width}×${state.config.camera.plan_height}`],
    ["Preview video", v ? `${(v.size / 1e6).toFixed(1)} MB` : "–"], ["Generated", v ? new Date(v.mtime * 1000).toLocaleTimeString() : "–"],
    ["Status", st.plan_stale ? "out of date" : "up to date"],
  ] : [["Status", "not generated"]]).map(([k, x]) => `<span>${k}</span><span>${x}</span>`).join("");
  const key = `${state.run}:${v ? v.mtime : 0}:${st.planned_frames}`;
  if (planLoadedFor === key) return;
  planLoadedFor = key;
  const video = $("previewVideo");
  if (v) { video.src = runUrl("preview.mp4") + "?v=" + v.mtime; $("previewEmpty").classList.add("hidden"); }
  else { video.removeAttribute("src"); video.load(); $("previewEmpty").classList.remove("hidden"); }
  labelRows = [];
  if (st.has_plan) {
    try {
      const txt = await (await fetch(runUrl("labels_plan.csv"))).text();
      const lines = txt.trim().split(/\r?\n/), head = lines[0].split(",");
      labelCols = head;
      labelRows = lines.slice(1).map(l => l.split(","));
    } catch (e) {}
  }
  $("labelsCount").textContent = labelRows.length ? `${labelRows.length} rows · click a row to seek` : "";
  renderTable(true);
}

let curRow = -1;
function renderTable(reset) {
  const box = $("labelsTable");
  if (reset) { box.innerHTML = ""; box.scrollTop = 0; }
  if (!labelRows.length) { box.innerHTML = '<div class="empty">No labels yet.</div>'; return; }
  const RH = 26, idx = LCOLS.map(([c]) => labelCols.indexOf(c));
  box.style.setProperty("--cols", "60px 64px 80px repeat(8, 1fr) 1.2fr");
  let inner = box.querySelector(".vinner");
  if (!inner) {
    const head = el("div", { class: "vrow vhead", style: "position:sticky" }, ...LCOLS.map(([, n]) => el("span", {}, n)));
    inner = el("div", { class: "vinner", style: "position:relative" });
    box.append(head, inner);
    box.onscroll = () => renderTable(false);
  }
  inner.style.height = labelRows.length * RH + "px";
  const first = Math.max(0, Math.floor(box.scrollTop / RH) - 5), last = Math.min(labelRows.length, first + Math.ceil(box.clientHeight / RH) + 10);
  inner.innerHTML = "";
  for (let r = first; r < last; r++) {
    const row = labelRows[r];
    const cells = LCOLS.map(([c, , d], j) => {
      const v = row[idx[j]] ?? "";
      if (c === "phase") return el("span", { class: "phase-tag " + v }, v);
      if (c === "all_corners_visible") return el("span", {}, v === "1" ? "✓" : "");
      return el("span", {}, d !== undefined && v !== "" ? (+v).toFixed(d) : v);
    });
    inner.append(el("div", { class: "vrow" + (r === curRow ? " cur" : ""), style: `top:${r * RH}px`, onclick: () => seekRow(r) }, ...cells));
  }
}
function videoFps() { return state.config.trajectory.fps / state.config.trajectory.frame_step; }
function seekRow(r) { const v = $("previewVideo"); if (v.src) v.currentTime = (r + 0.5) / videoFps(); curRow = r; renderTable(false); }

// =====================================================================================
// output step
// =====================================================================================
let outLoadedFor = null, outFiles = [];
async function loadOutputView() {
  const st = state.status; if (!st) return;
  const sel = $("oFrames"), prev = sel.value;
  const dirs = Object.keys(st.frames).filter(d => !d.endsWith("_overlay") && d !== "preview");
  if (!dirs.includes("cesium_frames")) dirs.unshift("cesium_frames");
  sel.innerHTML = ""; dirs.forEach(d => sel.append(el("option", { value: d }, `${d} (${st.frames[d] || 0} frames)`)));
  sel.value = dirs.includes(prev) ? prev : (st.frames.cesium_frames ? "cesium_frames" : dirs.find(d => st.frames[d]) || "cesium_frames");
  if (sel.value === "frames" && st.has_labels_msfs) $("oLabels").value = "labels.csv";
  updateCmdChips();
  // videos
  const vl = $("videoList"); vl.innerHTML = "";
  const vids = Object.entries(st.videos);
  if (!vids.length) vl.append(el("div", { class: "muted small" }, "No videos yet."));
  vids.forEach(([n, v]) => vl.append(el("a", { href: runUrl(n), download: n }, el("span", {}, "⬇ " + n), el("span", {}, `${(v.size / 1e6).toFixed(1)} MB`))));
  const vs = $("oVideoSel"), pv = vs.value; vs.innerHTML = "";
  vids.forEach(([n]) => vs.append(el("option", { value: n }, n)));
  const pref = [pv !== "preview.mp4" ? pv : null, sel.value + "_overlay.mp4", sel.value + ".mp4", "preview.mp4"].find(n => n && st.videos[n]);
  if (pref) vs.value = pref;
  setOutVideo();
  const key = `${state.run}:${sel.value}:${st.frames[sel.value] || 0}:${st.frames[sel.value + "_overlay"] || 0}`;
  if (outLoadedFor !== key) { outLoadedFor = key; await loadFrameList(); }
}
function setOutVideo() {
  const st = state.status, n = $("oVideoSel").value, v = $("outVideo");
  if (n && st.videos[n]) { const src = runUrl(n) + "?v=" + st.videos[n].mtime; if (!v.src.endsWith(src)) v.src = src; }
  else { v.removeAttribute("src"); v.load(); }
}
async function loadFrameList() {
  try { outFiles = await api(`runs/${encodeURIComponent(state.run)}/frames?dir=${encodeURIComponent($("oFrames").value)}`); }
  catch (e) { outFiles = []; }
  const s = $("oSlider"); s.max = Math.max(0, outFiles.length - 1); if (+s.value > +s.max) s.value = 0; setRangeFill(s);
  showOutFrame();
}
function showOutFrame() {
  const box = $("oImages"), dir = $("oFrames").value, f = outFiles[+$("oSlider").value];
  if (!f) { box.innerHTML = '<div class="empty" style="flex:1">No frames in this folder yet. Render them in step 6.</div>'; $("oFrameLabel").textContent = ""; return; }
  const view = $("oView").querySelector(".active").dataset.v, hasOv = !!state.status.frames[dir + "_overlay"];
  const raw = runUrl(`${dir}/${f}`), ov = runUrl(`${dir}_overlay/${f}`);
  const srcs = view === "raw" ? [raw] : view === "overlay" ? [hasOv ? ov : null] : [raw, hasOv ? ov : null];
  box.innerHTML = "";
  srcs.forEach(s => box.append(s ? el("img", { src: s, alt: f }) : el("div", { class: "empty", style: "flex:1" }, "No overlay yet: press “Draw overlay”.")));
  $("oFrameLabel").textContent = `${f} · ${+$("oSlider").value + 1} / ${outFiles.length}`;
}

// =====================================================================================
// boot
// =====================================================================================
async function boot() {
  try {
    const d = await api("defaults");
    state.defaults = d.config; state.platform = d.platform;
  } catch (e) { toast("Cannot reach studio.py: " + e.message, "err", 10000); return; }

  buildGroups($("trajParams"), TRAJECTORY);
  buildGroups($("camParams"), [...CAMERA, ...SCENE]);
  buildRunwayParams();
  initTrajectory();
  initCesium();
  initRunwayFinder({ followJob });
  rwySurface = new Surface($("rwyCanvas"), drawRunwaySchematic);

  // nav
  document.querySelectorAll("#steps li").forEach(li => li.onclick = () => showStep(li.dataset.step));
  $("runSwitch").onclick = () => showStep("run");
  $("btnUndo").onclick = undo; $("btnRedo").onclick = redo;
  document.addEventListener("keydown", (e) => {
    if (!(e.ctrlKey || e.metaKey) || e.target.closest("input[type=text], textarea")) return;
    if (e.key.toLowerCase() === "z") { e.preventDefault(); e.shiftKey ? redo() : undo(); }
    else if (e.key.toLowerCase() === "y") { e.preventDefault(); redo(); }
  });

  // run step
  $("btnCreateRun").onclick = createRun;
  $("newRunName").addEventListener("keydown", (e) => { if (e.key === "Enter") createRun(); });
  $("btnRefreshRuns").onclick = loadRuns;
  $("btnLoadCfg").onclick = async () => {
    if (!state.run) return toast("Open a run first.", "warn");
    const name = $("cfgList").value; if (!name) return;
    loadConfig(deepMerge(state.defaults, await api(`configs/${encodeURIComponent(name)}`)), { resetHistory: false });
    await saveNow(); toast(`Loaded ${name} into ${state.run}`, "ok");
  };
  $("btnSaveCfg").onclick = async () => {
    const name = $("cfgSaveName").value.trim();
    if (!state.config) return toast("Open a run first.", "warn");
    try { const r = await api(`configs/${encodeURIComponent(name)}`, { method: "POST", body: state.config }); toast(`Saved ${r.file}`, "ok"); loadConfigList(); }
    catch (e) { toast(e.message, "err"); }
  };

  // runway tabs
  $("runwayTabs").querySelectorAll("button").forEach(b => b.onclick = () => {
    $("runwayTabs").querySelectorAll("button").forEach(x => x.classList.toggle("active", x === b));
    document.querySelectorAll('[data-step="runway"] .tab-body').forEach(t => t.classList.toggle("hidden", t.dataset.tab !== b.dataset.tab));
    if (b.dataset.tab === "map") placeCesiumForRunway(); else requestAnimationFrame(() => rwySurface.resize());
  });

  // plan
  $("btnPlan").onclick = runPlan;
  $("optPreview").onchange = updateCmdChips;
  $("previewVideo").addEventListener("timeupdate", () => {
    const r = Math.floor($("previewVideo").currentTime * videoFps());
    if (r !== curRow && r < labelRows.length) {
      curRow = r; const box = $("labelsTable"), RH = 26;
      if (r * RH < box.scrollTop || r * RH > box.scrollTop + box.clientHeight - 2 * RH) box.scrollTop = r * RH - box.clientHeight / 3;
      renderTable(false);
    }
  });

  // output
  const opts = () => ({ frames: $("oFrames").value, labels: $("oLabels").value });
  $("btnOverlay").onclick = () => startJob("overlay", opts());
  $("btnVideo").onclick = () => startJob("video", opts());
  $("btnVideoOv").onclick = () => startJob("video", { ...opts(), overlay: true });
  $("btnAllOut").onclick = async () => {
    for (const [m, o] of [["overlay", opts()], ["video", opts()], ["video", { ...opts(), overlay: true }]]) {
      const fin = await startJob(m, o); if (!fin || fin.status !== "done") return;
    }
  };
  $("oFrames").onchange = () => { outLoadedFor = null; loadOutputView(); };
  $("oLabels").onchange = updateCmdChips;
  $("oSlider").addEventListener("input", (e) => { setRangeFill(e.target); showOutFrame(); });
  $("oView").querySelectorAll("button").forEach(b => b.onclick = () => {
    $("oView").querySelectorAll("button").forEach(x => x.classList.toggle("active", x === b)); showOutFrame();
  });
  $("oVideoSel").onchange = setOutVideo;

  // console
  const toggleConsole = () => $("console").classList.toggle("collapsed");
  $("consoleToggle").onclick = toggleConsole; $("consoleClose").onclick = toggleConsole; $("btnConsole").onclick = toggleConsole;
  $("jobCopy").onclick = () => currentJob && copyText(currentJob.command);
  $("jobCancel").onclick = () => currentJob && api(`jobs/${currentJob.id}/cancel`, { method: "POST" });

  // reactions
  on("config", () => { updateRunwayPanel(); updateNav(); rwySurface.invalidate(); });
  on("sim", () => { updateRunwayPanel(); updateNav(); rwySurface.invalidate(); });
  on("cursor", () => { if (state.step === "runway") rwySurface.invalidate(); });
  on("status", () => {
    updateNav();
    if (state.step === "plan") loadPlanView();
    if (state.step === "output") loadOutputView();
  });
  on("run", () => { updateCmdChips(); updateNav(); });
  on("request-plan", () => { showStep("plan"); runPlan(); });
  on("job-end", (fin) => { if (fin.mode === "plan") planLoadedFor = null; outLoadedFor = null; });

  await loadConfigList();
  const runs = await api("runs").catch(() => []);
  const last = (() => { try { return localStorage.getItem("studio.run"); } catch (e) { return null; } })();
  const hashStep = location.hash.slice(1);
  if (last && runs.some(r => r.name === last)) {
    await openRun(last);
    showStep(STEPS[hashStep] ? hashStep : "trajectory");
  } else showStep("run");
  updateNav();
}

boot();

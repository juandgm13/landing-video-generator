// Core: API client, shared state, events, small UI helpers.

export const $ = (id) => document.getElementById(id);
export const el = (tag, attrs = {}, ...children) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v;
    else if (k === "html") e.innerHTML = v;
    else if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
    else if (v !== undefined && v !== null && v !== false) e.setAttribute(k, v === true ? "" : v);
  }
  for (const c of children.flat()) if (c !== null && c !== undefined) e.append(c.nodeType ? c : String(c));
  return e;
};
export const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
export const fmt = (v, d = 1) => (v === "" || v === null || v === undefined || Number.isNaN(+v)) ? "–" : (+v).toFixed(d);
export const deepCopy = (o) => JSON.parse(JSON.stringify(o));

// ---------- API ----------
export async function api(path, { method = "GET", body } = {}) {
  const res = await fetch("/api/" + path, {
    method, headers: body !== undefined ? { "Content-Type": "application/json" } : {},
    body: body !== undefined ? JSON.stringify(body) : undefined,
  });
  const txt = await res.text();
  let data = null;
  try { data = txt ? JSON.parse(txt) : null; } catch (e) { data = { error: txt }; }
  if (!res.ok) throw new Error((data && data.error) || `${res.status} ${res.statusText}`);
  return data;
}

// ---------- events ----------
const listeners = {};
export function on(evt, fn) { (listeners[evt] ||= []).push(fn); }
export function emit(evt, ...a) { (listeners[evt] || []).forEach(fn => { try { fn(...a); } catch (e) { console.error(e); } }); }

// ---------- shared state ----------
export const state = {
  defaults: null,      // CONFIG from approach_gen.py
  platform: "",
  run: null,           // current run name
  status: null,        // run status from the server
  config: null,        // full config being edited
  sim: null,           // last /api/simulate result
  simError: null,
  cursor: 0,           // index into sim.samples
  step: "run",
};

export function getPath(obj, path) { return path.split(".").reduce((o, k) => (o == null ? o : o[k]), obj); }
export function setPath(obj, path, v) {
  const ks = path.split("."); let o = obj;
  for (const k of ks.slice(0, -1)) o = (o[k] ??= {});
  o[ks[ks.length - 1]] = v;
}

// ---------- config editing: history, autosave, simulation ----------
const hist = { past: [], future: [], last: null, timer: 0 };
let saveTimer = 0;

export function loadConfig(cfg, { resetHistory = true } = {}) {
  state.config = cfg;
  if (resetHistory) { hist.past = []; hist.future = []; hist.last = JSON.stringify(cfg); }
  emit("config", { all: true });
  requestSim();
  updateUndo();
}

export function setConfig(path, value, { commit = true } = {}) {
  setPath(state.config, path, value);
  emit("config", { path });
  requestSim();
  scheduleSave();
  if (commit) scheduleCommit();
}

export function patchConfig(patch) {
  const walk = (src, prefix) => {
    for (const [k, v] of Object.entries(src)) {
      const p = prefix ? `${prefix}.${k}` : k;
      if (v && typeof v === "object" && !Array.isArray(v)) walk(v, p); else setPath(state.config, p, deepCopy(v));
    }
  };
  walk(patch, "");
  emit("config", { all: true });
  requestSim(); scheduleSave(); scheduleCommit();
}

function scheduleCommit() {
  clearTimeout(hist.timer);
  hist.timer = setTimeout(() => {
    const now = JSON.stringify(state.config);
    if (now === hist.last) return;
    if (hist.last) hist.past.push(hist.last);
    if (hist.past.length > 100) hist.past.shift();
    hist.future = []; hist.last = now; updateUndo();
  }, 450);
}
export function undo() {
  clearTimeout(hist.timer);
  const now = JSON.stringify(state.config);
  if (now !== hist.last) { hist.past.push(hist.last); hist.last = now; }
  if (!hist.past.length) return;
  hist.future.push(hist.last); hist.last = hist.past.pop();
  state.config = JSON.parse(hist.last);
  emit("config", { all: true }); requestSim(); scheduleSave(); updateUndo();
}
export function redo() {
  if (!hist.future.length) return;
  hist.past.push(hist.last); hist.last = hist.future.pop();
  state.config = JSON.parse(hist.last);
  emit("config", { all: true }); requestSim(); scheduleSave(); updateUndo();
}
function updateUndo() {
  const u = $("btnUndo"), r = $("btnRedo");
  if (u) u.disabled = !hist.past.length && JSON.stringify(state.config) === hist.last;
  if (r) r.disabled = !hist.future.length;
}

export function saveState(kind, text) {
  const s = $("saveState"); if (!s) return;
  s.className = "save-state " + (kind || "");
  s.lastElementChild.textContent = text;
}

function scheduleSave() {
  if (!state.run) return;
  saveState("busy", "Saving…");
  clearTimeout(saveTimer);
  saveTimer = setTimeout(saveNow, 700);
}
export async function saveNow() {
  clearTimeout(saveTimer);
  if (!state.run || !state.config) return;
  try {
    const r = await api(`runs/${encodeURIComponent(state.run)}/config`, { method: "POST", body: state.config });
    saveState("", "Saved to " + r.path);
    if (r.changed) refreshStatus();
  } catch (e) { saveState("err", "Not saved: " + e.message); }
}

// simulation: at most one request in flight; the latest config always wins
let simBusy = false, simAgain = false;
export async function requestSim() {
  if (!state.config) return;
  if (simBusy) { simAgain = true; return; }
  simBusy = true;
  const sent = JSON.stringify(state.config);
  try {
    const sim = await api("simulate", { method: "POST", body: { config: JSON.parse(sent) } });
    const frac = state.sim && state.sim.samples.length > 1 ? state.cursor / (state.sim.samples.length - 1) : 0;
    state.sim = sim; state.simError = null;
    state.cursor = Math.round(frac * (sim.samples.length - 1));
    emit("sim");
  } catch (e) {
    state.simError = e.message; emit("sim");
  } finally {
    simBusy = false;
    if (simAgain) { simAgain = false; requestSim(); }
  }
}

export async function refreshStatus() {
  if (!state.run) { state.status = null; emit("status"); return; }
  try { state.status = await api(`runs/${encodeURIComponent(state.run)}`); }
  catch (e) { state.status = null; }
  emit("status");
}

// ---------- UI helpers ----------
export function toast(msg, kind = "", ms = 3500) {
  const t = el("div", { class: "toast " + kind }, msg);
  $("toasts").append(t);
  setTimeout(() => { t.style.opacity = "0"; t.style.transition = "opacity .3s"; setTimeout(() => t.remove(), 300); }, ms);
}

export function setRangeFill(input) {
  const a = +input.min, b = +input.max, v = +input.value;
  input.style.setProperty("--p", (b > a ? ((v - a) / (b - a)) * 100 : 0) + "%");
}

let tipEl = null;
export function tooltip(text, x, y) {
  if (!text) { if (tipEl) tipEl.style.display = "none"; return; }
  if (!tipEl) { tipEl = el("div", { class: "tooltip" }); document.body.append(tipEl); }
  tipEl.textContent = text; tipEl.style.display = "block";
  tipEl.style.left = (x + 14) + "px"; tipEl.style.top = (y + 12) + "px";
}

export async function copyText(txt) {
  try { await navigator.clipboard.writeText(txt); toast("Copied to clipboard", "ok", 1500); }
  catch (e) { prompt("Copy:", txt); }
}

export const runUrl = (path) => `/runs/${encodeURIComponent(state.run)}/${path}`;

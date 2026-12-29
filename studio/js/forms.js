// Parameter schema and generated forms bound to state.config.
import { $, el, state, on, api, toast, getPath, setConfig, patchConfig, setRangeFill, clamp } from "./core.js";

const KT = 1.943844, NM = 1852;

// type: num (slider + number), pair (two numbers), vec3, text, int, select
export const TRAJECTORY = [
  { title: "Approach", fields: [
    { k: "trajectory.start_dist_m", label: "Start distance", unit: "m", min: 200, max: 15000, step: 50,
      help: "Distance before the threshold where the video starts.", hint: v => `${(v / NM).toFixed(1)} NM` },
    { k: "trajectory.glide_slope_deg", label: "Glide slope", unit: "°", min: 1, max: 8, step: 0.1,
      help: "Glide path angle (3° is standard)." },
    { k: "trajectory.aim_point_m", label: "Aim point", unit: "m", min: 0, max: 1200, step: 5,
      help: "Where the glide path meets the runway, measured past the threshold." },
    { k: "trajectory.ground_speed_mps", label: "Ground speed", unit: "m/s", min: 20, max: 120, step: 1,
      help: "Speed along the approach.", hint: v => `${(v * KT).toFixed(0)} kt` },
  ] },
  { title: "Flare & touchdown", fields: [
    { k: "trajectory.flare_height_m", label: "Flare height", unit: "m", min: 1, max: 60, step: 0.5,
      help: "Height above the runway where the flare starts." },
    { k: "trajectory.flare_float_m", label: "Float", unit: "m", min: 0, max: 1000, step: 5,
      help: "Meters the aircraft floats past the aim point before touchdown." },
    { k: "trajectory.flare_pitch_deg", label: "Flare pitch", unit: "°", min: 0, max: 12, step: 0.1,
      help: "Pitch attitude during the flare." },
    { k: "trajectory.eye_height_m", label: "Eye height", unit: "m", min: 0.5, max: 20, step: 0.1,
      help: "Camera height above the runway with the aircraft on the ground." },
  ] },
  { title: "Rollout", fields: [
    { k: "trajectory.rollout_m", label: "Rollout length", unit: "m", min: 0, max: 3000, step: 10,
      help: "Meters rolled after touchdown (0 = end at touchdown)." },
    { k: "trajectory.rollout_end_speed_mps", label: "End speed", unit: "m/s", min: 0, max: 100, step: 1,
      help: "Speed at the end of the rollout.", hint: v => `${(v * KT).toFixed(0)} kt` },
    { k: "trajectory.derotation_m", label: "Derotation", unit: "m", min: 1, max: 800, step: 5,
      help: "Distance to lower the nose after touchdown." },
    { k: "trajectory.ground_pitch_deg", label: "Ground pitch", unit: "°", min: -3, max: 6, step: 0.1,
      help: "Pitch attitude with the nose wheel on the ground." },
  ] },
  { title: "Deviations & noise", presets: true, fields: [
    { k: "trajectory.lateral_dev_m", label: "Lateral deviation", unit: "m", min: 0, max: 200, step: 0.5,
      help: "Maximum lateral wander around the centerline (fades out by touchdown)." },
    { k: "trajectory.vertical_dev_m", label: "Vertical deviation", unit: "m", min: 0, max: 100, step: 0.5,
      help: "Maximum vertical wander around the glide path (fades out by touchdown)." },
    { k: "trajectory.crab_deg", label: "Crab", unit: "°", min: 0, max: 20, step: 0.1,
      help: "Maximum heading offset from the runway heading." },
    { k: "trajectory.roll_deg", label: "Roll", unit: "°", min: 0, max: 30, step: 0.1, help: "Maximum bank angle." },
    { k: "trajectory.pitch_mean_deg", label: "Mean pitch", unit: "°", min: -5, max: 10, step: 0.1,
      help: "Typical nose-up attitude on approach." },
    { k: "trajectory.pitch_var_deg", label: "Pitch variation", unit: "°", min: 0, max: 10, step: 0.1,
      help: "Maximum pitch oscillation around the mean." },
    { k: "trajectory.noise_period_s", type: "pair", label: "Noise periods", unit: "s", min: 0.5, max: 300, step: 0.5,
      sub: ["min", "max"], help: "Oscillation periods: longer = smoother motion." },
  ] },
  { title: "Keypoints", fields: [
    { k: "trajectory.keypoints", type: "keypoints", label: "Keypoints" },
    { k: "trajectory.keypoint_radius_m", label: "Fade radius", unit: "m", min: 50, max: 3000, step: 10,
      help: "How far before and after each keypoint the path is bent to pass through it." },
  ] },
  { title: "Video", fields: [
    { k: "trajectory.fps", type: "select", label: "Frame rate", unit: "fps", options: [24, 25, 30, 50, 60],
      help: "Frames per second of the planned trajectory." },
    { k: "trajectory.frame_step", type: "int", label: "Frame step", min: 1, max: 20, step: 1,
      help: "1 = every frame; 2 = every other frame (half the frames to render)." },
    { k: "trajectory.seed", type: "seed", label: "Random seed", help: "Changes the noise pattern. Same seed = same trajectory." },
  ] },
];

export const NOISE_PRESETS = {
  "No noise": { lateral_dev_m: 0, vertical_dev_m: 0, crab_deg: 0, roll_deg: 0, pitch_var_deg: 0 },
  "Stabilized": { lateral_dev_m: 6, vertical_dev_m: 2, crab_deg: 1, roll_deg: 1, pitch_var_deg: 0.3, noise_period_s: [12, 45] },
  "Moderate": { lateral_dev_m: 20, vertical_dev_m: 8, crab_deg: 3, roll_deg: 3, pitch_var_deg: 1, noise_period_s: [6, 35] },
  "Gusty": { lateral_dev_m: 40, vertical_dev_m: 15, crab_deg: 6, roll_deg: 7, pitch_var_deg: 1.8, noise_period_s: [3, 18] },
};
export const DISTANCE_PRESETS = { "Short final · 1 km": 1000, "2 NM": 3704, "4 NM": 7400, "6 NM": 11112 };

export const CAMERA = [
  { title: "Lens", fields: [
    { k: "camera.hfov_deg", label: "Horizontal FOV", unit: "°", min: 15, max: 120, step: 0.5,
      help: "Horizontal field of view of the rendered image." },
    { k: "camera.tilt_deg", label: "Tilt", unit: "°", min: -30, max: 30, step: 0.1, help: "Extra camera tilt (+ = up)." },
  ] },
  { title: "Mounting", fields: [
    { k: "camera.offset_body_m", type: "vec3", label: "Offset", unit: "m", sub: ["fwd", "right", "down"], step: 0.1,
      help: "Camera offset from the aircraft reference point: forward, right, down." },
  ] },
  { title: "Image", resolutions: true, fields: [
    { k: "camera.plan_width", type: "int", label: "Width", unit: "px", min: 160, max: 7680, step: 2 },
    { k: "camera.plan_height", type: "int", label: "Height", unit: "px", min: 90, max: 4320, step: 2 },
  ] },
];
export const SCENE = [
  { title: "Time of day", time: true, fields: [
    { k: "scene.time_utc", type: "datetime", label: "Date & time (UTC)",
      help: "Render time at the first frame. Sets the sun position: day, golden hour, twilight, dusk or night." },
  ] },
  { title: "Lighting", fields: [
    { k: "scene.lights", type: "choice", label: "Runway lights",
      options: [["auto", "Auto (sun low)"], ["on", "Always on"], ["off", "Off"]],
      help: "Auto turns the airport lights on when the sun is below about 1°." },
    { k: "scene.airport_lights", type: "choice", label: "Airport lights",
      options: [["generated", "Generated from the corners"], ["osm", "OpenStreetMap (whole airport)"], ["none", "None"]],
      help: "Generated: simplified ICAO lights for the landing runway. OpenStreetMap: the real airport — individually mapped lights where they exist, otherwise lights generated from the runways, taxiways and aprons. Downloaded when the plan is generated." },
    { k: "scene.approach_lights", type: "choice", label: "Approach lights",
      options: [["full", "Full + touchdown zone"], ["simple", "Simple"], ["none", "None"]] },
    { k: "scene.papi", type: "choice", label: "PAPI", options: [["left", "Left"], ["right", "Right"], ["both", "Both sides"], ["none", "None"]],
      help: "4 units per side at the aim point; white above each unit's angle, red below. With OpenStreetMap airport lights, a PAPI mapped in OSM is used instead." },
    { k: "scene.environment.osm", type: "bool", label: "Street lights (OpenStreetMap)",
      help: "Street lamps along the roads, terminals and lit aprons, plus light pools on the 3D scenery. Free data (© OpenStreetMap contributors), downloaded when the plan is generated and cached." },
    { k: "scene.environment.night_lights", type: "bool", label: "City glow (NASA night lights)",
      help: "Distant city lights from the NASA Black Marble satellite image (free, no key)." },
    { k: "scene.environment.radius_km", label: "Street lights radius", unit: "km", min: 2, max: 20, step: 1,
      help: "OpenStreetMap streets are loaded this far from the threshold; beyond it only NASA city lights are drawn." },
    { k: "scene.light_intensity", label: "Light intensity", unit: "×", min: 0.2, max: 3, step: 0.1 },
    { k: "scene.night_exposure", label: "Night scenery brightness", min: 0.02, max: 0.6, step: 0.01,
      help: "How bright the 3D scenery stays at night (1 = daylight)." },
  ] },
];

const CONDITION_LABEL = { day: "Day", golden: "Golden hour", twilight: "Twilight", dusk: "Dusk", night: "Night" };
export function sunSummary(sc) {
  if (!sc) return "";
  return `<span class="cond ${sc.light_condition}">${CONDITION_LABEL[sc.light_condition]}</span>
    <span>sun <b>${sc.sun_elevation_deg.toFixed(1)}°</b> · az ${sc.sun_azimuth_deg.toFixed(0)}°</span>
    <span>solar time <b>${sc.local_solar_time}</b></span>
    <span>lights <b>${sc.lights_on ? "on" : "off"}</b></span>`;
}

export const RESOLUTIONS = { "1280×720": [1280, 720], "1920×1080": [1920, 1080], "2560×1440": [2560, 1440], "1024×1024": [1024, 1024] };

export const RUNWAY_MANUAL = [
  { k: "runway.name", type: "text", label: "Name" },
  { k: "runway.thr_lat", type: "float", label: "Threshold lat", unit: "°", step: 0.000001 },
  { k: "runway.thr_lon", type: "float", label: "Threshold lon", unit: "°", step: 0.000001 },
  { k: "runway.thr_alt_m", type: "float", label: "Threshold elevation", unit: "m", step: 0.1 },
  { k: "runway.heading_true_deg", label: "True heading", unit: "°", min: 0, max: 360, step: 0.1 },
  { k: "runway.length_m", label: "Length", unit: "m", min: 300, max: 6000, step: 10 },
  { k: "runway.width_m", label: "Width", unit: "m", min: 10, max: 150, step: 1 },
  { k: "runway.far_end_delta_alt_m", label: "Far-end elevation diff", unit: "m", min: -50, max: 50, step: 0.1 },
];

// ---------- builders ----------
const bound = [];   // {path, update()}

const num = (v) => (v === "" || v === null || Number.isNaN(+v)) ? null : +v;
const decimals = (step) => { const s = String(step); return s.includes(".") ? s.split(".")[1].length : 0; };

export function buildField(f) {
  const type = f.type || "num";
  const tip = f.help ? el("span", { class: "tip", title: f.help }, "?") : null;
  const hint = el("span", { class: "hint" });
  const lbl = el("div", { class: "lbl" }, f.label, f.unit ? el("span", { class: "unit" }, f.unit) : null, tip, hint);
  const def = getPath(state.defaults, f.k);
  let row, update;

  if (type === "num" || type === "int" || type === "float") {
    const n = el("input", { type: "number", step: f.step ?? "any", min: f.min, max: f.max });
    const r = type === "num" ? el("input", { type: "range", min: f.min, max: f.max, step: f.step }) : null;
    row = el("div", { class: "prm" }, lbl, n, r);
    const commit = (v, fromRange) => {
      if (v === null) return;
      if (type === "int") v = Math.round(v);
      setConfig(f.k, v);
      if (fromRange) n.value = v; else if (r) { r.value = v; setRangeFill(r); }
      hint.textContent = f.hint ? f.hint(v) : "";
      row.classList.toggle("changed", def !== undefined && v !== def);
    };
    n.addEventListener("change", () => commit(num(n.value), false));
    n.addEventListener("input", () => { const v = num(n.value); if (v !== null && (f.min === undefined || v >= f.min)) commit(v, false); });
    if (r) r.addEventListener("input", () => { setRangeFill(r); commit(+(+r.value).toFixed(decimals(f.step)), true); });
    update = () => {
      const v = getPath(state.config, f.k);
      if (document.activeElement !== n) n.value = v ?? "";
      if (r) { r.value = clamp(+v, +f.min, +f.max); setRangeFill(r); }
      hint.textContent = f.hint && v !== null ? f.hint(+v) : "";
      row.classList.toggle("changed", def !== undefined && v !== def);
    };
  } else if (type === "pair" || type === "vec3") {
    const n = (type === "pair" ? 2 : 3);
    const ins = Array.from({ length: n }, (_, i) => el("input", { type: "number", step: f.step, min: f.min, max: f.max, title: f.sub?.[i] || "", placeholder: f.sub?.[i] || "" }));
    row = el("div", { class: "prm " + (type === "pair" ? "pair" : "vec") }, lbl, ...ins);
    ins.forEach(inp => inp.addEventListener("input", () => {
      const vals = ins.map(i => num(i.value));
      if (vals.some(v => v === null)) return;
      setConfig(f.k, vals);
    }));
    update = () => {
      const v = getPath(state.config, f.k) || [];
      ins.forEach((inp, i) => { if (document.activeElement !== inp) inp.value = v[i] ?? ""; });
      row.classList.toggle("changed", JSON.stringify(v) !== JSON.stringify(def));
    };
  } else if (type === "select") {
    const s = el("select", {}, ...f.options.map(o => el("option", { value: o }, o)));
    row = el("div", { class: "prm" }, lbl, s);
    s.addEventListener("change", () => setConfig(f.k, +s.value));
    update = () => { s.value = getPath(state.config, f.k); };
  } else if (type === "seed") {
    const n = el("input", { type: "number", step: 1, min: 0 });
    const dice = el("button", { class: "btn small", title: "Random seed" }, "🎲");
    const prev = el("button", { class: "btn small", title: "Previous" }, "‹");
    const next = el("button", { class: "btn small", title: "Next" }, "›");
    row = el("div", { class: "prm" }, lbl, el("div"), el("div", { class: "seed-row", style: "grid-column:1/-1" }, n, prev, next, dice));
    n.style.flex = "1";
    const set = (v) => { setConfig(f.k, v); n.value = v; };
    n.addEventListener("input", () => { const v = num(n.value); if (v !== null) set(Math.round(v)); });
    dice.onclick = () => set(Math.floor(Math.random() * 100000));
    prev.onclick = () => set(Math.max(0, (+n.value || 0) - 1));
    next.onclick = () => set((+n.value || 0) + 1);
    update = () => { if (document.activeElement !== n) n.value = getPath(state.config, f.k); };
  } else if (type === "datetime") {
    // UTC date + time, plus an hour-of-day slider that keeps the date
    const d = el("input", { type: "datetime-local", step: 1 });
    const r = el("input", { type: "range", min: 0, max: 1439, step: 1 });
    const hint2 = el("div", { class: "muted small" });
    d.style.gridColumn = "1 / -1";
    row = el("div", { class: "prm text" }, lbl, el("span"), d, el("div", { style: "grid-column:1/-1" }, r, hint2));
    const toIso = (v) => { if (!v) return null; if (v.length === 16) v += ":00"; return v.slice(0, 19) + "Z"; };
    d.addEventListener("change", () => { const v = toIso(d.value); if (v) setConfig(f.k, v); });
    r.addEventListener("input", () => {
      setRangeFill(r);
      const cur = String(getPath(state.config, f.k) || "2026-06-15T12:00:00Z");
      const m = +r.value, hh = String(Math.floor(m / 60)).padStart(2, "0"), mm = String(m % 60).padStart(2, "0");
      setConfig(f.k, `${cur.slice(0, 10)}T${hh}:${mm}:00Z`);
    });
    update = () => {
      const v = String(getPath(state.config, f.k) || "");
      if (document.activeElement !== d) d.value = v.replace("Z", "").slice(0, 19);
      const hm = v.slice(11, 16).split(":").map(Number);
      if (document.activeElement !== r && hm.length === 2) { r.value = hm[0] * 60 + hm[1]; setRangeFill(r); }
      hint2.textContent = v ? `UTC hour of day: ${v.slice(11, 16)}` : "";
    };
  } else if (type === "choice") {
    const s = el("select", {}, ...f.options.map(([v, t]) => el("option", { value: v }, t)));
    row = el("div", { class: "prm text" }, lbl, s);
    s.addEventListener("change", () => setConfig(f.k, s.value));
    update = () => { const v = getPath(state.config, f.k); s.value = v === true ? "left" : v === false ? "none" : v; };
  } else if (type === "bool") {
    const c = el("input", { type: "checkbox" });
    row = el("div", { class: "prm" }, lbl, el("div", { style: "text-align:right" }, c));
    c.addEventListener("change", () => setConfig(f.k, c.checked));
    update = () => { c.checked = !!getPath(state.config, f.k); };
  } else if (type === "keypoints") {
    // editable list of pass-through points (also dragged on the charts)
    const list = el("div", { class: "kp-list" });
    const add = el("button", { class: "btn small" }, "+ Add keypoint");
    row = el("div", { class: "kp-field" },
      el("p", { class: "muted small" }, "Points the path goes through exactly. Drag the pink diamonds on the profile (height) and the top view (lateral); double-click the profile to add one."),
      list, add);
    const cur = () => (getPath(state.config, f.k) || []).map(p => ({ ...p }));
    add.onclick = () => {
      const l = cur(), t = state.config.trajectory;
      let n = l.length + 1; while (l.some(p => p.name === `KP${n}`)) n++;
      l.push({ name: `KP${n}`, dist_m: Math.round(t.start_dist_m / 2 / 10) * 10, vertical_m: 0, lateral_m: 0 });
      setConfig(f.k, l);
    };
    update = () => {
      if (list.contains(document.activeElement)) return;
      const l = cur(); list.innerHTML = "";
      if (!l.length) { list.append(el("div", { class: "muted small" }, "No keypoints.")); return; }
      list.append(el("div", { class: "kp-row kp-head" }, el("span", {}, "name"), el("span", {}, "dist m"), el("span", {}, "vert m"), el("span", {}, "lat m"), el("span")));
      l.forEach((p, i) => {
        const inp = (key, type, step) => {
          const e = el("input", { type, step, value: p[key] ?? "", spellcheck: "false" });
          e.addEventListener("change", () => {
            const v = type === "number" ? +e.value : e.value.trim();
            if (type === "number" && !Number.isFinite(v)) return;
            const ll = cur(); ll[i][key] = v; setConfig(f.k, ll);
          });
          return e;
        };
        const del = el("button", { class: "icon-btn kp-del", title: "Remove" }, "×");
        del.onclick = () => setConfig(f.k, cur().filter((_, j) => j !== i));
        list.append(el("div", { class: "kp-row" }, inp("name", "text"), inp("dist_m", "number", 10), inp("vertical_m", "number", 0.5), inp("lateral_m", "number", 0.5), del));
      });
    };
  } else if (type === "text") {
    const t = el("input", { type: "text", spellcheck: "false" });
    row = el("div", { class: "prm text" }, lbl, t);
    t.addEventListener("input", () => setConfig(f.k, t.value));
    update = () => { if (document.activeElement !== t) t.value = getPath(state.config, f.k) ?? ""; };
  }
  bound.push({ path: f.k, update, row });
  return row;
}

export function buildGroups(container, groups) {
  container.innerHTML = "";
  for (const g of groups) {
    const box = el("details", { class: "group", open: true }, el("summary", {}, el("h4", {}, g.title)));
    if (g.presets) {
      box.append(el("div", { class: "presets" }, ...Object.entries(NOISE_PRESETS).map(([name, p]) =>
        el("button", { class: "btn small", onclick: () => patchConfig({ trajectory: p }) }, name))));
    }
    if (g.title === "Approach") {
      box.append(el("div", { class: "presets" }, ...Object.entries(DISTANCE_PRESETS).map(([name, d]) =>
        el("button", { class: "btn small", onclick: () => setConfig("trajectory.start_dist_m", d) }, name))));
    }
    if (g.resolutions) {
      box.append(el("div", { class: "presets" }, ...Object.entries(RESOLUTIONS).map(([name, [w, h]]) =>
        el("button", { class: "btn small", onclick: () => patchConfig({ camera: { plan_width: w, plan_height: h } }) }, name))));
    }
    g.fields.forEach(f => box.append(buildField(f)));
    if (g.time) {
      const info = el("div", { class: "sun-info" });
      const presets = el("div", { class: "presets mt-s" }, ...[["day", "☀ Day"], ["golden", "Golden hour"], ["twilight", "Twilight"], ["dusk", "Dusk"], ["night", "☾ Night"]]
        .map(([k, t]) => el("button", { class: "btn small", onclick: async () => {
          try { const r = await api("sun_presets", { method: "POST", body: { config: state.config } }); setConfig("scene.time_utc", r[k]); }
          catch (e) { toast(e.message, "err"); }
        } }, t)));
      box.append(presets, info);
      on("sim", () => { info.innerHTML = sunSummary(state.sim && state.sim.scene); });
    }
    container.append(box);
  }
}

export function refreshForms() { bound.forEach(b => b.update()); }
export function boundRows(prefix) { return bound.filter(b => b.path.startsWith(prefix)); }

on("config", refreshForms);

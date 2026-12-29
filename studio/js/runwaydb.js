// "Find runway" window: search the local OurAirports database, check a runway against OpenStreetMap
// and use it as the runway of the run (corners + manual fields).
import { $, el, api, state, toast, patchConfig, setConfig, emit } from "./core.js";
import { cesiumReady, sampleHeights, flyToRunway } from "./cesium.js";

const TYPES = [["large_airport", "Large"], ["medium_airport", "Medium"], ["small_airport", "Small"],
               ["heliport", "Heliport"], ["seaplane_base", "Seaplane base"]];
const SURFACES = [["paved", "Paved"], ["unpaved", "Unpaved"], ["water", "Water"], ["unknown", "Unknown"]];
const TYPE_LABEL = Object.fromEntries(TYPES);
const COLS = [["icao", "ICAO", "icao"], ["iata", "IATA"], ["airport", "Airport", "airport"], ["municipality", "City"],
              ["country", "Ctry", "country"], ["end_ident", "Rwy"], ["size", "Length × width", "length"],
              ["surface_cat", "Surface"], ["lighted", "Lights"], ["thr_elev_m", "Elev m", "elevation"], ["heading_true", "Hdg"]];
const PAGE = 50;

let follow = null, rows = [], total = 0, offset = 0, sort = "", selected = -1, detail = null, osm = null, timer = 0;

const qs = (o) => Object.entries(o).filter(([, v]) => v !== "" && v != null).map(([k, v]) => `${k}=${encodeURIComponent(v)}`).join("&");
const fmt = (v, d = 0) => (v == null || Number.isNaN(+v) ? "–" : (+v).toFixed(d));

function filters() {
  const checked = (name) => [...document.querySelectorAll(`#rdbModal input[name=${name}]:checked`)].map(i => i.value).join(",");
  return {
    q: $("rdbQ").value.trim(), country: $("rdbCountry").value, region: $("rdbRegion").value,
    type: checked("rdbType"), surface: checked("rdbSurface"), lighted: $("rdbLighted").value,
    scheduled: $("rdbScheduled").value, has_coords: $("rdbCoords").checked ? "1" : "",
    min_len: $("rdbMinLen").value, max_len: $("rdbMaxLen").value, min_width: $("rdbMinWidth").value,
    closed: $("rdbClosed").checked ? "1" : "", sort, offset, limit: PAGE,
  };
}

async function refreshStatus() {
  let st = { built: false };
  try { st = await api("runways/status"); } catch (e) {}
  $("rdbStatus").textContent = st.built ? `${st.runway_ends.toLocaleString()} runway ends · ${st.airports.toLocaleString()} airports · updated ${st.date}` : "Database not downloaded yet";
  $("rdbUpdate").textContent = st.built ? "Update database" : "Download database (~17 MB)";
  $("rdbEmpty").classList.toggle("hidden", !!st.built);
  return st;
}

async function loadCountries() {
  const sel = $("rdbCountry");
  if (sel.options.length > 1) return;
  try {
    const list = await api("runways/countries");
    for (const c of list) sel.append(el("option", { value: c.code }, `${c.name} (${c.code})`));
  } catch (e) {}
}

async function loadRegions() {
  const sel = $("rdbRegion"); sel.innerHTML = ""; sel.append(el("option", { value: "" }, "All regions"));
  const c = $("rdbCountry").value;
  sel.disabled = !c;
  if (!c) return;
  try { for (const r of await api(`runways/regions?country=${c}`)) sel.append(el("option", { value: r.code }, r.name)); } catch (e) {}
}

function schedule() { clearTimeout(timer); timer = setTimeout(() => { offset = 0; search(); }, 250); }

async function search() {
  let res;
  try { res = await api("runways/search?" + qs(filters())); } catch (e) { toast(e.message, "err"); return; }
  rows = res.rows; total = res.total; selected = rows.length ? 0 : -1;
  renderTable();
  if (selected >= 0) select(0); else renderDetail();
}

function cell(r, k) {
  if (k === "size") return `${fmt(r.length_m)} × ${fmt(r.width_m)} m`;
  if (k === "lighted") return r.lighted ? "✓" : "";
  if (k === "thr_elev_m") return fmt(r.thr_elev_m);
  if (k === "heading_true") return r.heading_true == null ? "–" : `${fmt(r.heading_true, 1)}°`;
  if (k === "surface_cat") return r.surface_cat;
  return r[k] || "";
}

function renderTable() {
  const t = $("rdbTable"); t.innerHTML = "";
  const head = el("tr", {}, ...COLS.map(([k, n, s]) => el("th", {
    class: (s ? "sortable" : "") + (sort === s ? " sorted" : ""), onclick: s ? () => { sort = sort === s ? "" : s; offset = 0; search(); } : null,
  }, n)));
  t.append(el("thead", {}, head));
  const body = el("tbody");
  rows.forEach((r, i) => body.append(el("tr", {
    class: (i === selected ? "sel" : "") + (r.has_coords ? "" : " nocoords"), onclick: () => select(i), ondblclick: () => { select(i).then(useRunway); },
  }, ...COLS.map(([k]) => el("td", { class: "c-" + k }, cell(r, k))))));
  t.append(body);
  $("rdbCount").textContent = total ? `${total.toLocaleString()} results · ${offset + 1}–${Math.min(offset + PAGE, total)}` : "No results";
  $("rdbPrev").disabled = offset === 0; $("rdbNext").disabled = offset + PAGE >= total;
}

async function select(i) {
  selected = i; osm = null;
  document.querySelectorAll("#rdbTable tbody tr").forEach((tr, k) => tr.classList.toggle("sel", k === i));
  const tr = document.querySelectorAll("#rdbTable tbody tr")[i]; if (tr) tr.scrollIntoView({ block: "nearest" });
  const r = rows[i];
  detail = null; renderDetail();
  try { detail = await api(`runways/${r.id}?displaced=${$("rdbDisplaced") && !$("rdbDisplaced").checked ? 0 : 1}`); } catch (e) { toast(e.message, "err"); }
  renderDetail();
}

function drawSchematic(cv, d) {
  const ctx = cv.getContext("2d"), W = cv.width = cv.clientWidth * 2, H = cv.height = cv.clientHeight * 2;
  ctx.clearRect(0, 0, W, H);
  const c = d.corners; if (!c) return;
  const r = d.row, lat0 = c[0][0], lon0 = c[0][1], k = Math.cos(lat0 * Math.PI / 180);
  const pts = [...c.map(p => [(p[1] - lon0) * k, p[0] - lat0])];
  const end = r.thr_lat != null ? [(r.thr_lon - lon0) * k, r.thr_lat - lat0] : null;
  if (end && !osm) pts.push(end);
  const xs = pts.map(p => p[0]), ys = pts.map(p => p[1]);
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const s = Math.min((W - 60) / ((x1 - x0) || 1e-6), (H - 60) / ((y1 - y0) || 1e-6));
  const P = (p) => [W / 2 + (p[0] - (x0 + x1) / 2) * s, H / 2 - (p[1] - (y0 + y1) / 2) * s];
  // displaced part (pavement before the threshold)
  if (end && !osm && (r.displaced_m || 0) > 0) {
    const a = P(end), b = P([(c[0][1] + c[1][1]) / 2 - lon0, (c[0][0] + c[1][0]) / 2 - lat0].map((v, i) => i === 0 ? v * k : v));
    ctx.strokeStyle = "#64748b"; ctx.setLineDash([6, 6]); ctx.lineWidth = 6; ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke(); ctx.setLineDash([]);
  }
  const q = c.map(p => P([(p[1] - lon0) * k, p[0] - lat0]));
  ctx.fillStyle = "#3b4a5f"; ctx.strokeStyle = "#94a3b8"; ctx.lineWidth = 2;
  ctx.beginPath(); q.forEach((p, i) => (i ? ctx.lineTo(...p) : ctx.moveTo(...p))); ctx.closePath(); ctx.fill(); ctx.stroke();
  ctx.strokeStyle = "#fff"; ctx.lineWidth = 5; ctx.beginPath(); ctx.moveTo(...q[0]); ctx.lineTo(...q[1]); ctx.stroke();
  ctx.font = "600 22px Inter, system-ui"; ctx.fillStyle = "#38bdf8"; ctx.textAlign = "center";
  const mid = [(q[0][0] + q[1][0]) / 2, (q[0][1] + q[1][1]) / 2];
  ctx.fillText(`▲ ${r.end_ident}`, mid[0], mid[1] + 34);
  ctx.fillStyle = "#e6edf6"; ctx.font = "600 20px Inter, system-ui"; ctx.fillText("N ↑", W - 30, 30);
}

function renderDetail() {
  const box = $("rdbDetail"); box.innerHTML = "";
  if (selected < 0) { box.append(el("div", { class: "empty" }, "Select a runway")); return; }
  const r = (detail && detail.row) || rows[selected];
  box.append(el("h3", {}, `${r.icao} ${r.end_ident}`), el("div", { class: "muted" }, `${r.airport} · ${r.municipality || ""}`));
  const kv = [
    ["Country", `${r.country_name} · ${r.region_name || ""}`], ["Type", `${TYPE_LABEL[r.airport_type] || r.airport_type}${r.scheduled ? " · scheduled" : ""}`],
    ["Runway", `${r.end_ident} / ${r.opposite_ident || "–"}`], ["Length × width", `${fmt(r.length_m)} × ${fmt(r.width_m)} m`],
    ["Surface", `${r.surface || "–"} (${r.surface_cat})`], ["Lights", r.lighted ? "yes" : "no"],
    ["Displaced thr.", r.displaced_m ? `${fmt(r.displaced_m)} m` : "–"], ["True heading", r.heading_true == null ? "–" : `${fmt(r.heading_true, 2)}°`],
    ["Threshold elev.", r.thr_elev_m == null ? "–" : `${fmt(r.thr_elev_m, 1)} m MSL`],
    ["Corner heights", detail ? (detail.geoid_m != null
      ? `ellipsoid = MSL + ${fmt(detail.geoid_m, 1)} m geoid` : "MSL (geoid not available: refine on the 3D map)") : "–"],
    ["Threshold", r.thr_lat == null ? "no coordinates" : `${fmt(r.thr_lat, 6)}, ${fmt(r.thr_lon, 6)}`],
  ];
  box.append(el("div", { class: "kv" }, ...kv.flatMap(([k, v]) => [el("span", {}, k), el("span", {}, v)])));
  const cv = el("canvas", { class: "rdb-schematic" });
  box.append(cv);
  const disp = el("label", { class: "check" }, el("input", { type: "checkbox", id: "rdbDisplaced", checked: true }), "Threshold at the displaced threshold");
  disp.querySelector("input").onchange = () => select(selected);
  if (r.displaced_m) box.append(disp);
  const osmBox = el("div", { class: "rdb-osm" });
  const osmBtn = el("button", { class: "btn small", onclick: () => checkOsm(osmBox) }, "Check OpenStreetMap");
  box.append(el("div", { class: "row gap-s mt-s" }, osmBtn), osmBox);
  const use = el("button", { class: "btn primary wide mt-s", onclick: useRunway, disabled: !(detail && detail.corners) }, "Use this runway");
  box.append(use);
  if (!r.has_coords) box.append(el("div", { class: "notice warn" }, "OurAirports has no threshold coordinates for this runway: mark the corners on the 3D map instead."));
  if (detail) requestAnimationFrame(() => drawSchematic(cv, detail));
  if (osm) renderOsm(osmBox);
}

async function checkOsm(box) {
  const r = rows[selected];
  box.innerHTML = '<div class="muted small">Querying OpenStreetMap… (cached after the first time)</div>';
  try {
    const d = await api(`runways/${r.id}/osm?displaced=${$("rdbDisplaced") && !$("rdbDisplaced").checked ? 0 : 1}`);
    osm = d.osm; if (osm && osm.ok) detail = d; else osm = osm || { ok: false, reason: "No answer" };
  } catch (e) { osm = { ok: false, reason: e.message }; }
  renderDetail();
}

function renderOsm(box) {
  box.innerHTML = "";
  if (!osm.ok) { box.append(el("div", { class: "notice warn" }, osm.reason)); return; }
  const badge = (ok, t) => el("span", { class: "badge " + (ok ? "ok" : "") }, (ok ? "✓ " : "– ") + t);
  box.append(
    el("div", { class: "notice ok" }, `Found in OSM (${osm.ref || "runway"}): ${osm.width_m} m wide, ` +
       `${Math.abs(osm.lateral_offset_m)} m ${osm.lateral_offset_m < 0 ? "left" : "right"} and ${osm.heading_diff_deg}° from OurAirports. Using the OSM centreline.`),
    el("div", { class: "badges" }, badge(osm.runway_lights_mapped, "runway lights"), badge(osm.approach_lights_mapped, "approach lights"),
       badge(osm.papi_mapped, "PAPI")),
    el("div", { class: "muted small mt-s" }, osm.runway_lights_mapped
      ? "Its lights are mapped: “Airport lights = OpenStreetMap” will show the real ones."
      : "Its lights are not mapped: OpenStreetMap mode will generate them from the geometry."));
}

async function useRunway() {
  if (!detail || !detail.corners || !state.config) return;
  const r = detail.row, c = detail.corners.map(p => [...p]);
  const thr = [(c[0][0] + c[1][0]) / 2, (c[0][1] + c[1][1]) / 2];
  patchConfig({ runway: {
    name: `${r.icao}_${r.end_ident}`.replace(/[^A-Za-z0-9_-]/g, ""), corners_llh: c,
    thr_lat: +thr[0].toFixed(8), thr_lon: +thr[1].toFixed(8), thr_alt_m: c[0][2],
    heading_true_deg: +(osm && osm.ok ? osm.heading_true : r.heading_true).toFixed(3),
    length_m: +(osm && osm.ok ? osm.length_m : r.length_m - (r.displaced_m || 0)).toFixed(1),
    width_m: +(osm && osm.ok ? osm.width_m : r.width_m).toFixed(1),
  } });
  $("czGoto").value = `${thr[0].toFixed(5)}, ${thr[1].toFixed(5)}`;
  close();
  toast(`Runway ${r.icao} ${r.end_ident} set from ${detail.source}`, "ok");
  if (cesiumReady()) await refineCornerHeights(true);
  else toast(detail.geoid_m != null
    ? `Heights converted to ellipsoid (MSL + ${detail.geoid_m.toFixed(1)} m geoid). Load the 3D map to refine them on the 3D ground.`
    : "Heights are MSL from OurAirports: load the 3D map and press “Refine heights from the 3D map”.", detail.geoid_m != null ? "" : "warn", 9000);
}

// Corner heights → ellipsoid heights of the loaded 3D source (labels and render must use the same ground)
export async function refineCornerHeights(fly = false) {
  const c = state.config && state.config.runway.corners_llh;
  if (!c) { toast("Set the runway corners first.", "warn"); return; }
  if (!cesiumReady()) { toast("Load the 3D map (Runway → 3D map) first.", "warn"); return; }
  if (fly) setTimeout(() => flyToRunway(false), 300);
  toast("Sampling the runway heights from the 3D map…", "", 4000);
  const h = await sampleHeights(c);
  if (!h || h.some(v => v == null)) { toast("Could not read the ground height there; zoom in on the runway and try again.", "warn", 7000); return; }
  setConfig("runway.corners_llh", c.map((p, i) => [p[0], p[1], +h[i].toFixed(3)]));
  toast(`Corner heights from the 3D map: ${h.map(v => v.toFixed(1)).join(" / ")} m`, "ok", 6000);
}

export function openRunwayFinder() {
  $("rdbModal").classList.remove("hidden");
  $("rdbQ").focus();
  refreshStatus().then((st) => { if (st.built) { loadCountries(); if (!rows.length) search(); } });
}
function close() { $("rdbModal").classList.add("hidden"); }

export function initRunwayFinder(opts) {
  follow = opts.followJob;
  const tbox = $("rdbTypes"), sbox = $("rdbSurfaces");
  TYPES.forEach(([v, t]) => tbox.append(el("label", { class: "check" }, el("input", { type: "checkbox", name: "rdbType", value: v, checked: v !== "heliport" && v !== "seaplane_base" && v !== "small_airport" }), t)));
  SURFACES.forEach(([v, t]) => sbox.append(el("label", { class: "check" }, el("input", { type: "checkbox", name: "rdbSurface", value: v, checked: v === "paved" }), t)));
  $("rdbModal").addEventListener("input", (e) => { if (e.target.closest(".rdb-filters")) schedule(); });
  $("rdbCountry").addEventListener("change", () => { loadRegions(); schedule(); });
  $("rdbClose").onclick = close;
  $("rdbModal").addEventListener("mousedown", (e) => { if (e.target.id === "rdbModal") close(); });
  $("rdbPrev").onclick = () => { offset = Math.max(0, offset - PAGE); search(); };
  $("rdbNext").onclick = () => { offset += PAGE; search(); };
  $("rdbUpdate").onclick = async () => {
    const fin = await follow(() => api("runways/update", { method: "POST" }), "runway database update");
    if (fin && fin.status === "done") { await refreshStatus(); $("rdbCountry").innerHTML = '<option value="">All countries</option>'; loadCountries(); search(); }
  };
  document.addEventListener("keydown", (e) => {
    if ($("rdbModal").classList.contains("hidden")) return;
    if (e.key === "Escape") close();
    else if (e.key === "ArrowDown" && selected < rows.length - 1) { e.preventDefault(); select(selected + 1); }
    else if (e.key === "ArrowUp" && selected > 0) { e.preventDefault(); select(selected - 1); }
    else if (e.key === "Enter" && !e.target.closest("input[type=number]")) { e.preventDefault(); useRunway(); }
  });
}

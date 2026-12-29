// CesiumJS: 3D source, corner marking (runway step) and pose check / batch render (render step).
// Ported from cesium_render.html; tokens are kept only in this browser's localStorage.
import { $, el, state, on, emit, setConfig, api, toast, runUrl, setRangeFill, refreshStatus } from "./core.js";

const CESIUM_VER = "1.124.0";
const CDN = `https://cdn.jsdelivr.net/npm/cesium@${CESIUM_VER}/Build/Cesium/`;
const CORNER_NAMES = ["threshold-left", "threshold-right", "far-right", "far-left"];

let Cesium = null, viewer = null, tileset = null;
let tilesPending = 0, allLoadedSeq = 0, tileFailures = 0, memWarned = false;
let mode = "pick";            // "pick" | "pose"
let poses = null, labels = null, posesRun = null;
let picking = false, picked = [], pickHandler = null, cornerEntities = [];
let stopFlag = false, rendering = false, posedAt = null;

const store = (k, v) => { try { localStorage.setItem("studio." + k, v); } catch (e) {} };
const recall = (k) => { try { return localStorage.getItem("studio." + k); } catch (e) { return null; } };
const status = (t) => { $("czStatus").textContent = t || ""; };
const rlog = (m) => { const l = $("rLog"); l.textContent += m + "\n"; l.scrollTop = l.scrollHeight; };

let cssReady = null;
function loadCesiumCss() {
  // the viewer must be created with Cesium's CSS applied, or its canvas gets the wrong size
  if (!cssReady) cssReady = new Promise((resolve) => {
    const l = el("link", { rel: "stylesheet", href: CDN + "Widgets/widgets.css" });
    l.onload = () => resolve(); l.onerror = () => resolve();
    document.head.append(l);
  });
  return cssReady;
}
async function loadCesiumLib() {
  await loadCesiumCss();
  if (window.Cesium) return window.Cesium;
  return new Promise((resolve, reject) => {
    window.CESIUM_BASE_URL = CDN;
    const s = el("script", { src: CDN + "Cesium.js" });
    s.onload = () => resolve(window.Cesium);
    s.onerror = () => reject(new Error("Could not download CesiumJS from cdn.jsdelivr.net (connection, proxy or ad blocker?)"));
    document.head.append(s);
  });
}

// ---------- GPU tile cache: sized from the GPU detected by studio.py ----------
const MB = 1024 ** 2, FALLBACK_CACHE_MB = 1536;
let gpu = null, defaultCacheMb = FALLBACK_CACHE_MB, maxCacheMb = 16384;

function browserRenderer() {
  try {
    const gl = document.createElement("canvas").getContext("webgl");
    const ext = gl && gl.getExtension("WEBGL_debug_renderer_info");
    return ext ? String(gl.getParameter(ext.UNMASKED_RENDERER_WEBGL)) : "";
  } catch (e) { return ""; }
}

// GPU name in the browser's renderer string, e.g. "ANGLE (NVIDIA, NVIDIA GeForce RTX 3060 (0x...) Direct3D11 ...)"
function matchGpu(gpus, renderer) {
  const norm = (t) => t.toLowerCase().replace(/\(r\)|\(tm\)|graphics|series|nvidia|amd|intel|radeon|geforce/g, " ").replace(/[^a-z0-9]+/g, " ").trim();
  const r = " " + norm(renderer) + " ";
  let best = null, score = 0;
  for (const g of gpus) {
    const toks = norm(g.name).split(" ").filter(t => t.length > 1);
    const hit = toks.filter(t => r.includes(" " + t + " ")).length;
    if (toks.length && hit / toks.length > score) { score = hit / toks.length; best = g; }
  }
  return score >= 0.5 ? best : null;
}

async function initGpu() {
  let gpus = [];
  try { gpus = (await api("gpu")).gpus || []; } catch (e) {}
  const renderer = browserRenderer();
  gpu = matchGpu(gpus, renderer) || gpus[0] || null;      // gpus come sorted by memory, largest first
  if (gpu && gpu.vram_mb >= 3072) {
    defaultCacheMb = Math.round(gpu.vram_mb / 2 / 256) * 256;   // at least half of the GPU memory
    maxCacheMb = Math.floor(gpu.vram_mb * 0.9 / 256) * 256;
  }
  const inp = $("czCache");
  inp.max = maxCacheMb;
  inp.value = Math.min(maxCacheMb, +recall("cacheMb") || defaultCacheMb);
  $("czCacheLbl").title = gpu
    ? `${gpu.name} · ${(gpu.vram_mb / 1024).toFixed(gpu.vram_mb % 1024 ? 1 : 0)} GB → default ${defaultCacheMb} MB (half), up to ${maxCacheMb} MB`
    : `GPU memory not detected → default ${FALLBACK_CACHE_MB} MB` + (renderer ? ` (${renderer})` : "");
}

const cacheMb = () => Math.max(512, Math.min(maxCacheMb, +$("czCache").value || defaultCacheMb));
function applyCache() {
  memWarned = false;
  if (!tileset) return;
  tileset.cacheBytes = cacheMb() * MB;
  tileset.maximumCacheOverflowBytes = Math.round(cacheMb() * 0.25) * MB;
}

const tsOpts = (sse) => ({
  showCreditsOnScreen: true, maximumScreenSpaceError: sse,
  // the cache must fit in GPU memory, otherwise tiles are evicted and requested again in a loop
  cacheBytes: cacheMb() * MB, maximumCacheOverflowBytes: Math.round(cacheMb() * 0.25) * MB,
  dynamicScreenSpaceError: true, foveatedScreenSpaceError: false,
});

export async function initViewer() {
  const src = $("czSource").value, key = $("czKey").value.trim();
  store("src", src); store("key_" + src, key);
  store("sse", $("czSse").value);
  if (!key) { toast("Paste a Cesium ion token or Google API key first.", "warn"); $("czKey").focus(); return; }
  try { Cesium = await loadCesiumLib(); } catch (e) { toast(e.message, "err", 6000); return; }
  if (viewer) { stopPicking(); viewer.destroy(); viewer = null; tileset = null; cornerEntities = []; lightsPrim = null; lightsFor = null; nightShader = null;
    envPrim = null; envFor = null; envCredits = []; lightmapHooked = false; }
  const opts = {
    baseLayerPicker: false, geocoder: false, homeButton: false, sceneModePicker: false,
    navigationHelpButton: false, animation: false, timeline: false, fullscreenButton: false,
    infoBox: false, selectionIndicator: false,
    contextOptions: { webgl: { preserveDrawingBuffer: true } },
  };
  if (src.startsWith("ion")) Cesium.Ion.defaultAccessToken = key;
  status("Loading 3D source…");
  try {
    if (src === "ion-terrain") {
      opts.terrain = Cesium.Terrain.fromWorldTerrain();
      viewer = new Cesium.Viewer("czCesium", opts);
      viewer.scene.globe.depthTestAgainstTerrain = true;
      viewer.scene.globe.maximumScreenSpaceError = Number($("czSse").value);
      viewer.scene.globe.enableLighting = true;
    } else {
      opts.baseLayer = false; opts.globe = false;
      viewer = new Cesium.Viewer("czCesium", opts);
      const sse = Number($("czSse").value);
      tileset = src === "google"
        ? await Cesium.Cesium3DTileset.fromUrl("https://tile.googleapis.com/v1/3dtiles/root.json?key=" + encodeURIComponent(key), tsOpts(sse))
        : await Cesium.Cesium3DTileset.fromIonAssetId(2275207, tsOpts(sse));
      viewer.scene.primitives.add(tileset);
      tilesPending = 0; allLoadedSeq = 0; tileFailures = 0; memWarned = false;
      tileset.loadProgress.addEventListener((p, q) => { tilesPending = p + q; });
      tileset.allTilesLoaded.addEventListener(() => { allLoadedSeq++; });
      tileset.tileFailed.addEventListener((err) => {
        tileFailures++;
        if (tileFailures <= 5) rlog(`Tile request failed: ${err.message || err}`);
        if (tileFailures === 5) toast("Several tile requests failed: check the token, the asset access and the quota.", "err", 6000);
      });
      viewer.scene.skyAtmosphere.show = true;
    }
  } catch (e) {
    status(""); toast("Error loading the source: " + e, "err", 7000); return;
  }
  viewer.clock.shouldAnimate = false;
  window.studioViewer = viewer;   // handy from the browser console when debugging a render
  viewer.canvas.addEventListener("webglcontextlost", () => {
    rlog(`ERROR: the GPU ran out of memory (WebGL context lost). Lower "GPU cache" (now ${cacheMb()} MB) and press Load.`);
    toast(`GPU ran out of memory: lower "GPU cache" and press Load.`, "err", 10000);
  });
  if (viewer.scene.skyBox) viewer.scene.skyBox.show = false;
  if (viewer.scene.sun) viewer.scene.sun.show = false;
  viewer.scene.backgroundColor = Cesium.Color.fromCssColorString("#a9c8e8");
  viewer.camera.frustum.near = 0.5;
  viewer.camera.percentageChanged = 0.001;
  const moved = () => { if (posedAt && Cesium.Cartesian3.distance(posedAt, viewer.camera.positionWC) > 0.05) clearOverlay(); };
  viewer.scene.postRender.addEventListener(moved);
  viewer.camera.changed.addEventListener(moved);
  $("czHint").classList.add("hidden");
  status("");
  ["czGotoBtn", "czPick", "czFlyRwy"].forEach(id => $(id).disabled = false);
  showCorners();
  await applyMode();
  if (mode === "pick") { flyToRunway(true); checkRunwayHeights(); }
}

// ---------- layout per mode ----------
export async function setMode(m) {
  mode = m;
  $("cesiumStage").classList.toggle("pose-mode", m === "pose");
  if (m === "pose") { stopPicking(); await loadPoses(); }
  await applyMode();
}

async function applyMode() {
  const sc = $("czScale");
  if (mode === "pick" || !poses) {
    sc.style.width = "100%"; sc.style.height = "100%"; sc.style.transform = "";
    applyScene(null);   // always daylight while marking corners
    if (viewer) {
      viewer.resolutionScale = 1.0; viewer.resize();
      viewer.scene.screenSpaceCameraController.enableInputs = true;
      viewer.camera.frustum.fov = Cesium.Math.toRadians(60);
    }
    clearOverlay();
    return;
  }
  sc.style.width = poses.width + "px"; sc.style.height = poses.height + "px";
  fitScale();
  if (!viewer) return;
  viewer.camera.frustum.fov = Cesium.Math.toRadians(poses.hfov_deg);   // width > height: horizontal FOV
  viewer.resolutionScale = 1.0; viewer.resize();
  if (viewer.canvas.width !== poses.width || viewer.canvas.height !== poses.height) {
    viewer.resolutionScale = poses.width / viewer.canvas.width; viewer.resize();
  }
  const ov = $("czOverlay");
  ov.width = viewer.canvas.width; ov.height = viewer.canvas.height;
  ov.style.width = poses.width + "px"; ov.style.height = poses.height + "px";
  if (viewer.canvas.clientWidth && (viewer.canvas.width !== poses.width || viewer.canvas.height !== poses.height))
    rlog(`WARNING: buffer ${viewer.canvas.width}x${viewer.canvas.height} does not match ${poses.width}x${poses.height}; labels will not line up. Set the browser zoom to 100%.`);
  viewer.scene.screenSpaceCameraController.enableInputs = false;
  applyScene(poses.scene || null);
  checkRunwayHeights();
  $("btnRender").disabled = rendering; $("rSlider").disabled = false;
  showFrame(+$("rSlider").value);
}

function fitScale() {
  if (mode !== "pose" || !poses) return;
  const v = $("czView"), k = Math.min(1, (v.clientWidth - 2) / poses.width, (v.clientHeight - 2) / poses.height);
  $("czScale").style.transform = `scale(${k})`;
}
new ResizeObserver(() => fitScale()).observe(document.body);

// ---------- run data ----------
let posesMtime = null;   // plan_mtime of the loaded cesium_poses.json
const CONDITION = { day: "Day", golden: "Golden hour", twilight: "Twilight", dusk: "Dusk", night: "Night" };
const sceneText = (sc) => sc ? `${CONDITION[sc.light_condition] || sc.light_condition} (sun ${sc.sun_elevation_deg.toFixed(1)}°), lights ${sc.lights_on ? "on" : "off"}` : "";

export async function loadPoses(force = false) {
  if (!state.run) return;
  const mtime = state.status && state.status.name === state.run ? state.status.plan_mtime : null;
  if (!force && posesRun === state.run && poses && mtime === posesMtime) return;
  poses = null; labels = null; posesRun = state.run; posesMtime = mtime;
  const v = "?v=" + (mtime || Date.now());
  try {
    const r = await fetch(runUrl("cesium_poses.json") + v);
    if (r.ok) poses = await r.json();
  } catch (e) {}
  try {
    const r = await fetch(runUrl("labels_plan.csv") + v);
    if (r.ok) {
      const lines = (await r.text()).trim().split(/\r?\n/), head = lines[0].split(",");
      labels = lines.slice(1).map(l => { const v = l.split(","); const o = {}; head.forEach((h, i) => o[h] = v[i]); return o; });
    }
  } catch (e) {}
  $("renderNeedPlan").classList.toggle("hidden", !!poses);
  if (poses) {
    const n = poses.frames.length;
    $("rSlider").max = n - 1; $("rTo").max = n - 1; $("rFrom").max = n - 1;
    if (+$("rTo").value === 0 || +$("rTo").value > n - 1) $("rTo").value = n - 1;
    if (+$("rSlider").value > n - 1) $("rSlider").value = 0;
    setRangeFill($("rSlider"));
    $("renderPoseInfo").textContent = `${n} frames · ${poses.width}×${poses.height} · HFOV ${poses.hfov_deg}°` +
      (poses.scene ? ` · ${sceneText(poses.scene)}` : "");
    $("rFrameLabel").textContent = `${+$("rSlider").value} / ${n - 1}` + labelText(+$("rSlider").value);
  } else {
    $("renderPoseInfo").textContent = "";
    $("rSlider").disabled = true; $("btnRender").disabled = true;
  }
  updateRenderStats();
}
// reload when the plan file changed (a re-plan keeps the frame count when only time, lights, camera… change)
async function reloadIfReplanned() {
  if (mode !== "pose" || rendering || !state.status || state.status.name !== state.run) return;
  if (poses && state.status.plan_mtime === posesMtime) return;
  const had = !!poses;
  await loadPoses(true);
  if (state.step === "render") await applyMode();     // otherwise applied when the Render step is shown
  if (had && poses) rlog(`Plan updated: reloaded poses (${sceneText(poses.scene) || "no scene"}).`);
}
on("status", reloadIfReplanned);

// ---------- time of day: scenery darkening, sky, stars, bloom and airport lights ----------
let nightShader = null, lightsPrim = null, lightsFor = null, papiPts = [], sceneT0 = null, curScene = null;
let envPrim = null, envFor = null, envCredits = [], lightmapEnuFromWorld = null, lightmapHooked = false;
const LIGHT_CSS = { white: "#fff4d6", yellow: "#ffcd50", green: "#3cff8c", red: "#ff3228", papi_white: "#fffaeb", papi_red: "#ff281e" };
const LIGHT_PX = { threshold: 7, end: 7, papi: 8 };   // the rest: 5 px

// Night look for the photorealistic tiles: exposure/tint/saturation from the palette and, when the plan
// has a light map (env_lightmap.jpg in the threshold ENU plane), light pools added on streets and aprons.
function makeNightShader(env) {
  const uniforms = {
    u_exposure: { type: Cesium.UniformType.FLOAT, value: 1.0 },
    u_saturation: { type: Cesium.UniformType.FLOAT, value: 1.0 },
    u_tint: { type: Cesium.UniformType.VEC3, value: new Cesium.Cartesian3(1, 1, 1) },
    u_lightGain: { type: Cesium.UniformType.FLOAT, value: 0.0 },
    u_enuFromEye: { type: Cesium.UniformType.MAT4, value: Cesium.Matrix4.IDENTITY.clone() },
    u_extent: { type: Cesium.UniformType.VEC4, value: new Cesium.Cartesian4(-1, 1, -1, 1) },
  };
  const lm = env && env.lightmap;
  if (lm) {
    uniforms.u_lightmap = { type: Cesium.UniformType.SAMPLER_2D,
      value: new Cesium.TextureUniform({ url: runUrl(lm) + "?v=" + (posesMtime || 0), repeat: false }) };
    uniforms.u_extent.value = new Cesium.Cartesian4(...env.extent_m);
  }
  return new Cesium.CustomShader({
    lightingModel: Cesium.LightingModel.UNLIT,     // photorealistic tiles carry baked daylight
    uniforms,
    fragmentShaderText: `
      void fragmentMain(FragmentInput fsInput, inout czm_modelMaterial material) {
        vec3 c = material.diffuse;
        float l = dot(c, vec3(0.2126, 0.7152, 0.0722));
        vec3 outc = mix(vec3(l), c, u_saturation) * u_tint * u_exposure;
        ${lm ? `
        if (u_lightGain > 0.0) {
          // eye coordinates keep full precision near the camera
          vec3 enu = (u_enuFromEye * vec4(fsInput.attributes.positionEC, 1.0)).xyz;
          vec2 uv = vec2((enu.x - u_extent.x) / (u_extent.y - u_extent.x), (enu.y - u_extent.z) / (u_extent.w - u_extent.z));
          if (uv.x > 0.0 && uv.x < 1.0 && uv.y > 0.0 && uv.y < 1.0) {
            vec3 light = texture(u_lightmap, uv).rgb;   // Cesium flips images on load: row 0 (north) is at v = 1
            outc += c * pow(light, vec3(2.2)) * u_lightGain;
          }
        }` : ""}
        material.diffuse = outc;
      }`,
  });
}

function updateLightmapMatrix() {
  if (!nightShader || !lightmapEnuFromWorld || !viewer) return;
  const m = Cesium.Matrix4.multiply(lightmapEnuFromWorld, viewer.camera.inverseViewMatrix, new Cesium.Matrix4());
  nightShader.setUniform("u_enuFromEye", m);
}

// scene = poses.scene (from approach_gen.py) or null for the plain daylight look used to mark corners
function applyScene(scene) {
  curScene = scene;
  if (!viewer) return;
  const pal = scene ? scene.palette : null, sc = viewer.scene;
  sceneT0 = scene ? Cesium.JulianDate.fromIso8601(scene.time_utc) : null;
  viewer.clock.currentTime = sceneT0 || Cesium.JulianDate.fromIso8601("2026-06-15T12:00:00Z");
  // scenery
  if (tileset) {
    if (pal && pal.exposure < 0.999) {
      const env = poses && poses.env && poses.env.lightmap ? poses.env : null;
      if (!nightShader || nightShader.__env !== env) { nightShader = makeNightShader(env); nightShader.__env = env; }
      lightmapEnuFromWorld = env ? Cesium.Matrix4.inverseTransformation(Cesium.Transforms.eastNorthUpToFixedFrame(
        Cesium.Cartesian3.fromDegrees(env.origin[1], env.origin[0], env.origin[2])), new Cesium.Matrix4()) : null;
      nightShader.setUniform("u_lightGain", env && scene.lights_on ? 1.6 * (scene.light_intensity || 1) : 0.0);
      if (!lightmapHooked) { sc.preRender.addEventListener(updateLightmapMatrix); lightmapHooked = true; }
      nightShader.setUniform("u_exposure", pal.exposure);
      nightShader.setUniform("u_saturation", pal.saturation);
      nightShader.setUniform("u_tint", new Cesium.Cartesian3(...pal.tint));
      tileset.customShader = nightShader;
    } else tileset.customShader = undefined;
  }
  if (sc.globe && sc.globe.show) {
    sc.globe.enableLighting = false;                // the palette sets the brightness, like for the tiles
    const layer = viewer.imageryLayers.length ? viewer.imageryLayers.get(0) : null;
    if (layer) { layer.brightness = pal ? pal.exposure : 1; layer.saturation = pal ? pal.saturation : 1; }
  }
  // sky: atmosphere follows the sun, stars at night, background from the palette
  if (sc.atmosphere && Cesium.DynamicAtmosphereLightingType)
    sc.atmosphere.dynamicLighting = pal ? Cesium.DynamicAtmosphereLightingType.SUNLIGHT : Cesium.DynamicAtmosphereLightingType.NONE;
  if (sc.skyAtmosphere) sc.skyAtmosphere.brightnessShift = pal ? Math.min(0, pal.exposure - 1) * 0.6 : 0;
  if (sc.skyBox) sc.skyBox.show = !!(pal && pal.stars);
  sc.backgroundColor = Cesium.Color.fromBytes(...(pal ? pal.sky_top : [169, 200, 232]), 255);
  if (sc.moon) sc.moon.show = !!(pal && pal.stars);
  // bloom makes the lights glow at night
  const bloom = sc.postProcessStages.bloom;
  bloom.enabled = !!(pal && pal.bloom && scene.lights_on);
  if (bloom.enabled) Object.assign(bloom.uniforms, { glowOnly: false, contrast: 128, brightness: -0.35, delta: 1.0, sigma: 2.2, stepSize: 1.0 });
  // airport lights and environment lights
  buildLights();
  if (lightsPrim) lightsPrim.show = !!(scene && scene.lights_on);
  buildEnv();
  if (envPrim) envPrim.show = !!(scene && scene.lights_on);
  sc.requestRender();
}

function buildLights() {
  if (!viewer || !poses || !poses.lights || lightsFor === poses) return;
  if (lightsPrim) viewer.scene.primitives.remove(lightsPrim);
  lightsPrim = viewer.scene.primitives.add(new Cesium.PointPrimitiveCollection());
  lightsFor = poses; papiPts = [];
  const k = (poses.scene && poses.scene.light_intensity) || 1;
  const approach = [];
  for (const L of poses.lights) {
    const pt = lightsPrim.add({
      position: new Cesium.Cartesian3(...L.pos), color: Cesium.Color.fromCssColorString(LIGHT_CSS[L.color] || "#fff"),
      pixelSize: (LIGHT_PX[L.kind] || 5) * k, scaleByDistance: new Cesium.NearFarScalar(40, 1.6, 6000, 0.3),
    });
    if (L.kind === "papi") papiPts.push({ pt, L });
    if (L.kind === "approach") approach.push(pt);
  }
  clampApproachLights(approach);
}

// ---------- environment lights (env_lights.bin: OSM streets/airport, NASA city lights) ----------
async function buildEnv() {
  if (!viewer || !poses || envFor === poses) return;
  envFor = poses;
  if (envPrim) { viewer.scene.primitives.remove(envPrim); envPrim = null; }
  envCredits.forEach(c => viewer.creditDisplay.removeStaticCredit(c)); envCredits = [];
  const env = poses.env;
  if (!env || !env.points) return;
  let buf;
  try { buf = await (await fetch(runUrl(env.points) + "?v=" + (posesMtime || 0))).arrayBuffer(); }
  catch (e) { rlog("Could not load the environment lights: " + e); return; }
  if (envFor !== poses || !viewer) return;
  const n = Math.floor(buf.byteLength / 16), dv = new DataView(buf);
  const [lat0, lon0, h0] = env.origin, k = (poses.scene && poses.scene.light_intensity) || 1;
  const rec = (i) => ({ dlat: dv.getFloat32(i * 16, true), dlon: dv.getFloat32(i * 16 + 4, true), h: dv.getFloat32(i * 16 + 8, true),
                        r: dv.getUint8(i * 16 + 12), g: dv.getUint8(i * 16 + 13), b: dv.getUint8(i * 16 + 14), s: dv.getUint8(i * 16 + 15) / 40 });
  const prim = new Cesium.PointPrimitiveCollection();
  const recs = new Array(n);
  for (let i = 0; i < n; i++) {
    const q = recs[i] = rec(i);
    prim.add({ position: Cesium.Cartesian3.fromDegrees(lon0 + q.dlon, lat0 + q.dlat, h0 + q.h),
               color: Cesium.Color.fromBytes(q.r, q.g, q.b, 255), pixelSize: Math.max(1.5, 3.2 * q.s * k),
               scaleByDistance: new Cesium.NearFarScalar(150, 1.5, 15000, 0.45) });
  }
  envPrim = viewer.scene.primitives.add(prim);
  envPrim.show = !!(curScene && curScene.lights_on);
  for (const t of env.credits || []) { const c = new Cesium.Credit(t, true); viewer.creditDisplay.addStaticCredit(c); envCredits.push(c); }
  rlog(`Environment lights: ${n} points (${(env.credits || []).join("; ")})` + (env.lightmap ? ", lit ground" : ""));
  placeEnvOnGround(prim, recs, env);
}

// The points carry their height above the ground: sample the ground on a coarse grid and interpolate.
async function placeEnvOnGround(prim, recs, env) {
  const [lat0, lon0, h0] = env.origin;
  let a = Infinity, b = -Infinity, c = Infinity, d = -Infinity;
  for (const q of recs) { a = Math.min(a, q.dlat); b = Math.max(b, q.dlat); c = Math.min(c, q.dlon); d = Math.max(d, q.dlon); }
  const N = 32, cartos = [];
  for (let i = 0; i < N; i++) for (let j = 0; j < N; j++)
    cartos.push(Cesium.Cartographic.fromDegrees(lon0 + c + (d - c) * j / (N - 1), lat0 + a + (b - a) * i / (N - 1)));
  let source = "";
  try {
    if (viewer.scene.globe && viewer.scene.globe.show && viewer.terrainProvider && viewer.terrainProvider.availability) {
      await Cesium.sampleTerrainMostDetailed(viewer.terrainProvider, cartos); source = "terrain";
    } else if (Cesium.Ion.defaultAccessToken && $("czSource").value.startsWith("ion")) {
      await Cesium.sampleTerrain(await Cesium.createWorldTerrainAsync(), 11, cartos); source = "Cesium World Terrain";
    }
  } catch (e) { source = ""; }
  if (!source || prim.isDestroyed()) {
    rlog("Environment lights placed at the threshold elevation (no terrain heights available for this source).");
    return;
  }
  const H = cartos.map(k => k.height || h0);
  const hAt = (dlat, dlon) => {
    const fi = (dlat - a) / ((b - a) || 1) * (N - 1), fj = (dlon - c) / ((d - c) || 1) * (N - 1);
    const i0 = Math.max(0, Math.min(N - 2, Math.floor(fi))), j0 = Math.max(0, Math.min(N - 2, Math.floor(fj)));
    const ti = Math.min(1, Math.max(0, fi - i0)), tj = Math.min(1, Math.max(0, fj - j0));
    const at = (i, j) => H[i * N + j];
    return (1 - ti) * ((1 - tj) * at(i0, j0) + tj * at(i0, j0 + 1)) + ti * ((1 - tj) * at(i0 + 1, j0) + tj * at(i0 + 1, j0 + 1));
  };
  for (let i = 0; i < recs.length; i++) {
    const q = recs[i];
    prim.get(i).position = Cesium.Cartesian3.fromDegrees(lon0 + q.dlon, lat0 + q.dlat, hAt(q.dlat, q.dlon) + q.h);
  }
  rlog(`Environment lights placed on the ground (${source}).`);
  viewer.scene.requestRender();
}

// approach lights are planned on the threshold plane: put them on the real ground/buildings
async function clampApproachLights(pts) {
  if (!pts.length) return;
  const pos = pts.map(p => p.position.clone());
  try {
    let out;
    if (tileset) out = await viewer.scene.clampToHeightMostDetailed(pos, [lightsPrim], 0.5);
    else if (viewer.terrainProvider) {
      const carto = pos.map(p => Cesium.Cartographic.fromCartesian(p));
      out = (await Cesium.sampleTerrainMostDetailed(viewer.terrainProvider, carto)).map(c => Cesium.Cartographic.toCartesian(c));
    }
    let n = 0;
    (out || []).forEach((p, i) => {
      if (!p) return;
      const c = Cesium.Cartographic.fromCartesian(p); c.height += 0.4;
      pts[i].position = Cesium.Cartographic.toCartesian(c); n++;
    });
    if (n) rlog(`Approach lights placed on the ground (${n}/${pts.length}).`);
  } catch (e) { rlog("Could not place the approach lights on the ground: " + (e.message || e)); }
}

// PAPI: each unit is white seen from above its angle, red below
function updatePapi(camPos) {
  for (const { pt, L } of papiPts) {
    const P = new Cesium.Cartesian3(...L.pos), up = new Cesium.Cartesian3(...L.up);
    const d = Cesium.Cartesian3.subtract(camPos, P, new Cesium.Cartesian3());
    const ang = Cesium.Math.toDegrees(Math.asin(Cesium.Cartesian3.dot(d, up) / Cesium.Cartesian3.magnitude(d)));
    pt.color = Cesium.Color.fromCssColorString(LIGHT_CSS[ang >= L.angle_deg ? "papi_white" : "papi_red"]);
  }
}

// ---------- overlay / poses ----------
function clearOverlay() { const ov = $("czOverlay"); ov.getContext("2d").clearRect(0, 0, ov.width, ov.height); posedAt = null; }

function setPose(f) {
  if (sceneT0) viewer.clock.currentTime = Cesium.JulianDate.addSeconds(sceneT0, f.t || 0, new Cesium.JulianDate());
  updatePapi(new Cesium.Cartesian3(...f.pos));
  viewer.camera.setView({
    destination: new Cesium.Cartesian3(...f.pos),
    orientation: { direction: new Cesium.Cartesian3(...f.dir), up: new Cesium.Cartesian3(...f.up) },
  });
}

function waitTiles(timeoutMs = 30000, stableFrames = 6) {
  return new Promise((resolve) => {
    const t0 = performance.now(), seq0 = allLoadedSeq; let stable = 0, lastSample = t0, lastPending = tilesPending, trend = "";
    const tick = () => {
      if (!viewer) return resolve(false);
      viewer.scene.requestRender();
      const now = performance.now();
      const tsOk = tileset ? (tileset.tilesLoaded || (allLoadedSeq > seq0 && tilesPending === 0)) : true;
      const ok = tsOk && (viewer.scene.globe && viewer.scene.globe.show ? viewer.scene.globe.tilesLoaded : true);
      stable = ok ? stable + 1 : 0;
      if (now - lastSample > 2000) {
        trend = tilesPending < lastPending ? " ↓" : tilesPending > lastPending ? " ↑" : " =";
        lastPending = tilesPending; lastSample = now;
      }
      if (tileset && !memWarned && tileset.memoryAdjustedScreenSpaceError > tileset.maximumScreenSpaceError + 0.01) {
        memWarned = true;
        const used = (tileset.totalMemoryUsageInBytes / MB).toFixed(0);
        rlog(`WARNING: tile cache full (${used} of ${cacheMb()} MB); Cesium is lowering detail. ` +
             (cacheMb() < maxCacheMb ? `Raise "GPU cache" (up to ${maxCacheMb} MB${gpu ? " on " + gpu.name : ""}).` : "Raise SSE if loading stalls."));
      }
      status(ok ? "" : `Loading tiles… ${tilesPending} pending${trend} (${((now - t0) / 1000).toFixed(0)} s)` + (tileFailures ? `, ${tileFailures} failed` : ""));
      if (stable >= stableFrames) return resolve(true);
      if (now - t0 > timeoutMs) {
        rlog(`Tile loading timed out after ${(timeoutMs / 1000).toFixed(0)} s with ${tilesPending} pending. Try a higher SSE value.`);
        return resolve(false);
      }
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  });
}

function drawOverlay(i) {
  const ov = $("czOverlay"), ctx = ov.getContext("2d");
  ctx.clearRect(0, 0, ov.width, ov.height);
  if (!$("rOverlay").checked) return;
  const L = labels && labels[i];
  ctx.lineWidth = 3;
  if (L && L.visible_poly) {
    const pts = L.visible_poly.split(";").map(p => p.trim().split(/\s+/).map(Number));
    ctx.strokeStyle = "#3ddc84"; ctx.fillStyle = "rgba(61,220,132,.15)"; ctx.beginPath();
    pts.forEach(([x, y], k) => (k === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y)));
    ctx.closePath(); ctx.fill(); ctx.stroke();
  }
  const toWin = Cesium.SceneTransforms.worldToWindowCoordinates || Cesium.SceneTransforms.wgs84ToWindowCoordinates;
  if (!poses || !toWin) return;
  const sx = ov.width / viewer.canvas.clientWidth;
  ctx.strokeStyle = "#ff4fa3"; ctx.lineWidth = 3;
  let maxd = 0;
  poses.runway_corners_ecef.forEach((c, k) => {
    if (!L || L["u" + (k + 1)] === "") return;
    const q = toWin(viewer.scene, new Cesium.Cartesian3(...c));
    if (q) maxd = Math.max(maxd, Math.hypot(q.x * sx - +L["u" + (k + 1)], q.y * sx - +L["v" + (k + 1)]));
  });
  if (maxd > 2) rlog(`WARNING frame ${i}: green and pink differ by ${maxd.toFixed(1)} px`);
  for (const c of poses.runway_corners_ecef) {
    const P = new Cesium.Cartesian3(...c);
    const rel = Cesium.Cartesian3.subtract(P, viewer.camera.positionWC, new Cesium.Cartesian3());
    if (Cesium.Cartesian3.dot(rel, viewer.camera.directionWC) <= 0.5) continue;
    const p = toWin(viewer.scene, P); if (!p) continue;
    const x = p.x * sx, y = p.y * sx;
    ctx.beginPath(); ctx.moveTo(x - 12, y); ctx.lineTo(x + 12, y); ctx.moveTo(x, y - 12); ctx.lineTo(x, y + 12); ctx.stroke();
  }
}

const labelText = (i) => { const L = labels && labels[i]; return L ? ` · ${L.phase} · d=${(+L.dist_to_thr_m).toFixed(0)} m` : ""; };
let showSeq = 0;
async function showFrame(i) {
  if (!poses) return;
  $("rFrameLabel").textContent = `${i} / ${poses.frames.length - 1}` + labelText(i);
  if (!viewer || mode !== "pose" || rendering) return;
  const seq = ++showSeq;
  setPose(poses.frames[i]);
  await waitTiles(Math.max(5, +$("rTimeout").value || 60) * 1000, 3);   // same limit as the batch render
  if (seq !== showSeq || rendering) return;
  drawOverlay(i);
  posedAt = Cesium.Cartesian3.clone(viewer.camera.positionWC);
}

// ---------- batch render ----------
function updateRenderStats(extra) {
  const total = poses ? poses.frames.length : 0;
  const saved = state.status?.frames?.cesium_frames || 0;
  const rows = [["Planned frames", total], ["Saved frames", saved]];
  if (tileset) rows.push(["Tile memory", `${(tileset.totalMemoryUsageInBytes / MB).toFixed(0)} / ${cacheMb()} MB`]);
  if (extra) rows.push(...extra);
  $("rStats").innerHTML = rows.map(([k, v]) => `<span>${k}</span><span>${v}</span>`).join("");
  if (!rendering) $("rBar").style.width = total ? `${(100 * saved / total).toFixed(1)}%` : "0";
}
on("status", () => { if (!rendering) updateRenderStats(); });

async function renderAll() {
  if (!viewer) { toast("Load the 3D source first.", "warn"); return; }
  if (!poses) { toast("Generate the plan first.", "warn"); return; }
  const n = poses.frames.length;
  const a = Math.max(0, +$("rFrom").value), b = Math.min(n - 1, +$("rTo").value), s = Math.max(1, +$("rStep").value);
  rendering = true; stopFlag = false;
  $("btnRender").disabled = true; $("btnRenderStop").disabled = false;
  clearOverlay();
  let existing = new Set();
  if ($("rSkip").checked) {
    try { existing = new Set(await api(`runs/${encodeURIComponent(state.run)}/frames?dir=cesium_frames`)); } catch (e) {}
  }
  const todo = [];
  for (let i = a; i <= b; i += s) if (!existing.has(poses.frames[i].file)) todo.push(i);
  rlog(`Rendering ${todo.length} frames (${a}–${b}, step ${s}; ${existing.size} already saved).`);
  const t0 = performance.now(); let done = 0, timeouts = 0;
  for (const i of todo) {
    if (stopFlag) break;
    const f = poses.frames[i];
    setPose(f);
    if (!(await waitTiles(+$("rTimeout").value * 1000, 6))) timeouts++;
    if (Cesium.Cartesian3.distance(viewer.camera.positionWC, new Cesium.Cartesian3(...f.pos)) > 0.01) {
      rlog(`WARNING frame ${i}: the camera had moved; repositioning.`); setPose(f);
    }
    viewer.render();
    const blob = await new Promise(r => viewer.canvas.toBlob(r, "image/png"));
    const res = await fetch(runUrl("save/" + f.file), { method: "POST", body: blob });
    if (!res.ok) { rlog("Error saving " + f.file); break; }
    done++;
    const sec = (performance.now() - t0) / 1000, per = sec / done, left = todo.length - done;
    $("rSlider").value = i; setRangeFill($("rSlider"));
    $("rFrameLabel").textContent = `${i} / ${n - 1}` + labelText(i);
    $("rBar").style.width = `${(100 * done / todo.length).toFixed(1)}%`;
    updateRenderStats([["This batch", `${done} / ${todo.length}`], ["Speed", `${per.toFixed(2)} s/frame`],
                       ["Time left", fmtDur(left * per)], ["Timeouts", timeouts]]);
    if (done % 25 === 0) rlog(`${done} frames (${per.toFixed(2)} s/frame), timeouts: ${timeouts}`);
  }
  rlog(`${stopFlag ? "Stopped" : "Done"}: ${done} frames saved, ${timeouts} with incomplete loading.`);
  toast(`Render ${stopFlag ? "stopped" : "finished"}: ${done} frames saved.`, stopFlag ? "warn" : "ok");
  status(""); rendering = false;
  $("btnRender").disabled = false; $("btnRenderStop").disabled = true;
  await refreshStatus();
}
const fmtDur = (s) => s < 90 ? `${s.toFixed(0)} s` : s < 5400 ? `${(s / 60).toFixed(0)} min` : `${(s / 3600).toFixed(1)} h`;

// ---------- corner marking ----------
function gotoLatLon() {
  const [lat, lon] = $("czGoto").value.split(",").map(Number);
  if (!Number.isFinite(lat) || !Number.isFinite(lon)) { toast("Type 'lat, lon' in decimal degrees.", "warn"); return; }
  store("goto", $("czGoto").value);
  viewer.camera.setView({ destination: Cesium.Cartesian3.fromDegrees(lon, lat, 1500),
                          orientation: { heading: 0, pitch: Cesium.Math.toRadians(-89.9), roll: 0 } });
}

export function flyToRunway(instant) {
  if (!viewer) return;
  const sim = state.sim; if (!sim) return gotoLatLon();
  const [lat, lon] = sim.runway.thr, L = sim.runway.length_m, hdg = sim.runway.heading_true_deg;
  // look at the runway from behind the threshold, slightly offset
  const center = Cesium.Cartesian3.fromDegrees(lon, lat, sim.runway.thr[2]);
  const enu = Cesium.Transforms.eastNorthUpToFixedFrame(center);
  const h = Cesium.Math.toRadians(hdg), mid = new Cesium.Cartesian3(Math.sin(h) * L / 2, Math.cos(h) * L / 2, 0);
  const target = Cesium.Matrix4.multiplyByPoint(enu, mid, new Cesium.Cartesian3());
  const range = Math.max(L * 1.3, 800);
  viewer.camera.flyToBoundingSphere(new Cesium.BoundingSphere(target, L / 2), {
    offset: new Cesium.HeadingPitchRange(h, Cesium.Math.toRadians(-50), range), duration: instant ? 0 : 1.5,
  });
}

// Corner markers are plain primitives (not entities) so they can be hidden synchronously while sampling heights
function showCorners() {
  if (!viewer) return;
  cornerEntities.forEach(pr => { if (!pr.isDestroyed()) viewer.scene.primitives.remove(pr); }); cornerEntities = [];
  const pts = picking ? picked : (state.config?.runway?.corners_llh || []);
  if (!pts || !pts.length) return;
  const yellow = Cesium.Color.fromCssColorString("#fbbf24");
  const cart = pts.map(p => Cesium.Cartesian3.fromDegrees(p[1], p[0], p[2]));
  const points = new Cesium.PointPrimitiveCollection(), labels = new Cesium.LabelCollection();
  cart.forEach((c, i) => {
    points.add({ position: c, pixelSize: 10, color: yellow, outlineColor: Cesium.Color.BLACK, outlineWidth: 1, disableDepthTestDistance: Infinity });
    labels.add({ position: c, text: `${i + 1}`, font: "600 14px sans-serif", pixelOffset: new Cesium.Cartesian2(12, -12),
                 fillColor: Cesium.Color.WHITE, outlineColor: Cesium.Color.BLACK, outlineWidth: 3,
                 style: Cesium.LabelStyle.FILL_AND_OUTLINE, disableDepthTestDistance: Infinity });
  });
  cornerEntities = [points, labels];
  if (cart.length >= 2) {
    const lines = new Cesium.PolylineCollection();
    lines.add({ positions: cart.length === 4 ? [...cart, cart[0]] : cart, width: 2,
                material: Cesium.Material.fromType("Color", { color: yellow.withAlpha(0.9) }) });
    cornerEntities.push(lines);
  }
  cornerEntities.forEach(pr => viewer.scene.primitives.add(pr));
}

function pickHint() {
  $("czPickHint").textContent = picking
    ? (picked.length < 4 ? `Click corner ${picked.length + 1}: ${CORNER_NAMES[picked.length]}` : "4 corners marked ✓")
    : "";
  $("czUndo").disabled = !picking || !picked.length;
}

function togglePick() {
  if (picking) return stopPicking();
  picking = true; picked = [];
  $("czPick").textContent = "Stop marking"; $("czPick").classList.add("on");
  showCorners(); pickHint();
  pickHandler = new Cesium.ScreenSpaceEventHandler(viewer.scene.canvas);
  pickHandler.setInputAction((ev) => {
    if (picked.length >= 4) { toast("4 corners already marked. Use Undo to fix one.", "warn"); return; }
    const p = viewer.scene.pickPosition(ev.position);
    if (!Cesium.defined(p)) { toast("Could not read the surface there; zoom in closer.", "warn"); return; }
    const c = Cesium.Cartographic.fromCartesian(p);
    picked.push([+Cesium.Math.toDegrees(c.latitude).toFixed(8), +Cesium.Math.toDegrees(c.longitude).toFixed(8), +c.height.toFixed(3)]);
    showCorners(); pickHint();
    if (picked.length === 4) {
      setConfig("runway.corners_llh", picked.map(p => [...p]));
      toast("Runway corners saved to the config.", "ok");
      stopPicking();
    }
  }, Cesium.ScreenSpaceEventType.LEFT_CLICK);
}

function stopPicking() {
  picking = false;
  if (pickHandler) { pickHandler.destroy(); pickHandler = null; }
  $("czPick").textContent = "Mark corners"; $("czPick").classList.remove("on");
  pickHint(); showCorners();
}

export function initCesium() {
  $("czSource").value = recall("src") || "ion-google";
  $("czKey").value = recall("key_" + $("czSource").value) || "";
  $("czSse").value = recall("sse") || 16;
  initGpu();
  $("czCache").addEventListener("change", () => { $("czCache").value = cacheMb(); store("cacheMb", cacheMb()); applyCache(); updateRenderStats(); });
  $("czCacheAuto").onclick = () => { $("czCache").value = defaultCacheMb; try { localStorage.removeItem("studio.cacheMb"); } catch (e) {} applyCache(); updateRenderStats(); };
    $("czGoto").value = recall("goto") || $("czGoto").value;
  $("czSource").addEventListener("change", () => { $("czKey").value = recall("key_" + $("czSource").value) || ""; });
  $("czLoad").onclick = initViewer;
  $("czGotoBtn").onclick = gotoLatLon;
  $("czFlyRwy").onclick = () => flyToRunway(false);
  $("czPick").onclick = togglePick;
  $("czUndo").onclick = () => { picked.pop(); showCorners(); pickHint(); };
  $("btnRender").onclick = renderAll;
  $("btnRenderStop").onclick = () => { stopFlag = true; };
  $("rSlider").addEventListener("input", (e) => { setRangeFill(e.target); showFrame(+e.target.value); });
  $("rOverlay").onchange = () => showFrame(+$("rSlider").value);
  on("config", () => { if (!picking) showCorners(); if (mode === "pick") scheduleHeightCheck(); });
  on("run", () => { poses = null; posesRun = null; if (mode === "pose") setMode("pose"); });
}

export const cesiumReady = () => !!viewer;

// ---------- runway heights vs the 3D ground ----------
// Labels and camera use the corner heights; if they are not on the 3D source's ground (e.g. MSL elevations
// typed by hand) the runway and the trajectory end up above/below the real ones. Checked automatically.
let heightCheckKey = "", heightTimer = 0;
function scheduleHeightCheck() { clearTimeout(heightTimer); heightTimer = setTimeout(checkRunwayHeights, 1200); }

async function checkRunwayHeights() {
  if (!viewer) return;
  let llh = null, box;
  if (mode === "pose" && poses) {
    box = $("rHeightCheck");
    llh = poses.runway_corners_ecef.map(c => {
      const k = Cesium.Cartographic.fromCartesian(new Cesium.Cartesian3(...c));
      return [Cesium.Math.toDegrees(k.latitude), Cesium.Math.toDegrees(k.longitude), k.height];
    });
  } else if (mode === "pick") {
    box = $("rwyHeightCheck");
    llh = state.config && state.config.runway.corners_llh;
  }
  if (!box) return;
  if (!llh) { box.innerHTML = ""; return; }
  const key = mode + JSON.stringify(llh) + (tileset ? "t" : "g");
  if (key === heightCheckKey) return;
  heightCheckKey = key;
  box.innerHTML = '<div class="muted small">Checking the runway heights against the 3D ground…</div>';
  const h = await sampleHeights(llh);
  if (key !== heightCheckKey) return;
  if (!h || h.some(v => v == null)) {
    box.innerHTML = '<div class="notice info">Could not read the 3D ground at the runway corners to check their heights (it is checked again when you come back to this step).</div>';
    heightCheckKey = "";
    return;
  }
  const d = h.map((v, i) => v - llh[i][2]), mean = d.reduce((a, b) => a + b, 0) / d.length, worst = Math.max(...d.map(Math.abs));
  box.innerHTML = "";
  if (worst <= 1.5) {
    box.append(el("div", { class: "muted small", style: "margin:6px 0" }, `✓ Runway heights match the 3D ground (±${worst.toFixed(1)} m).`));
    return;
  }
  const where = mean > 0 ? "below" : "above";
  const msg = `The runway is ${Math.abs(mean).toFixed(1)} m ${where} the 3D ground (corners off by up to ${worst.toFixed(1)} m): ` +
              "labels and camera will not match the real runway" + (mode === "pose" ? " and the trajectory may go into the ground." : ".");
  rlog("WARNING: " + msg);
  const fix = el("button", { class: "btn small primary" }, "Fix heights");
  const notice = el("div", { class: "notice warn" }, msg, el("div", { class: "row gap-s mt-s" }, fix));
  fix.onclick = () => {
    setConfig("runway.corners_llh", llh.map((p, i) => [+(+p[0]).toFixed(8), +(+p[1]).toFixed(8), +h[i].toFixed(3)]));
    toast("Corner heights taken from the 3D ground.", "ok");
    fix.remove();
    if (mode === "pose") {
      notice.querySelector(".row").append(el("button", { class: "btn small primary", onclick: () => emit("request-plan") }, "Regenerate plan"));
      notice.firstChild.textContent = "Heights fixed in the config. Regenerate the plan so the labels and poses use them.";
    } else {
      notice.className = "notice ok"; notice.firstChild.textContent = "Heights fixed from the 3D ground. Generate the plan again before rendering.";
    }
  };
  box.append(notice);
}

// Ellipsoid heights of [[lat, lon, h], ...] from the loaded 3D source (null if not possible)
export async function sampleHeights(llhs) {
  if (!viewer) return null;
  const cartos = llhs.map(p => Cesium.Cartographic.fromDegrees(p[1], p[0]));
  // only the 3D ground counts: hide our own markers and lights while sampling (they would be hit first)
  const hidden = [lightsPrim, envPrim, ...cornerEntities].filter(o => o && o.show);
  hidden.forEach(o => { o.show = false; });
  try {
    if (tileset) {
      const res = await viewer.scene.sampleHeightMostDetailed(cartos);
      return res.map(c => (c && Number.isFinite(c.height) ? c.height : null));
    }
    if (viewer.scene.globe && viewer.scene.globe.show && viewer.terrainProvider) {
      const res = await Cesium.sampleTerrainMostDetailed(viewer.terrainProvider, cartos);
      return res.map(c => (Number.isFinite(c.height) ? c.height : null));
    }
  } catch (e) { console.warn("height sampling failed", e); }
  finally { hidden.forEach(o => { o.show = true; }); }
  return null;
}

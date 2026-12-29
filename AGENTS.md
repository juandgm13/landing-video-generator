# AGENTS.md

Guidance for AI coding agents (and humans) working in this repository.

## Language rules
- **Everything in English**: commit messages, PR titles/descriptions, UI text in
  `cesium_render.html` and `studio/` (labels, buttons, hints, log/status messages), CLI output and
  `--help` text, code comments, docstrings, identifiers and documentation.
- Values written to output data (`labels_plan.csv`, `meta.json`, `cesium_poses.json`)
  are English too (e.g. phases `approach` / `flare` / `rollout`).
- Write commit messages in the imperative mood ("Add rollout speed option"), with a short
  summary line (≤ 72 chars) and an optional body explaining why.

## Project overview
Synthetic runway-approach / landing video generator with per-frame ground truth.
A Python planner computes the trajectory and labels; a CesiumJS page renders each frame
from exactly the planned camera pose, so the labels match the rendered images.

| File | Role |
|------|------|
| `runway_db.py` | Local runway database from OurAirports (public domain): `update` downloads the CSVs into `cache/ourairports/` and builds `cache/runways.sqlite` (table `runway_ends`, one row per landing direction); `search()`, `corners()`, `osm_check()`. Used by the studio's *Find runway…* window (`studio/js/runwaydb.js`, `/api/runways/*`). |
| `env_lights.py` | Night environment from free worldwide data: OpenStreetMap through Overpass (streets, airport geometry, individually mapped lights) and NASA Black Marble through GIBS. Downloads are cached in `cache/` (git-ignored). Builds the environment points and the ground light map. |
| `approach_gen.py` | CLI. Modes: `plan` (trajectory + labels + `cesium_poses.json`), `overlay`, `video`, and MSFS-only `read` / `capture` (SimConnect, Windows). Holds the default `CONFIG`. |
| `studio.py` | Approach Studio server (stdlib only): serves `studio/`, a JSON API (`/api/defaults`, `/api/simulate`, `/api/frame`, `/api/sun_presets`, `/api/gpu` (GPU name and memory, sizes the tile cache), `/api/runs`, `/api/configs`, `/api/jobs` with SSE log), run files under `/runs/<run>/` (with HTTP Range) and saves POSTed frames. Jobs run `approach_gen.py` as a subprocess with the same CLI arguments. |
| `studio/` | Studio web UI: `index.html`, `studio.css` and ES modules in `js/` (no build step): `core.js` (API, state, undo, autosave), `forms.js` (parameter schema), `charts.js` + `trajectory.js` (profile, top view, attitude, camera view), `cesium.js` (corner marking, batch render, height sampling), `runwaydb.js` (Find runway window), `app.js` (steps, runs, jobs). |
| `configs/` | Configs saved from the studio (same keys as `CONFIG`). |
| `serve_capture.py` | Classic flow. Local HTTP server: serves `cesium_render.html`, exposes the run folder under `/run/`, saves POSTed frames to `<run>/cesium_frames/`. |
| `cesium_render.html` | Browser UI: load 3D source, mark runway corners, preview poses with check overlay, batch render. |
| `cesium_test.json` | Example config that overrides keys of `CONFIG`. |
| `README.md` | User workflow, ground-truth description and troubleshooting. |
| `activate_venv.bat` | Creates/repairs `.venv/` and opens a PowerShell with it activated. Use it to run everything. |

Pipeline (also driven step by step from `studio.py`): mark corners (`serve_capture.py` + page) → `approach_gen.py plan` →
render in the page → `approach_gen.py overlay` → `approach_gen.py video`.

## Conventions to preserve
- Corner order: threshold-left, threshold-right, far-right, far-left (looking in the landing direction).
- Frames: local ENU with origin at the threshold center; camera frame follows OpenCV
  (x right, y down, z forward). Heading true clockwise, pitch + nose up, roll + right wing down.
- Label projection (`camera_pose` / `camera_coords`) and the Cesium export
  (`write_cesium_poses`) must use the same rotation; if you change one, change both and
  check that the green (labels) and pink (Cesium) overlays still match in the page.
- If you change the columns of `labels_plan.csv` (`LABEL_FIELDS`) or the `meta.json`
  structure, update `README.md` and the CSV parsing in `cesium_render.html`, `studio/js/cesium.js` and
  `studio/js/app.js` (labels table).
- `approach_gen.simulate()` / `frame_detail()` / `sun_presets()` feed the studio and must stay side-effect
  free (no files written).
- Keypoints (`trajectory.keypoints`) bend only the lateral/vertical deviations (`_pass_through`, Gaussian RBF
  that fades before touchdown); without keypoints the trajectory must stay identical. The `keypoint` label
  column is the last one of `LABEL_FIELDS`.
- OurAirports heights are MSL; corners used for rendering need WGS84 ellipsoid heights. `runway_db.corners()`
  adds the EGM96 geoid (`geoid_undulation`, grid in `cache/geoid/`), and the studio refines them with
  `sampleHeights` in `studio/js/cesium.js` (which hides the studio's own markers/lights while sampling, so only
  the 3D ground is hit; corner markers are primitives, not entities, for that reason). `checkRunwayHeights`
  warns in the Runway map and the Render step when the corners are > 1.5 m off the 3D ground.
  Keep the "OurAirports (public domain)" credit in the window.
- Time of day and lights are computed in Python and exported in `cesium_poses.json` (`scene`, `lights`) and
  `meta.json` (`scene`): `sun_position` (NOAA), `scene_palette` (exposure, tint and sky colors by sun
  elevation), `runway_lights` (runway coordinates). The browser only applies them (`studio/js/cesium.js`:
  tileset `CustomShader`, sky, stars, bloom, point lights, PAPI colors). Lights never change the labels.
- Environment lights (`plan_environment` → `env_lights.build_environment`) are only downloaded by `plan`;
  `simulate()` / `frame_detail()` use the cache and never touch the network. Their points are stored as
  lat/lon offsets + height above ground (`env_lights.bin`, 16-byte records) so the browser puts them on its own
  ground; the light map (`env_lightmap.jpg`) is in the threshold ENU plane, row 0 = north (Cesium flips images
  on load, so the shader samples it without flipping). Keep the OSM/NASA credits in `cesium_poses.json` `env.credits`.
  Keep the CLI arguments in `studio.py` (`start_job`) and `studio/js/app.js` (`cmdFor`) in step with `main()`.
- `progress k/n what` lines printed by `approach_gen.py` (only with `APPROACH_GEN_PROGRESS=1`, set by
  `studio.py`) are parsed by the studio for progress bars.
- Python 3.9+, dependencies limited to `numpy` and `opencv-python` (plus optional `mss`,
  `SimConnect` for MSFS). Keep imports of optional libraries inside the functions that need them.

## Python environment
- Always run the project through `activate_venv.bat` (Windows). It creates `.venv/` if
  missing from the Python on the `PATH`, and opens a PowerShell session with the venv activated.
  Run every `python` command from that session.
- Non-interactive tools that cannot use the opened session should run `activate_venv.bat`
  once to set up the venv and then call `.venv\Scripts\python.exe` directly — never the
  system `python`.
- Neither `.venv/` nor a local `python-embedded/` copy (made by `activate_venv.bat` if you answer yes to
  "Embed the current Python…", then `pyvenv.cfg` is rewritten so the folder can be moved) is committed
  (see `.gitignore`). Install dependencies inside the venv with `pip install -r requirements.txt`.

## Checks before committing
Run these from the session opened by `activate_venv.bat`:
```bash
python -m py_compile approach_gen.py serve_capture.py studio.py env_lights.py runway_db.py
python approach_gen.py --help
python approach_gen.py plan --config cesium_test.json --out runs/check --preview
```
The last command must finish without errors and write `labels_plan.csv`, `meta.json`,
`cesium_poses.json` and `preview.mp4` in `runs/check/`.

## Do not commit
- Generated outputs: `runs/`, frames, `*.mp4`, and the download cache `cache/` (already in `.gitignore`).
- `.venv/` or `python-embedded/` (local Python environments).
- Cesium ion tokens or Google API keys. The page stores them only in the browser's
  `localStorage`; never hardcode them.

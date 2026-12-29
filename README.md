# Landing Video Generator — first CesiumJS test

Generates synthetic runway-approach and landing videos with per-frame ground truth
(camera pose, runway corners in pixels, visible runway polygon), rendered with CesiumJS
on top of Google Photorealistic 3D Tiles or Cesium World Terrain.

## Approach Studio (web UI)
All the steps below can also be done from a web interface that runs the same commands:
```
python studio.py
```
Open http://127.0.0.1:8000 in Chrome or Edge and follow the steps in the sidebar:
1. **Run**: create a run folder in `runs/` (starting from the defaults or `cesium_test.json`) or open one.
2. **Runway**: **Find runway…** searches a local runway database (see below) and fills the corners;
   or mark the 4 corners on the 3D map (they go straight into the config), paste them as JSON,
   or type the runway by hand. A to-scale schematic shows the runway and the approach.
   *Refine heights from the 3D map* replaces the corner heights with the ellipsoid heights of the loaded 3D source.
3. **Trajectory**: every parameter with a slider; side profile, top view, attitude/speed charts and a
   camera view update live. Drag the handles on the profile (start point and glide slope, flare height,
   aim point, touchdown, rollout end) and on the top view. The **deviation cone** (± `vertical_dev_m` and
   ± `lateral_dev_m`, narrowing to touchdown) is drawn on both views; drag its edge handles to change it.
   **Keypoints**: points the path goes through exactly (distance before the threshold, vertical and lateral
   offset from the glide path / centreline). Drag the pink diamonds, double-click the profile to add one,
   Delete to remove the hovered one, or edit the list in the *Keypoints* group; the correction fades out over
   `keypoint_radius_m`. Noise presets, random seed, play button, undo/redo (Ctrl+Z / Ctrl+Shift+Z).
4. **Camera & time**: FOV, tilt, offset and image size; date and time (UTC) with an hour slider and
   *Day / Golden hour / Twilight / Dusk / Night* buttons, sun elevation, and airport lighting options.
5. **Plan & preview**: runs `approach_gen.py plan --preview`, plays `preview.mp4` next to the labels table.
6. **Render**: CesiumJS check overlay and batch render (same as `cesium_render.html`).
7. **Overlay & video**: runs `overlay` and `video`, frame browser (rendered / overlay / side by side) and players.

The config is saved automatically to `runs/<run>/config.json`; each command is shown with a copy button so
it can be repeated from the console, and its output appears live in the console at the bottom.
Configs can be saved to `configs/` and loaded into other runs.

## Runway database (Find runway…)
The studio's *Find runway…* window searches `cache/runways.sqlite`, built from **OurAirports**
(https://ourairports.com/data/, public domain, updated daily; ~92,000 runway ends at ~42,000 airports).
Press *Download database* the first time (~17 MB) or run `python runway_db.py update`; *Update database*
refreshes it. Filters: text (ICAO, IATA, name, city), country, region, airport type, scheduled service,
surface (paved / unpaved / water), lighted, length and width, only runways with threshold coordinates,
include closed. Each runway gives one row per landing direction (e.g. LEMD 32L and 14R).
- *Use this runway* computes the 4 corners from the threshold and far-end coordinates and the width, with the
  landing threshold at the displaced threshold (option). OurAirports positions can be off by several metres:
  check them on the 3D map and adjust with *Mark corners* if needed.
- *Check OpenStreetMap* finds the same runway in OSM: its centreline (then used for the corners), width,
  offset from OurAirports, and whether its runway lights, approach lights and PAPI are mapped (then
  *Airport lights = OpenStreetMap* shows the real ones).
- OurAirports elevations are metres above mean sea level, while Cesium and Google 3D Tiles use WGS84 ellipsoid
  heights (in Madrid about 52 m higher). The corners are converted with the EGM96 geoid (NGA, public domain,
  downloaded once to `cache/geoid/`); if the 3D map is loaded, *Use this runway* then samples the exact heights
  of the 3D ground, and *Refine heights from the 3D map* does the same later.
- The Runway map and the Render step check the runway corners against the 3D ground automatically. If they are
  off by more than 1.5 m a warning shows how far and offers **Fix heights** (and **Regenerate plan**).

## Files (all in the same folder)
- `approach_gen.py`: generates the trajectory, labels and camera poses; also draws the overlay and builds the video.
- `serve_capture.py`: local server that serves the page and saves frames to disk.
- `cesium_render.html`: CesiumJS page to mark the runway, preview and render.
- `studio.py` + `studio/`: Approach Studio, the web UI described above.
- `runway_db.py`: local runway database (OurAirports) used by *Find runway…*.
- `env_lights.py`: night lighting from OpenStreetMap and NASA Black Marble.
- `cesium_test.json`: test configuration: stabilized approach from 1 km, flare, touchdown and 500 m rollout along the runway; 30 fps, 1920x1080.

## 0. Requirements (once)
1. Python 3.9+: `pip install -r requirements.txt` (numpy, opencv-python)
2. An up-to-date Chrome or Edge.
3. Free account at https://ion.cesium.com → *Access Tokens* → copy the *Default token*.
   (The Community plan is for personal or non-commercial use. For commercial use, choose the
   "Google Map Tiles API" option with your own key and billing.)
4. Optional: ffmpeg on the PATH (if missing, the video is encoded with OpenCV).

## 1. Mark the runway corners (≈5 min)
```
python serve_capture.py --run runs/cesium_01
```
1. Open http://localhost:8000
2. Source: *Cesium ion: Google Photorealistic 3D Tiles*. Paste the token and press **Load**.
3. Type the approximate airport coordinates (lat, lon) in the "Go" field and press **Go**.
4. Zoom in on the runway threshold you will land on (wheel: zoom; left click and drag: pan;
   right click or Ctrl+drag: tilt).
5. Press **Enable marking** and click the 4 corners, looking in the landing direction:
   **1 threshold-left, 2 threshold-right, 3 far-right, 4 far-left**.
   For the far corners you will need to move to the other end of the runway.
   If you miss one, press **Undo**.
6. Press **Copy JSON** and paste the `corners_llh` list into `cesium_test.json`, replacing `null`.
7. Stop the server (Ctrl+C).

> Mark the corners with the same source you will render with. Google 3D Tiles heights and
> World Terrain heights do not match.

## 2. Generate trajectory, labels and poses
```
python approach_gen.py plan --config cesium_test.json --out runs/cesium_01 --preview
```
Check in the output that the runway heading and length are correct.
`preview.mp4` shows a schematic runway and is useful to review the trajectory.

## 3. Render
```
python serve_capture.py --run runs/cesium_01
```
1. Open http://localhost:8000 with the browser zoom at **100%** and press **Load** again. At 1920x1080 the viewer is wider than the window: you may need to scroll to see parts of the page; this is expected and does not affect the render.
2. Move the **Frame** slider: the pink crosses (Cesium) and the green polygon (labels) must
   fall on the real runway corners. If they don't, check the corner order.
3. For a quick first attempt, render from 0 to 50 and check the result.
4. Then set the full range and press **Render**. The tab must stay in the foreground.
   Frames are saved to `runs/cesium_01/cesium_frames/`. If you stop it, pressing Render again
   resumes (option "Skip frames already saved").

Rough timing: 0.5 to 3 s per frame depending on the connection; about 920 frames in the test (31 s of video).

## 4. Verify and build the video
```
python approach_gen.py overlay --out runs/cesium_01 --frames cesium_frames --labels labels_plan.csv
python approach_gen.py video   --out runs/cesium_01 --frames cesium_frames --config cesium_test.json
python approach_gen.py video   --out runs/cesium_01 --frames cesium_frames --overlay --config cesium_test.json
```

## Ground truth
- `labels_plan.csv`: one row per frame with the phase (`approach` / `flare` / `rollout`), the pose,
  the distance to the threshold (negative = already over the runway), the height above the runway, the deviations,
  the 4 corners in pixels (empty if behind the camera), the visible runway polygon clipped to the image
  (`visible_poly`), its bounding box, whether the whole runway is visible, and `keypoint` (the keypoint name on
  the frame nearest to it, otherwise empty).
  Since Cesium places the camera exactly at the planned pose, these labels are valid as is.
- `meta.json`: K matrix, image size, corners, conventions and `scene` (UTC time, sun elevation and
  azimuth, `light_condition` = day / golden / twilight / dusk / night, whether the lights were on) and
  `keypoints` (target, frame reached and the deviations actually reached there).
  `cesium_poses.json` also carries `scene`, the airport `lights` and each frame's time offset `t`.

## Useful settings
- More trajectories: `--seed 2`, `--seed 3`… with a different `--out` folder each time.
- Full approach: in the JSON, `"start_dist_m": 7400`.
- More or less wobble: `lateral_dev_m`, `vertical_dev_m`, `crab_deg`, `roll_deg` and `noise_period_s`
  (longer periods = smoother motion). All noise fades out by touchdown.
- Touchdown and rollout: `flare_height_m`, `flare_float_m`, `eye_height_m` (camera height on the ground),
  `rollout_m` (0 = end at touchdown) and `rollout_end_speed_mps`.
- Sharpness: *Quality (SSE)* defaults to 16 (Cesium's default). Lower values are sharper but request
  many more tiles; below 8, low near-level views (approach / rollout) can take minutes per frame.
- GPU cache (studio, Cesium bar): GPU memory for the 3D tiles. `studio.py` detects the installed GPU
  (Windows registry, `nvidia-smi` or Linux sysfs) and the page uses half of the memory of the GPU the
  browser renders with (1536 MB if none is detected or it is an integrated GPU). It can be raised up to
  90 % of the GPU memory; *Auto* goes back to the detected value. The render stats show the tile memory in use.
- Time of day: `scene.time_utc` in the config (studio: *Camera & time*). The sun elevation at the
  runway sets the look: `day` (> 6°), `golden` (0–6°), `twilight` (0 to −6°), `dusk` (−6 to −12°) and
  `night` (< −12°). Google 3D Tiles have daylight baked into their textures, so the studio darkens and
  tints the scenery (`night_exposure`), makes the sky follow the sun, shows stars and adds glow at night.
  The classic `cesium_render.html` page only takes the time from the run and does not apply these effects.
- Airport lights: `scene.lights` (`auto` turns all lights on when the sun is below about 1°) and
  `scene.airport_lights`:
  - `generated` (default): lights of the landing runway built from its corners in a simplified ICAO style:
    edge (yellow in the last 600 m), threshold (green, with wing bars), end (red), centerline, approach lights
    (`approach_lights`: `full` with red side rows and touchdown-zone lights, `simple`, `none`). For realism,
    not a certified layout.
  - `osm`: the real airport from OpenStreetMap. Lights mapped individually in OSM (taxiway centre/edge, runway
    centre/edge, thresholds, approach lights, with their colour and direction) are used as they are; runways and
    taxiways without mapped lights get generated lights; aprons get floodlight masts; a mapped PAPI is used.
    If OSM already maps the landing runway's lights, they replace the generated ones.
  - `none`.
  `papi`: `left`, `right`, `both` or `none` (4 units per side at the aim point; white/red per unit according to
  the camera's angle, so it matches the glide path deviation). `light_intensity` scales all lights.
- City and street lights: `scene.environment` with two free, worldwide sources (studio: *Camera & time* →
  *Lighting*). Both are downloaded by `plan` (internet needed once) and cached in `cache/`:
  - `osm`: street lamps along the roads (OpenStreetMap, within `radius_km`, default 8 km), mapped street lamps,
    terminal glow and, on the Google 3D Tiles, light pools on streets and aprons (`env_lightmap.jpg`).
  - `night_lights`: distant city lights from NASA Black Marble (VIIRS, 500 m) out to 25 km, and a soft glow.
  Files written by `plan`: `env_lights.bin` (points as lat/lon offsets + height above ground) and
  `env_lightmap.jpg`. With a Cesium ion source the points are placed on Cesium World Terrain; with the
  "Google Map Tiles API" source (no ion token) they stay at the threshold elevation.
  Licences: OpenStreetMap data is ODbL ("© OpenStreetMap contributors", shown in the viewer credits); the public
  Overpass servers are free for fair use, which is why each area is downloaded once and cached. NASA Black
  Marble imagery comes from NASA GIBS, free and without a key ("NASA Black Marble").
- Attribution: if you publish images generated with Google, Cesium, OpenStreetMap or NASA data, include their
  credits (the ones shown at the bottom of the viewer).

## MSFS mode (optional)
`approach_gen.py` can also drive Microsoft Flight Simulator 2024 through SimConnect
(`read` and `capture` modes, Windows only). Install `mss` and `SimConnect` (see `requirements.txt`)
and run `python approach_gen.py --help` for details.

## Common problems
- **"Error loading the source"**: the token is wrong or the asset is not available in your account.
  Try *World Terrain + Bing imagery*.
- **Shifted labels**: the browser zoom is not at 100% or there is a buffer warning in the log.
- **Runway below (or above) the real one, trajectory into the ground at touchdown**: the corner heights are
  not on the 3D ground, typically MSL elevations instead of ellipsoid heights. Use **Fix heights** in the
  Render step (or *Refine heights from the 3D map* in the Runway step) and regenerate the plan.
- **Blurry frames or holes**: tile loading did not finish (the log counts *timeouts*).
  Reduce network usage from other apps or re-render those frames.
- **Stuck on "Loading tiles… N pending"**: the view requests more tiles than can load in time.
  Raise *Quality (SSE)* (16 is a safe start) and press *Load* again. The status shows whether the
  pending count is going down (↓), flat (=) or up (↑). *Tile request failed* lines in the log point
  to a token, asset-access or quota problem; a *tile cache full* warning means GPU memory is the limit.
- **"tile cache full … Cesium is lowering detail"** (studio): raise *GPU cache* in the Cesium bar; the
  warning says how far it can go on your GPU. On laptops, make Chrome use the dedicated GPU (Windows
  Settings → Display → Graphics) or the integrated GPU's small cache is used. If the browser reports
  that the GPU ran out of memory (WebGL context lost), lower *GPU cache* and press *Load*.

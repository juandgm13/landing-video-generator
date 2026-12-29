#!/usr/bin/env python3
"""
approach_gen.py
Synthetic runway-approach videos (MSFS 2024 or CesiumJS) with ground truth.
Does not depend on LARD.

Modes:
  read      Reads the current aircraft pose (to get threshold, heading and attitude signs).
  plan      Generates trajectory + labels + cesium_poses.json (for CesiumJS), no simulator needed.
  capture   Moves the aircraft frame by frame, grabs the screen and saves the REAL pose + labels.
  overlay   Draws the projected runway over the frames (to calibrate camera FOV / offset).
  video     Encodes the frames (or the overlay) into an MP4.

Examples:
  python approach_gen.py read
  python approach_gen.py plan --preview
  python approach_gen.py capture --out runs/lemd_32l_01
  python approach_gen.py overlay --out runs/lemd_32l_01
  python approach_gen.py video   --out runs/lemd_32l_01 --overlay
  CesiumJS:
  python approach_gen.py plan    --config cesium_test.json --out runs/cesium_01
  python serve_capture.py --run runs/cesium_01      (then open http://localhost:8000)
  python approach_gen.py overlay --out runs/cesium_01 --frames cesium_frames --labels labels_plan.csv
  python approach_gen.py video   --out runs/cesium_01 --frames cesium_frames --config cesium_test.json

Requirements (Windows, 64-bit Python, for MSFS capture):
  pip install numpy opencv-python mss SimConnect
  (ffmpeg on PATH is optional; if missing, OpenCV is used to encode the video)
"""

import argparse
import csv
import datetime as dt
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

# =============================================================================
# CONFIGURATION  (edit this or pass --config my_config.json with the same keys)
# =============================================================================
CONFIG = {
    # --- Runway (use the SIMULATOR coordinates: "read" mode with the aircraft on the threshold) ---
    "runway": {
        "name": "LEMD_32L",
        "thr_lat": 40.463000,       # threshold center, degrees
        "thr_lon": -3.554000,
        "thr_alt_m": 609.0,         # threshold height: m MSL for MSFS; CesiumJS needs WGS84 ellipsoid heights
                                    # (MSL + geoid, ~+52 m in Madrid), so prefer corners from the 3D map / runway DB
        "heading_true_deg": 321.0,  # runway true heading
        "length_m": 4100.0,
        "width_m": 60.0,
        "far_end_delta_alt_m": 0.0, # far-end elevation difference relative to threshold
        # Optional: 4 exact corners [[lat, lon, alt_m], ...] in order
        # threshold-left, threshold-right, far-right, far-left. If set, overrides the values above.
        "corners_llh": None,
    },
    # --- Trajectory ---
    "trajectory": {
        "start_dist_m": 7400.0,     # start distance before the threshold (~4 NM)
        "glide_slope_deg": 3.0,
        "aim_point_m": 300.0,       # aim point past the threshold
        "ground_speed_mps": 70.0,   # ~136 kt on approach
        "fps": 30,
        "frame_step": 1,            # 1 = every frame; 2 = half of them, etc.
        "seed": 1,
        # Flare, touchdown and rollout along the runway
        "eye_height_m": 5.0,        # camera height above the runway with the aircraft on the ground
        "flare_height_m": 12.0,     # height above the runway where the flare starts
        "flare_float_m": 150.0,     # meters the aircraft "floats" past the aim point before touchdown
        "flare_pitch_deg": 5.0,     # pitch attitude during the flare
        "ground_pitch_deg": 0.5,    # pitch attitude with the nose wheel on the ground
        "derotation_m": 150.0,      # distance to lower the nose after touchdown
        "rollout_m": 500.0,         # rollout meters after touchdown (0 = end at touchdown)
        "rollout_end_speed_mps": 35.0,
        # Smooth noise (max amplitude; fades out by touchdown)
        "lateral_dev_m": 40.0,
        "vertical_dev_m": 15.0,
        "crab_deg": 3.0,
        "pitch_mean_deg": 2.5,      # typical nose-up attitude on approach
        "pitch_var_deg": 1.0,
        "roll_deg": 3.0,
        "noise_period_s": [4.0, 40.0],  # oscillation periods (longer = smoother)
        # Pass-through points on the approach: the path goes exactly through each one and the correction
        # fades out over keypoint_radius_m. [{"name", "dist_m" (before the threshold), "vertical_m", "lateral_m"}]
        "keypoints": [],
        "keypoint_radius_m": 400.0,
    },
    # --- Camera (calibrate with overlay mode) ---
    "camera": {
        "hfov_deg": 60.0,               # actual horizontal FOV of the captured image
        "offset_body_m": [0.0, 0.0, 0.0],  # [forward, right, down] from the aircraft reference point
        "tilt_deg": 0.0,                # extra camera tilt (+ = up)
        "plan_width": 1920,             # image size, plan mode only
        "plan_height": 1080,
    },
    # --- Scene: time of day and airport lighting (CesiumJS render, preview and meta.json) ---
    "scene": {
        "time_utc": "2026-06-15T10:00:00Z",  # render time at the first frame (advances with the video)
        "lights": "auto",           # runway lights: auto (sun below ~1°) | on | off
        "approach_lights": "full",  # full (approach lights + touchdown zone) | simple | none
        "airport_lights": "generated",  # generated (from the corners) | osm (whole airport from OpenStreetMap) | none
        "papi": "left",             # 4-unit PAPI at the aim point: left | right | both | none
        # City, street and airport lights from free worldwide data (downloaded by "plan", cached in cache/):
        # osm = OpenStreetMap streets/airport, night_lights = NASA Black Marble city glow
        "environment": {"osm": False, "night_lights": False, "radius_km": 8, "max_points": 150000},
        "light_intensity": 1.0,     # size/brightness factor of the lights
        "night_exposure": 0.12,     # brightness of the 3D scenery at night (1 = daylight)
    },
    # --- Simulator ---
    "sim": {
        "monitor": 1,               # mss monitor (1 = primary). Sim in borderless fullscreen.
        "settle_first_s": 8.0,      # wait for the first frame (scenery loading)
        "settle_s": 0.35,           # wait between frames
        # SimConnect conventions: verify them with "read" mode
        "angles_in_radians": True,  # Python-SimConnect returns attitude in radians
        "pitch_sign": -1,           # in MSFS nose-up is usually negative
        "bank_sign": -1,            # check: right bank must read POSITIVE once converted
    },
}

FT = 0.3048

# =============================================================================
# WGS84 geodesy
# =============================================================================
_A = 6378137.0
_F = 1 / 298.257223563
_E2 = _F * (2 - _F)


def geodetic_to_ecef(lat, lon, h):
    la, lo = math.radians(lat), math.radians(lon)
    n = _A / math.sqrt(1 - _E2 * math.sin(la) ** 2)
    return np.array([(n + h) * math.cos(la) * math.cos(lo),
                     (n + h) * math.cos(la) * math.sin(lo),
                     (n * (1 - _E2) + h) * math.sin(la)])


def ecef_to_geodetic(x, y, z):
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1 - _E2))
    h = 0.0
    for _ in range(8):
        n = _A / math.sqrt(1 - _E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1 - _E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def enu_rotation(lat0, lon0):
    la, lo = math.radians(lat0), math.radians(lon0)
    return np.array([
        [-math.sin(lo), math.cos(lo), 0],
        [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
        [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)],
    ])


class LocalFrame:
    """ENU frame with origin at the threshold center."""

    def __init__(self, lat0, lon0, h0):
        self.o = (lat0, lon0, h0)
        self.ecef0 = geodetic_to_ecef(lat0, lon0, h0)
        self.R = enu_rotation(lat0, lon0)

    def to_enu(self, lat, lon, h):
        return self.R @ (geodetic_to_ecef(lat, lon, h) - self.ecef0)

    def to_llh(self, enu):
        return ecef_to_geodetic(*(self.ecef0 + self.R.T @ np.asarray(enu)))


# =============================================================================
# Runway and projection
# =============================================================================
def runway_axes(hdg_deg):
    h = math.radians(hdg_deg)
    fwd = np.array([math.sin(h), math.cos(h), 0.0])    # ENU: landing direction
    right = np.array([math.cos(h), -math.sin(h), 0.0])
    up = np.array([0.0, 0.0, 1.0])
    return fwd, right, up


def normalize_corners(c):
    """Accepts the corners in several common formats and returns them as
    [[lat, lon, h], x4] numbers. If something is off, explains what is wrong."""
    orig = c
    # The full "Copy JSON" output was pasted inside corners_llh
    while isinstance(c, dict):
        if "runway" in c:
            c = c["runway"]
        elif "corners_llh" in c:
            c = c["corners_llh"]
        else:
            break
    if isinstance(c, str):
        try:
            c = json.loads(c)
        except json.JSONDecodeError:
            pass

    def point(p, k):
        if isinstance(p, dict):
            keys = {kk.lower(): v for kk, v in p.items()}
            p = [keys.get("lat", keys.get("latitude")), keys.get("lon", keys.get("lng", keys.get("longitude"))),
                 keys.get("h", keys.get("height", keys.get("alt", keys.get("alt_m"))))]
        elif isinstance(p, str):
            p = [x for x in p.replace(";", ",").split(",") if x.strip()]
        if not isinstance(p, (list, tuple)):
            raise SystemExit(f"Corner {k}: unrecognized format -> {p!r}")
        if len(p) != 3 or any(v is None for v in p):
            raise SystemExit(f"Corner {k}: 3 values [lat, lon, height_m] are required, got {p!r}. "
                             "Use the ones from the 'Copy JSON' button (they include the height).")
        try:
            lat, lon, h = (float(str(v).strip()) for v in p)
        except ValueError:
            raise SystemExit(f"Corner {k}: some value is not a number -> {p!r}. "
                             "Use a decimal point (40.47), not a comma (40,47).")
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise SystemExit(f"Corner {k}: lat/lon out of range -> {p!r} (swapped?)")
        return [lat, lon, h]

    if not isinstance(c, (list, tuple)) or len(c) != 4:
        n = len(c) if isinstance(c, (list, tuple)) else "?"
        raise SystemExit(f"corners_llh must be a list of 4 corners, got {n}.\n"
                         f"Value read: {json.dumps(orig, ensure_ascii=False)[:300]}")
    return [point(p, k + 1) for k, p in enumerate(c)]


def _warn(warnings, msg):
    print(f"[warning] {msg}")
    if warnings is not None:
        warnings.append(msg)


def derive_runway_from_corners(rw, warnings=None):
    """If 4 corners are given (threshold-left, threshold-right, far-right, far-left), derives from them
    the threshold center, heading, length, width and elevation difference.
    Warnings are printed and, if a list is given, appended to it."""
    c = rw.get("corners_llh")
    if not c:
        return rw
    c = normalize_corners(c)
    rw["corners_llh"] = c
    tmp = LocalFrame(*c[0])
    e = np.array([tmp.to_enu(*p) for p in c])
    thr, far = (e[0] + e[1]) / 2, (e[2] + e[3]) / 2
    d = far - thr
    lat, lon, h = tmp.to_llh(thr)
    rw.update(thr_lat=lat, thr_lon=lon, thr_alt_m=h,
              heading_true_deg=math.degrees(math.atan2(d[0], d[1])) % 360,
              length_m=float(np.hypot(d[0], d[1])),
              width_m=float(np.linalg.norm(e[1] - e[0])),
              far_end_delta_alt_m=float(d[2]))
    print(f"Runway from corners: heading {rw['heading_true_deg']:.2f}°, "
          f"{rw['length_m']:.0f} x {rw['width_m']:.0f} m, elevation diff {d[2]:+.1f} m")
    _, right, _ = runway_axes(rw["heading_true_deg"])
    if (e[1] - e[0]) @ right < 0:
        _warn(warnings, "Corners 1 and 2 look swapped (left/right). Correct order, looking in the landing "
                        "direction: threshold-left, threshold-right, far-right, far-left.")
    if rw["length_m"] < 300 or rw["width_m"] > 150 or rw["width_m"] < 10:
        _warn(warnings, "The dimensions do not look like a runway: check the corner order.")
    return rw


def runway_corners_enu(rw, frame):
    if rw.get("corners_llh"):
        return np.array([frame.to_enu(*c) for c in rw["corners_llh"]])
    fwd, right, up = runway_axes(rw["heading_true_deg"])
    w2, L, dz = rw["width_m"] / 2, rw["length_m"], rw["far_end_delta_alt_m"]
    return np.array([
        -w2 * right,                          # threshold left
        +w2 * right,                          # threshold right
        L * fwd + w2 * right + dz * up,       # far right
        L * fwd - w2 * right + dz * up,       # far left
    ])


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def enu_to_ned(v):
    v = np.asarray(v)
    return v[..., [1, 0, 2]] * np.array([1, 1, -1])


def intrinsics(w, h, hfov_deg):
    fx = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[fx, 0, w / 2], [0, fx, h / 2], [0, 0, 1]])


def camera_pose(ac_enu, hdg_deg, pitch_deg, roll_deg, cam):
    """Returns (camera position in local NED, camera->NED rotation).
    Convention: true heading clockwise, pitch + = nose up, roll + = right wing down."""
    R_wb = _rz(math.radians(hdg_deg)) @ _ry(math.radians(pitch_deg)) @ _rx(math.radians(roll_deg))
    R_wc = R_wb @ _ry(math.radians(cam["tilt_deg"]))
    cam_ned = enu_to_ned(ac_enu) + R_wb @ np.array(cam["offset_body_m"], float)
    return cam_ned, R_wc


def camera_coords(points_enu, ac_enu, hdg_deg, pitch_deg, roll_deg, cam):
    """Coordinates in the camera frame (OpenCV: x right, y down, z forward)."""
    cam_ned, R_wc = camera_pose(ac_enu, hdg_deg, pitch_deg, roll_deg, cam)
    rel = enu_to_ned(points_enu) - cam_ned
    body = rel @ R_wc                         # = (R_wc^T @ rel^T)^T
    return body[:, [1, 2, 0]]


def project(points_enu, ac_enu, hdg_deg, pitch_deg, roll_deg, cam, K):
    """Projects ENU points to pixels (pinhole model, no distortion)."""
    xc = camera_coords(points_enu, ac_enu, hdg_deg, pitch_deg, roll_deg, cam)
    z = xc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = K[0, 0] * xc[:, 0] / z + K[0, 2]
        v = K[1, 1] * xc[:, 1] / z + K[1, 2]
    return np.stack([u, v], 1), z


def _clip_poly(poly, inside, intersect):
    """Sutherland–Hodgman clipping against a half-plane."""
    out = []
    for i in range(len(poly)):
        a, b = poly[i - 1], poly[i]
        ia, ib = inside(a), inside(b)
        if ib:
            if not ia:
                out.append(intersect(a, b))
            out.append(b)
        elif ia:
            out.append(intersect(a, b))
    return out


def visible_polygon(xc, K, w, h, near=0.5):
    """Visible part of the runway polygon in pixels: clips against the near plane
    (corners behind the camera) and the image borders."""
    poly = [np.asarray(p, float) for p in xc]
    poly = _clip_poly(poly, lambda p: p[2] >= near,
                      lambda a, b: a + (b - a) * ((near - a[2]) / (b[2] - a[2])))
    if len(poly) < 3:
        return []
    pts = [np.array([K[0, 0] * p[0] / p[2] + K[0, 2], K[1, 1] * p[1] / p[2] + K[1, 2]]) for p in poly]
    for axis, lim, keep_lower in ((0, 0.0, False), (0, w - 1.0, True), (1, 0.0, False), (1, h - 1.0, True)):
        ins = (lambda p, a=axis, l=lim: p[a] <= l) if keep_lower else (lambda p, a=axis, l=lim: p[a] >= l)
        def inter(a_, b_, a=axis, l=lim):
            return a_ + (b_ - a_) * ((l - a_[a]) / (b_[a] - a_[a]))
        pts = _clip_poly(pts, ins, inter)
        if len(pts) < 3:
            return []
    return pts


# =============================================================================
# Trajectory
# =============================================================================
def smooth_noise(t, rng, n_comp=4, pmin=4.0, pmax=40.0):
    """Sum of sinusoids with random phases, normalized to [-1, 1]."""
    s = np.zeros_like(t)
    for _ in range(n_comp):
        period = rng.uniform(pmin, pmax)
        s += rng.uniform(0.5, 1.0) * np.sin(2 * np.pi * t / period + rng.uniform(0, 2 * np.pi))
    m = np.max(np.abs(s))
    return s / m if m > 0 else s


def _smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def flight_profile(cfg):
    """Key points along the centerline (x = meters past the threshold; negative = before)."""
    tr = cfg["trajectory"]
    tg = math.tan(math.radians(tr["glide_slope_deg"]))
    x_flare = tr["aim_point_m"] - tr["flare_height_m"] / tg   # where the glide path crosses flare_height
    x_td = tr["aim_point_m"] + tr["flare_float_m"]
    return tg, x_flare, x_td


def runway_surface_up(x, rw):
    """Runway surface height in the threshold tangent plane (includes Earth curvature)."""
    L, dz = rw["length_m"], rw["far_end_delta_alt_m"]
    xc = np.clip(x, 0.0, L)
    return np.where(x >= 0, dz * xc / L + xc * (L - xc) / (2 * 6371000.0), 0.0)


def height_profile(x, cfg):
    """Camera height above the runway (noise-free) for each phase."""
    tr = cfg["trajectory"]
    tg, x_f, x_td = flight_profile(cfg)
    eye, hf = tr["eye_height_m"], tr["flare_height_m"]
    h = eye + (tr["aim_point_m"] - x) * tg                    # glide path
    L = x_td - x_f
    t = np.clip((x - x_f) / L, 0, 1)                          # flare: cubic Hermite
    h_flare = eye + np.maximum(hf * (2*t**3 - 3*t**2 + 1) - tg * L * (t**3 - 2*t**2 + t), 0.0)
    h = np.where(x >= x_f, h_flare, h)
    return np.where(x >= x_td, eye, h)


def make_trajectory(cfg, frame):
    tr, rw = cfg["trajectory"], cfg["runway"]
    rng = np.random.default_rng(tr["seed"])
    tg, x_f, x_td = flight_profile(cfg)
    dt = 1.0 / tr["fps"]
    x0 = -tr["start_dist_m"]
    x_end = x_td + max(tr["rollout_m"], 0.0)
    v0, v1 = tr["ground_speed_mps"], tr["rollout_end_speed_mps"]

    # Integrate the position along the centerline with each phase's speed
    xs, vs = [x0], []
    while xs[-1] < x_end:
        x = xs[-1]
        v = v0 if x < x_td else v0 + (v1 - v0) * min((x - x_td) / max(tr["rollout_m"], 1e-6), 1.0)
        vs.append(v)
        xs.append(min(x + v * dt, x_end))
    vs.append(vs[-1] if vs else v0)
    x = np.array(xs)
    t = np.arange(len(x)) * dt

    # Noise fades out smoothly towards touchdown: the path goes straight to the contact point
    taper = _smoothstep((x_td - x) / (x_td - x0))
    pmin, pmax = tr.get("noise_period_s", [4.0, 40.0])
    lat_dev = tr["lateral_dev_m"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)
    vert_dev = tr["vertical_dev_m"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)
    crab = tr["crab_deg"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)
    roll = tr["roll_deg"] * taper * smooth_noise(t, rng, pmin=pmin * 0.75, pmax=pmax * 0.5)
    pitch_app = tr["pitch_mean_deg"] + tr["pitch_var_deg"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)

    # Attitude per phase: approach -> flare (nose up) -> touchdown -> lower the nose
    flare_k = _smoothstep((x - x_f) / (x_td - x_f))
    pitch = pitch_app + (tr["flare_pitch_deg"] - pitch_app) * flare_k
    derot = _smoothstep((x - x_td) / tr["derotation_m"])
    pitch = np.where(x >= x_td, tr["flare_pitch_deg"] + (tr["ground_pitch_deg"] - tr["flare_pitch_deg"]) * derot, pitch)

    kps = keypoint_list(cfg)
    if kps:
        lat_dev = _pass_through(x, lat_dev, kps, "lateral_m", tr.get("keypoint_radius_m", 400.0), x_f, x_td)
        vert_dev = _pass_through(x, vert_dev, kps, "vertical_m", tr.get("keypoint_radius_m", 400.0), x_f, x_td)

    height = height_profile(x, cfg) + vert_dev
    height = np.maximum(height, tr["eye_height_m"]) + runway_surface_up(x, rw)

    fwd, right, up = runway_axes(rw["heading_true_deg"])
    rows = []
    for i in range(0, len(x), tr["frame_step"]):
        enu = x[i] * fwd + lat_dev[i] * right + height[i] * up
        lat, lon, alt = frame.to_llh(enu)
        rows.append({
            "i": len(rows), "t": float(t[i]), "lat": lat, "lon": lon, "alt_m": alt,
            "hdg": (rw["heading_true_deg"] + crab[i]) % 360,
            "pitch": float(pitch[i]), "roll": float(roll[i]),
            "x": float(x[i]), "v": float(vs[i]),   # helpers for the studio; not written to the CSV
        })
    if kps:                                     # name the frame nearest to each keypoint
        xr = np.array([r["x"] for r in rows])
        for k in kps:
            rows[int(np.argmin(np.abs(xr - k["x"])))]["keypoint"] = k["name"]
    return rows


def keypoint_list(cfg):
    """Valid keypoints sorted along the approach, each with x (m past the threshold, negative before).
    They are kept between the start and the flare."""
    tr = cfg["trajectory"]
    _, x_f, _ = flight_profile(cfg)
    x0 = -tr["start_dist_m"]
    out = []
    for n, k in enumerate(tr.get("keypoints") or []):
        try:
            x = -float(k.get("dist_m", 0))
        except (TypeError, ValueError):
            continue
        x = min(max(x, x0 + 1.0), x_f - 1.0)
        out.append({"name": str(k.get("name") or f"KP{n + 1}"), "x": x, "dist_m": -x,
                    "vertical_m": float(k.get("vertical_m", 0) or 0), "lateral_m": float(k.get("lateral_m", 0) or 0)})
    return sorted(out, key=lambda k: k["x"])


def _pass_through(x, dev, kps, key, radius, x_f, x_td):
    """dev + a smooth correction (Gaussian RBF) so that dev(x_k) equals each keypoint's target; the
    correction fades out away from the keypoints and before touchdown."""
    xk = np.array([k["x"] for k in kps])
    target = np.array([k[key] for k in kps])
    r = max(float(radius), 20.0)
    B = np.exp(-((xk[:, None] - xk[None, :]) / r) ** 2)
    c = np.linalg.lstsq(B, target - np.interp(xk, x, dev), rcond=None)[0]
    fade = _smoothstep((x_td - x) / max(x_td - x_f, 1.0))     # 1 before the flare, 0 at touchdown
    return dev + (np.exp(-((x[:, None] - xk[None, :]) / r) ** 2) @ c) * fade


# =============================================================================
# Scene: sun position, lighting palette and runway lights
# =============================================================================
def parse_utc(text):
    """ISO 8601 time ("2026-06-15T10:00:00Z") -> aware UTC datetime."""
    t = dt.datetime.fromisoformat(str(text).strip().replace("Z", "+00:00"))
    return (t if t.tzinfo else t.replace(tzinfo=dt.timezone.utc)).astimezone(dt.timezone.utc)


def format_utc(t):
    return t.astimezone(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def sun_position(lat, lon, when):
    """Sun elevation and azimuth (degrees, azimuth clockwise from true north) and local
    solar time (hours) with the NOAA solar calculator equations (~0.01 deg, 1800-2100).
    Elevation includes the standard atmospheric refraction."""
    jd = when.timestamp() / 86400.0 + 2440587.5
    jc = (jd - 2451545.0) / 36525.0
    L0 = (280.46646 + jc * (36000.76983 + jc * 0.0003032)) % 360
    M = 357.52911 + jc * (35999.05029 - 0.0001537 * jc)
    e = 0.016708634 - jc * (0.000042037 + 0.0000001267 * jc)
    r = math.radians
    C = (math.sin(r(M)) * (1.914602 - jc * (0.004817 + 0.000014 * jc))
         + math.sin(r(2 * M)) * (0.019993 - 0.000101 * jc) + math.sin(r(3 * M)) * 0.000289)
    omega = 125.04 - 1934.136 * jc
    app_long = L0 + C - 0.00569 - 0.00478 * math.sin(r(omega))
    eps0 = 23 + (26 + (21.448 - jc * (46.815 + jc * (0.00059 - jc * 0.001813))) / 60) / 60
    eps = eps0 + 0.00256 * math.cos(r(omega))
    decl = math.asin(math.sin(r(eps)) * math.sin(r(app_long)))
    y = math.tan(r(eps / 2)) ** 2
    eqt = 4 * math.degrees(y * math.sin(2 * r(L0)) - 2 * e * math.sin(r(M))
                           + 4 * e * y * math.sin(r(M)) * math.cos(2 * r(L0))
                           - 0.5 * y * y * math.sin(4 * r(L0)) - 1.25 * e * e * math.sin(2 * r(M)))
    u = when.astimezone(dt.timezone.utc)
    minutes = u.hour * 60 + u.minute + u.second / 60 + u.microsecond / 6e7
    tst = (minutes + eqt + 4 * lon) % 1440
    ha = r(tst / 4 - 180)
    la = r(lat)
    cz = math.sin(la) * math.sin(decl) + math.cos(la) * math.cos(decl) * math.cos(ha)
    zen = math.acos(max(-1.0, min(1.0, cz)))
    elev = 90 - math.degrees(zen)
    # refraction (NOAA approximation)
    te = math.tan(r(elev))
    if elev > 85:
        refr = 0.0
    elif elev > 5:
        refr = 58.1 / te - 0.07 / te ** 3 + 0.000086 / te ** 5
    elif elev > -0.575:
        refr = 1735 + elev * (-518.2 + elev * (103.4 + elev * (-12.79 + elev * 0.711)))
    else:
        refr = -20.774 / te
    elev += refr / 3600
    az = math.degrees(math.atan2(math.sin(ha), math.cos(ha) * math.sin(la) - math.tan(decl) * math.cos(la)))
    return elev, (az + 180) % 360, tst / 60


def light_condition(elev):
    return ("day" if elev > 6 else "golden" if elev > 0 else "twilight" if elev > -6
            else "dusk" if elev > -12 else "night")


# Look of the scene by sun elevation: exposure and tint of the 3D scenery, sky colors.
# Interpolated linearly between these anchors; "exposure" at the night anchor is night_exposure.
_PALETTE = [  # elev, exposure, tint RGB, saturation, sky top RGB, sky horizon RGB, ground RGB
    (10.0, 1.00, (1.00, 1.00, 1.00), 1.00, (61, 109, 158), (169, 200, 232), (42, 53, 38)),
    (3.0, 0.92, (1.08, 0.96, 0.84), 1.05, (72, 104, 150), (238, 188, 132), (48, 46, 34)),
    (-3.0, 0.50, (0.88, 0.90, 1.08), 0.70, (34, 50, 96), (196, 122, 92), (28, 30, 32)),
    (-9.0, 0.24, (0.76, 0.84, 1.15), 0.45, (12, 18, 42), (44, 48, 84), (14, 16, 22)),
    (-15.0, None, (0.70, 0.80, 1.15), 0.30, (4, 6, 14), (10, 14, 28), (6, 7, 10)),
]


def scene_palette(elev, night_exposure=0.12):
    rows = [list(p) for p in _PALETTE]
    rows[-1][1] = night_exposure
    rows[-2][1] = max(rows[-2][1], night_exposure)
    if elev >= rows[0][0]:
        a = b = rows[0]; f = 0.0
    elif elev <= rows[-1][0]:
        a = b = rows[-1]; f = 0.0
    else:
        k = next(i for i in range(len(rows) - 1) if rows[i + 1][0] <= elev)
        a, b = rows[k], rows[k + 1]
        f = (a[0] - elev) / (a[0] - b[0])
    mix = lambda u, v: (u + (v - u) * f) if not isinstance(u, (tuple, list)) else [round(x + (y - x) * f, 4) for x, y in zip(u, v)]
    return {"exposure": round(mix(a[1], b[1]), 4), "tint": mix(a[2], b[2]), "saturation": round(mix(a[3], b[3]), 4),
            "sky_top": [round(x) for x in mix(a[4], b[4])], "sky_horizon": [round(x) for x in mix(a[5], b[5])],
            "ground": [round(x) for x in mix(a[6], b[6])], "stars": elev < -6, "bloom": elev < -3}


def scene_info(cfg, rw=None):
    """Time, sun and lighting summary for the first frame (written to meta.json / cesium_poses.json)."""
    sc, rw = cfg.get("scene", {}), rw or cfg["runway"]
    when = parse_utc(sc.get("time_utc", CONFIG["scene"]["time_utc"]))
    elev, az, solar = sun_position(rw["thr_lat"], rw["thr_lon"], when)
    mode = sc.get("lights", "auto")
    lights_on = mode == "on" or (mode == "auto" and elev < 1.0)
    return {
        "time_utc": format_utc(when), "local_solar_time": f"{int(solar):02d}:{int(solar % 1 * 60):02d}",
        "sun_elevation_deg": round(elev, 2), "sun_azimuth_deg": round(az, 2),
        "light_condition": light_condition(elev), "lights_on": lights_on,
        "light_intensity": sc.get("light_intensity", 1.0),
        "palette": scene_palette(elev, sc.get("night_exposure", 0.12)),
    }


def time_for_sun_elevation(lat, lon, day_utc, target, evening=True):
    """UTC time on the given day when the sun crosses `target` elevation in the evening
    (or morning); falls back to solar midnight/noon when it never gets there."""
    base = dt.datetime(day_utc.year, day_utc.month, day_utc.day, tzinfo=dt.timezone.utc)
    noon = base + dt.timedelta(hours=12 - lon / 15)
    elev = lambda t: sun_position(lat, lon, t)[0]
    a, b = (noon, noon + dt.timedelta(hours=12)) if evening else (noon - dt.timedelta(hours=12), noon)
    ts = [a + (b - a) * k / 144 for k in range(145)]
    vs = [elev(t) - target for t in ts]
    for k in range(144):
        if vs[k] == 0 or (vs[k] > 0) != (vs[k + 1] > 0):
            lo, hi = ts[k], ts[k + 1]
            for _ in range(30):
                mid = lo + (hi - lo) / 2
                if (elev(mid) - target > 0) == (vs[k] > 0):
                    lo = mid
                else:
                    hi = mid
            return lo.replace(microsecond=0)
    best = min(range(145), key=lambda k: abs(vs[k]))      # never reached: closest time
    return ts[best].replace(microsecond=0)


LIGHT_RGB = {"white": (255, 244, 214), "yellow": (255, 205, 80), "green": (60, 255, 140),
             "red": (255, 50, 40), "papi_white": (255, 250, 235), "papi_red": (255, 40, 30)}


LIGHT_HEIGHT_M = 0.6   # elevated fixtures: high enough not to be swallowed by the noisy 3D mesh


def runway_light_set(L, W, z, approach="full", landing=True, tdz=True):
    """Simplified ICAO-style lights of one runway in its own coordinates (x along, y right, z up):
    edge (white, yellow in the last 600 m), threshold (green, with wing bars) and end (red) rows,
    centerline (white, red/white in the last 900 m, red in the last 300 m), approach lights and
    touchdown-zone barrettes. z(x) gives the surface height."""
    out = []
    add = lambda x, y, color, kind: out.append(dict(x=round(float(x), 2), y=round(float(y), 2),
                                                    z=round(z(x) + LIGHT_HEIGHT_M, 3), color=color, kind=kind))
    for x in list(np.arange(0.0, L, 60.0)) + [L]:                    # edge lights
        for side in (-1, 1):
            add(x, side * (W / 2 + 0.5), "yellow" if L - x < 600 else "white", "edge")
    for y in np.arange(-W / 2, W / 2 + 0.01, 3.0):                   # threshold (green) and runway end (red)
        add(-0.5, y, "green", "threshold")
        add(L + 0.5, y, "red", "end")
    if approach == "full":                                           # threshold wing bars
        for side in (-1, 1):
            for k in range(5):
                add(-0.5, side * (W / 2 + 3.0 + 3.0 * k), "green", "threshold")
    for k, x in enumerate(np.arange(7.5, L, 15.0)):                  # centerline
        d = L - x
        add(x, 0.0, "red" if d < 300 or (d < 900 and k % 2) else "white", "centerline")
    if approach != "none":
        far = 900 if approach == "full" else 420
        for x in np.arange(-30.0, -far - 0.1, -30.0):                # approach centerline barrettes
            for y in (-2.0, -1.0, 0.0, 1.0, 2.0):
                add(x, y, "white", "approach")
        cross = 15.0 if approach == "full" else 9.0
        for y in np.arange(-cross, cross + 0.01, 1.5):               # crossbar at 300 m
            if abs(y) > 2.5:
                add(-300.0, y, "white", "approach")
        if approach == "full":
            for x in np.arange(-30.0, -270.1, -30.0):                # red side rows (first 300 m)
                for side in (-1, 1):
                    for y in (6.5, 8.0, 9.5):
                        add(x, side * y, "red", "approach")
    if tdz:
        for x in np.arange(60.0, min(900.0, L / 2) + 0.1, 30.0):     # touchdown zone barrettes
            for side in (-1, 1):
                for y in (0.0, 1.5, 3.0):
                    add(x, side * (W / 6 + y), "white", "tdz")
    return out


def papi_sides(sc):
    v = sc.get("papi", "left")
    if v is True:
        return ["left"]
    if not v or v == "none":
        return []
    return ["left", "right"] if v == "both" else [str(v)]


def papi_units(cfg, rw, sides, x=None, offsets=None):
    """4 PAPI units per side at x (default: aim point). On each side the unit nearest the runway has the
    highest angle. offsets: distance of the inner unit from the runway edge, per side."""
    W, gs = rw["width_m"], cfg["trajectory"]["glide_slope_deg"]
    x = cfg["trajectory"]["aim_point_m"] if x is None else x
    out = []
    for side in sides:
        sgn = -1 if side == "left" else 1
        inner = W / 2 + (offsets or {}).get(side, 15.0)
        for k, da in enumerate((0.5, 1 / 6, -1 / 6, -0.5)):
            out.append(dict(x=round(float(x), 2), y=round(sgn * (inner + 9 * k), 2),
                            z=round(float(runway_surface_up(np.array(x), rw)) + LIGHT_HEIGHT_M, 3),
                            color="papi_white", kind="papi", angle_deg=round(gs + da, 4)))
    return out


def runway_lights(cfg, rw, osm_papi=None, skip_runway=False):
    """Lights of the landing runway, built from its corners, in runway coordinates:
    list of {"x" (m past the threshold), "y" (m right of the centerline), "z" (m up), "color", "kind"}.
    PAPI units carry "angle_deg": white when seen from above that angle, red below.
    osm_papi: PAPI units already placed from OpenStreetMap (used instead of the configured ones)."""
    sc = cfg.get("scene", {})
    if sc.get("lights", "auto") == "off" or sc.get("airport_lights", "generated") == "none":
        return []
    surf = lambda x: float(runway_surface_up(np.array(x), rw)) if x >= 0 else 0.0
    app = sc.get("approach_lights", "full")
    out = [] if skip_runway else runway_light_set(rw["length_m"], rw["width_m"], surf, approach=app, tdz=app == "full")
    out += osm_papi if osm_papi else papi_units(cfg, rw, papi_sides(sc))
    return out


# =============================================================================
# Environment lighting (env_lights.py: OpenStreetMap + NASA Black Marble)
# =============================================================================
_ENV_MEMO = {}


def plan_environment(cfg, rw, frame=None, download=True, lightmap=True):
    """City, street and OSM airport lights (see env_lights.py), or None when no source is enabled.
    Without download only cached data is used (the studio previews never hit the network)."""
    sc = cfg.get("scene", {})
    env = sc.get("environment") or {}
    if sc.get("lights", "auto") == "off" or not (env.get("osm") or env.get("night_lights")
                                                 or sc.get("airport_lights") == "osm"):
        return None
    import env_lights
    key = json.dumps([rw["thr_lat"], rw["thr_lon"], rw["heading_true_deg"], rw["length_m"], rw["width_m"], sc,
                      cfg["trajectory"]["seed"], cfg["trajectory"]["glide_slope_deg"], cfg["trajectory"]["aim_point_m"],
                      lightmap], sort_keys=True, default=str)
    if not download and key in _ENV_MEMO:
        return _ENV_MEMO[key]
    papi_fn = lambda sides, x, offs: papi_units(cfg, rw, sides, x, offs)
    res = env_lights.build_environment(cfg, rw, frame, runway_light_set, papi_fn, download=download, lightmap=lightmap)
    if not download and res.get("points") is not None:
        _ENV_MEMO.clear()
        _ENV_MEMO[key] = res
    return res


def airport_lights_for(cfg, rw, env):
    """Lights of the landing runway (+ PAPI), honouring OSM when it already maps that runway's lights."""
    env = env or {}
    summ = env.get("summary", {}).get("airport", {})
    return runway_lights(cfg, rw, osm_papi=env.get("osm_papi"), skip_runway=bool(summ.get("landing_mapped")))


def env_points_enu(env):
    """Environment points in the threshold ENU frame (ground assumed at the threshold elevation,
    following the Earth curvature), with RGB and size; None when there are none."""
    pts = (env or {}).get("points")
    if not pts or not len(pts["h"]):
        return None
    x, y = pts["x"].astype(float), pts["y"].astype(float)
    z = pts["h"] - (x * x + y * y) / (2 * 6371000.0)
    return np.stack([x, y, z], 1), pts["rgb"], pts["size"]


def project_env(env_pts, ac, pose, cam, K, w, h):
    """Visible environment points for one pose: u, v, depth, rgb, size (vectorised)."""
    xyz, rgb, size = env_pts
    xc = camera_coords(xyz, ac, pose["hdg"], pose["pitch"], pose["roll"], cam)
    z = xc[:, 2]
    ok = z > 1.0
    with np.errstate(divide="ignore", invalid="ignore"):
        u = K[0, 0] * xc[:, 0] / z + K[0, 2]
        v = K[1, 1] * xc[:, 1] / z + K[1, 2]
    ok &= (u >= 0) & (u < w) & (v >= 0) & (v < h)
    return u[ok], v[ok], z[ok], rgb[ok], size[ok]


def lights_enu(lights, rw):
    fwd, right, up = runway_axes(rw["heading_true_deg"])
    return np.array([l["x"] * fwd + l["y"] * right + l["z"] * up for l in lights]) if lights else np.zeros((0, 3))


def papi_color(light, cam_enu, light_enu):
    d = cam_enu - light_enu
    ang = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
    return "papi_white" if ang >= light["angle_deg"] else "papi_red"


def project_lights(lights, L_enu, ac, pose, cam, K, w, h):
    """Visible lights in pixels for one pose: [[u, v, color, radius_px], ...]."""
    if not lights:
        return []
    xc = camera_coords(L_enu, ac, pose["hdg"], pose["pitch"], pose["roll"], cam)
    cam_ned, _ = camera_pose(ac, pose["hdg"], pose["pitch"], pose["roll"], cam)
    cam_enu = np.array([cam_ned[1], cam_ned[0], -cam_ned[2]])
    out = []
    for l, p, q in zip(lights, xc, L_enu):
        if p[2] < 1.0:
            continue
        u, v = K[0, 0] * p[0] / p[2] + K[0, 2], K[1, 1] * p[1] / p[2] + K[1, 2]
        if not (-5 <= u <= w + 5 and -5 <= v <= h + 5):
            continue
        color = papi_color(l, cam_enu, q) if l["kind"] == "papi" else l["color"]
        rad = min(4.0, max(0.8, 2.5 * K[0, 0] / 1000 * 60 / p[2] ** 0.75))
        out.append([round(float(u), 1), round(float(v), 1), color, round(float(rad), 2)])
    return out


def draw_scene_background(img, pose, cfg, frame, scene, lights, L_enu, K, env_pts=None):
    """Sky/ground split by the horizon with the time-of-day colors, plus runway lights (BGR image)."""
    import cv2
    h, w = img.shape[:2]
    pal = scene["palette"]
    bgr = lambda c: tuple(int(v) for v in c[::-1])
    ac = frame.to_enu(pose["lat"], pose["lon"], pose["alt_m"])
    _, R_wc = camera_pose(ac, pose["hdg"], pose["pitch"], pose["roll"], cfg["camera"])
    img[:] = bgr(pal["ground"])
    hz = _horizon(pose["hdg"], R_wc, K)
    if hz and hz["sky"]:
        (x1, y1), (x2, y2) = hz["p1"], hz["p2"]
        a, b = y1 - y2, x2 - x1
        c = -(a * x1 + b * y1)
        if a * hz["sky"][0] + b * hz["sky"][1] + c < 0:
            a, b, c = -a, -b, -c
        n = max(math.hypot(a, b), 1e-9)
        a, b, c = a / n, b / n, c / n                                     # a*x + b*y + c = px above the horizon
        rect = [np.array(q, float) for q in ((0, 0), (w, 0), (w, h), (0, h))]
        top, hor = np.array(pal["sky_top"], float), np.array(pal["sky_horizon"], float)
        bands, span = 24, 0.6 * h
        for k in range(bands + 1):                                        # gradient as bands parallel to the horizon
            d0 = span * k / bands
            poly = _clip_poly(rect, lambda q: a * q[0] + b * q[1] + c >= d0,
                              lambda p0, p1: p0 + (p1 - p0) * ((d0 - (a * p0[0] + b * p0[1] + c))
                                                               / ((a * p1[0] + b * p1[1] + c) - (a * p0[0] + b * p0[1] + c))))
            if len(poly) >= 3:
                col = hor + (top - hor) * min(1.0, (k + 0.5) / bands)
                cv2.fillPoly(img, [np.round(np.array(poly)).astype(np.int32)], bgr(col))
    if scene["lights_on"] and env_pts is not None:
        u, v, z, rgb, size = project_env(env_pts, ac, pose, cfg["camera"], K, w, h)
        far = z > 400                                  # far lights: one pixel each
        ui, vi = u[far].astype(int), v[far].astype(int)
        img[vi, ui] = np.maximum(img[vi, ui], rgb[far][:, ::-1])
        for uu, vv, zz, cc, ss in zip(u[~far], v[~far], z[~far], rgb[~far], size[~far]):
            cv2.circle(img, (int(uu), int(vv)), max(1, int(round(ss * min(3.0, 250 / zz)))), tuple(int(c) for c in cc[::-1]), -1, cv2.LINE_AA)
    if scene["lights_on"]:
        k = scene.get("light_intensity", 1.0)
        for u, v, color, rad in project_lights(lights, L_enu, ac, pose, cfg["camera"], K, w, h):
            cv2.circle(img, (int(round(u)), int(round(v))), max(1, int(round(rad * k))), bgr(LIGHT_RGB[color]), -1, cv2.LINE_AA)


# =============================================================================
# Labels
# =============================================================================
LABEL_FIELDS = (
    ["frame", "file", "t_s", "phase", "lat", "lon", "alt_msl_m", "hdg_true_deg", "pitch_deg", "roll_deg",
     "dist_to_thr_m", "lateral_dev_m", "height_above_thr_m", "height_above_rwy_m", "glide_dev_m"]
    + [f"{c}{k}" for k in range(1, 5) for c in ("u", "v")]
    + ["all_corners_visible", "bbox_x1", "bbox_y1", "bbox_x2", "bbox_y2", "visible_poly", "keypoint"]
)


def make_label(pose, fname, cfg, frame, corners, K, w, h):
    tr, rw = cfg["trajectory"], cfg["runway"]
    ac = frame.to_enu(pose["lat"], pose["lon"], pose["alt_m"])
    fwd, right, _ = runway_axes(rw["heading_true_deg"])
    x = float(ac @ fwd)                       # meters past the threshold (negative = before)
    tg, x_f, x_td = flight_profile(cfg)
    phase = "approach" if x < x_f else ("flare" if x < x_td else "rollout")
    h_rwy = float(ac[2] - runway_surface_up(np.array(x), rw))

    xc = camera_coords(corners, ac, pose["hdg"], pose["pitch"], pose["roll"], cfg["camera"])
    z = xc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        uv = np.stack([K[0, 0] * xc[:, 0] / z + K[0, 2], K[1, 1] * xc[:, 1] / z + K[1, 2]], 1)
    front = z > 0.5
    inside = bool(np.all(front) and np.all((uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)))
    poly = visible_polygon(xc, K, w, h)

    row = {
        "frame": pose["i"], "file": fname, "t_s": round(pose["t"], 4), "phase": phase,
        "lat": f"{pose['lat']:.8f}", "lon": f"{pose['lon']:.8f}", "alt_msl_m": round(pose["alt_m"], 3),
        "hdg_true_deg": round(pose["hdg"], 4), "pitch_deg": round(pose["pitch"], 4),
        "roll_deg": round(pose["roll"], 4),
        "dist_to_thr_m": round(-x, 2), "lateral_dev_m": round(float(ac @ right), 3),
        "height_above_thr_m": round(float(ac[2]), 3), "height_above_rwy_m": round(h_rwy, 3),
        "glide_dev_m": round(float(ac[2] - (tr["eye_height_m"] + (tr["aim_point_m"] - x) * tg)), 3)
                       if phase == "approach" else "",
        "all_corners_visible": int(inside), "keypoint": pose.get("keypoint", ""),
    }
    # Corners: given for those in front of the camera (they may fall outside the image)
    for k in range(4):
        row[f"u{k+1}"] = round(float(uv[k, 0]), 2) if front[k] else ""
        row[f"v{k+1}"] = round(float(uv[k, 1]), 2) if front[k] else ""
    if poly:
        P = np.array(poly)
        x1, y1 = P.min(0)
        x2, y2 = P.max(0)
        row.update(bbox_x1=round(float(x1), 1), bbox_y1=round(float(y1), 1),
                   bbox_x2=round(float(x2), 1), bbox_y2=round(float(y2), 1),
                   visible_poly=";".join(f"{p[0]:.1f} {p[1]:.1f}" for p in P))
    else:
        row.update(bbox_x1="", bbox_y1="", bbox_x2="", bbox_y2="", visible_poly="")
    return row


def keypoint_report(cfg, labels):
    """Keypoints with the frame that reaches each one and the deviations actually reached there."""
    out = []
    for k in keypoint_list(cfg):
        r = next((r for r in labels if r.get("keypoint") == k["name"]), None)
        out.append(dict(k, x=round(k["x"], 2), frame=r["frame"] if r else None,
                        reached_lateral_m=float(r["lateral_dev_m"]) if r else None,
                        reached_vertical_m=float(r["glide_dev_m"]) if r and r["glide_dev_m"] != "" else None))
    return out


def write_meta(out, cfg, frame, corners, K, w, h, env=None, keypoints=None):
    scene = scene_info(cfg)
    if env:
        scene["environment"] = {"sources": env.get("credits", []), "summary": env.get("summary", {})}
    meta = {
        "image_size": [w, h], "K": K.tolist(),
        "runway_corners_llh": [list(frame.to_llh(c)) for c in corners],
        "corner_order": ["threshold_left", "threshold_right", "far_right", "far_left"],
        "conventions": {
            "heading": "true, clockwise from north",
            "pitch": "+ nose up", "roll": "+ right wing down",
            "pixels": "origin top-left, u to the right, v downwards",
        },
        "scene": scene,
        "keypoints": keypoints or [],
        "config": cfg,
    }
    (out / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")


# =============================================================================
# Simulation summary (used by studio.py to draw the trajectory; writes nothing)
# =============================================================================
def _image_point(d_ned, R_wc, K):
    """Pixel of a direction (vanishing point) or None if it is behind the camera."""
    c = (np.asarray(d_ned, float) @ R_wc)[[1, 2, 0]]
    if c[2] <= 1e-6:
        return None
    return [round(float(K[0, 0] * c[0] / c[2] + K[0, 2]), 1), round(float(K[1, 1] * c[1] / c[2] + K[1, 2]), 1)]


def _horizon(hdg, R_wc, K):
    """Two points of the horizon line and one point on the sky side, in pixels."""
    def d(az, el=0.0):
        a, e = math.radians(az), math.radians(el)
        return [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), -math.sin(e)]   # NED
    pts = [q for q in (_image_point(d(hdg + da), R_wc, K) for da in (-60, -30, 0, 30, 60)) if q]
    if len(pts) < 2:
        return None
    sky = _image_point(d(hdg, 10.0), R_wc, K)
    return {"p1": pts[0], "p2": pts[-1], "sky": sky}


def simulate(cfg, max_points=900):
    """Plans the trajectory and labels in memory and returns a JSON-friendly summary:
    sampled frames (pose, phase, projected corners), the noise-free profile, key points and
    the runway outline in runway coordinates (x along the centerline, y to the right)."""
    cfg = json.loads(json.dumps(cfg))
    warnings = []
    rw = derive_runway_from_corners(cfg["runway"], warnings)
    tr, cam = cfg["trajectory"], cfg["camera"]
    frame = LocalFrame(rw["thr_lat"], rw["thr_lon"], rw["thr_alt_m"])
    corners = runway_corners_enu(rw, frame)
    traj = make_trajectory(cfg, frame)
    w, h = cam["plan_width"], cam["plan_height"]
    K = intrinsics(w, h, cam["hfov_deg"])
    tg, x_f, x_td = flight_profile(cfg)
    x0 = -tr["start_dist_m"]
    x_end = x_td + max(tr["rollout_m"], 0.0)
    fwd, right, _ = runway_axes(rw["heading_true_deg"])

    if x_f <= x0:
        warnings.append("The flare starts before the start point: increase start_dist_m "
                        "or lower flare_height_m.")
    if tr["flare_float_m"] <= 0:
        warnings.append("flare_float_m should be positive (touchdown after the aim point).")

    n = len(traj)
    step = max(1, math.ceil(n / max_points))
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    samples, visible = [], 0
    for i in idx:
        p = traj[i]
        lab = make_label(p, "", cfg, frame, corners, K, w, h)
        ac = frame.to_enu(p["lat"], p["lon"], p["alt_m"])
        _, R_wc = camera_pose(ac, p["hdg"], p["pitch"], p["roll"], cam)
        visible += lab["all_corners_visible"]
        samples.append({
            "i": p["i"], "t": round(p["t"], 3), "x": round(p["x"], 2), "v": round(p["v"], 2),
            "y": lab["lateral_dev_m"], "h": lab["height_above_rwy_m"], "alt": lab["alt_msl_m"],
            "hdg": lab["hdg_true_deg"], "pitch": lab["pitch_deg"], "roll": lab["roll_deg"],
            "crab": round((p["hdg"] - rw["heading_true_deg"] + 180) % 360 - 180, 4),
            "phase": lab["phase"], "glide_dev": lab["glide_dev_m"],
            "uv": [[lab[f"u{k}"], lab[f"v{k}"]] if lab[f"u{k}"] != "" else None for k in range(1, 5)],
            "poly": [[float(a) for a in q.split()] for q in lab["visible_poly"].split(";")]
                    if lab["visible_poly"] else [],
            "horizon": _horizon(p["hdg"], R_wc, K),
        })

    xg = np.linspace(x0, x_end, 400)
    taper = _smoothstep((x_td - xg) / (x_td - x0))
    phases = {}
    for ph in ("approach", "flare", "rollout"):
        ts = [s_["t"] for s_ in samples if s_["phase"] == ph]
        phases[ph] = round(max(ts) - min(ts), 2) if ts else 0.0
    fps = tr["fps"] / tr["frame_step"]
    return {
        "samples": samples,
        "profile": {
            "x": [round(float(v), 2) for v in xg],
            "h": [round(float(v), 3) for v in height_profile(xg, cfg)],
            "v_env": [round(float(v), 3) for v in tr["vertical_dev_m"] * taper],
            "l_env": [round(float(v), 3) for v in tr["lateral_dev_m"] * taper],
        },
        "keys": {"start": x0, "flare": round(x_f, 2), "aim": tr["aim_point_m"], "touchdown": round(x_td, 2),
                 "end": round(x_end, 2), "eye": tr["eye_height_m"], "glide_slope_deg": tr["glide_slope_deg"]},
        "runway": {
            "name": rw.get("name", ""), "heading_true_deg": round(rw["heading_true_deg"], 3),
            "length_m": round(rw["length_m"], 2), "width_m": round(rw["width_m"], 2),
            "far_end_delta_alt_m": round(rw["far_end_delta_alt_m"], 3),
            "thr": [rw["thr_lat"], rw["thr_lon"], rw["thr_alt_m"]],
            "from_corners": bool(rw.get("corners_llh")),
            "corners_xy": [[round(float(c @ fwd), 2), round(float(c @ right), 2)] for c in corners],
        },
        "image": {"width": w, "height": h, "hfov_deg": cam["hfov_deg"]},
        "scene": scene_info(cfg, rw),
        "keypoints": _keypoints_for_sim(cfg, traj, warnings),
        "lights_xy": _lights_layout(cfg, rw),
        "summary": {"frames": n, "duration_s": round(n / fps, 2), "fps": fps,
                    "visible_pct": round(100.0 * visible / len(samples), 1), "phases_s": phases},
        "warnings": warnings,
    }


def _keypoints_for_sim(cfg, traj, warnings):
    tr = cfg["trajectory"]
    _, x_f, x_td = flight_profile(cfg)
    x0 = -tr["start_dist_m"]
    out = []
    for k in keypoint_list(cfg):
        taper = float(_smoothstep(np.array((x_td - k["x"]) / (x_td - x0))))
        out.append({"name": k["name"], "x": round(k["x"], 2), "dist_m": round(k["dist_m"], 1),
                    "vertical_m": k["vertical_m"], "lateral_m": k["lateral_m"],
                    "frame": next((p["i"] for p in traj if p.get("keypoint") == k["name"]), None)})
        if abs(k["vertical_m"]) > tr["vertical_dev_m"] * taper + 0.01 or abs(k["lateral_m"]) > tr["lateral_dev_m"] * taper + 0.01:
            warnings.append(f"Keypoint {k['name']} is outside the deviation cone "
                            f"(±{tr['vertical_dev_m'] * taper:.1f} m vertical, ±{tr['lateral_dev_m'] * taper:.1f} m lateral there).")
    return out


def _lights_layout(cfg, rw):
    """Lights for the studio's runway schematic, in runway coordinates: [x, y, colour]."""
    env = plan_environment(cfg, rw, download=False, lightmap=False)
    out = [[l["x"], l["y"], l["color"]] for l in airport_lights_for(cfg, rw, env)]
    pts = (env or {}).get("points")
    if pts is not None and len(pts["h"]):
        fwd, right, _ = runway_axes(rw["heading_true_deg"])
        idx = np.flatnonzero(pts["airport"])[:8000]
        for k in idx:
            q = np.array([pts["x"][k], pts["y"][k], 0.0])
            out.append([round(float(q @ fwd), 1), round(float(q @ right), 1), "#%02x%02x%02x" % tuple(int(c) for c in pts["rgb"][k])])
    return out


def frame_detail(cfg, i):
    """Projected runway lights (pixels, with PAPI colors) for frame i of the planned trajectory."""
    cfg = json.loads(json.dumps(cfg))
    rw = derive_runway_from_corners(cfg["runway"])
    frame = LocalFrame(rw["thr_lat"], rw["thr_lon"], rw["thr_alt_m"])
    traj = make_trajectory(cfg, frame)
    p = traj[max(0, min(int(i), len(traj) - 1))]
    cam = cfg["camera"]
    w, h = cam["plan_width"], cam["plan_height"]
    K = intrinsics(w, h, cam["hfov_deg"])
    env = plan_environment(cfg, rw, download=False, lightmap=False)
    lights = airport_lights_for(cfg, rw, env)
    ac = frame.to_enu(p["lat"], p["lon"], p["alt_m"])
    out = {"i": p["i"], "lights": project_lights(lights, lights_enu(lights, rw), ac, p, cam, K, w, h), "env": None}
    env_pts = env_points_enu(env)
    if env_pts is not None:                          # compact: palette of colours + index per point
        u, v, z, rgb, size = project_env(env_pts, ac, p, cam, K, w, h)
        if len(u) > 12000:
            sel = np.argsort(z)[:12000]
            u, v, z, rgb = u[sel], v[sel], z[sel], rgb[sel]
        pal, idx = np.unique(rgb, axis=0, return_inverse=True)
        out["env"] = {"palette": ["#%02x%02x%02x" % tuple(int(c) for c in q) for q in pal],
                      "u": np.round(u, 1).tolist(), "v": np.round(v, 1).tolist(), "c": idx.ravel().tolist(),
                      "near": (z < 400).tolist()}
    return out


def sun_presets(cfg):
    """UTC times on the configured date for the studio's Day / Golden hour / Twilight / Dusk / Night buttons."""
    rw = derive_runway_from_corners(json.loads(json.dumps(cfg["runway"])))
    day = parse_utc(cfg.get("scene", {}).get("time_utc", CONFIG["scene"]["time_utc"]))
    lat, lon = rw["thr_lat"], rw["thr_lon"]
    noon = time_for_sun_elevation(lat, lon, day, 90, evening=False)   # closest to the highest sun
    return {
        "day": format_utc(noon - dt.timedelta(hours=2)),
        "golden": format_utc(time_for_sun_elevation(lat, lon, day, 4.0)),
        "twilight": format_utc(time_for_sun_elevation(lat, lon, day, -3.0)),
        "dusk": format_utc(time_for_sun_elevation(lat, lon, day, -9.0)),
        "night": format_utc(time_for_sun_elevation(lat, lon, day, -18.0)),
    }


# =============================================================================
# SimConnect
# =============================================================================
class Sim:
    def __init__(self, cfg):
        try:
            from SimConnect import SimConnect, AircraftRequests, AircraftEvents
        except ImportError:
            sys.exit("Missing library: pip install SimConnect   (64-bit Python, Windows)")
        self.c = cfg["sim"]
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=0)
        self.ae = AircraftEvents(self.sm)

    def _ang_out(self, deg):
        return math.radians(deg) if self.c["angles_in_radians"] else deg

    def _ang_in(self, v):
        return math.degrees(v) if self.c["angles_in_radians"] else v

    def event(self, name):
        ev = self.ae.find(name)
        if ev is None:
            print(f"[warning] event {name} not available")
        else:
            ev()

    def read_raw(self):
        g = self.aq.get
        return {k: g(k) for k in ("PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE",
                                  "PLANE_HEADING_DEGREES_TRUE", "PLANE_PITCH_DEGREES",
                                  "PLANE_BANK_DEGREES")}

    def read_pose(self):
        r = self.read_raw()
        return {
            "lat": float(r["PLANE_LATITUDE"]), "lon": float(r["PLANE_LONGITUDE"]),
            "alt_m": float(r["PLANE_ALTITUDE"]) * FT,
            "hdg": self._ang_in(float(r["PLANE_HEADING_DEGREES_TRUE"])) % 360,
            "pitch": self.c["pitch_sign"] * self._ang_in(float(r["PLANE_PITCH_DEGREES"])),
            "roll": self.c["bank_sign"] * self._ang_in(float(r["PLANE_BANK_DEGREES"])),
        }

    def set_pose(self, p):
        s = self.aq.set
        for _ in range(2):  # two passes so the sim does not "reset" any value
            s("PLANE_LATITUDE", p["lat"])
            s("PLANE_LONGITUDE", p["lon"])
            s("PLANE_ALTITUDE", p["alt_m"] / FT)
            s("PLANE_HEADING_DEGREES_TRUE", self._ang_out(p["hdg"]))
            s("PLANE_PITCH_DEGREES", self._ang_out(self.c["pitch_sign"] * p["pitch"]))
            s("PLANE_BANK_DEGREES", self._ang_out(self.c["bank_sign"] * p["roll"]))
            time.sleep(0.05)

    def close(self):
        try:
            self.sm.exit()
        except Exception:
            pass


def grab_screen(monitor):
    import mss
    with mss.mss() as sct:
        img = np.array(sct.grab(sct.monitors[monitor]))
    return img[:, :, :3].copy()  # BGRA -> BGR


# =============================================================================
# Modes
# =============================================================================
def mode_read(cfg, args):
    sim = Sim(cfg)
    print("Reading pose (Ctrl+C to exit). Bank right: converted 'roll' must be POSITIVE;"
          " nose up: 'pitch' POSITIVE.\n")
    try:
        while True:
            raw, p = sim.read_raw(), sim.read_pose()
            print(f"lat={p['lat']:.7f} lon={p['lon']:.7f} alt={p['alt_m']:.1f} m | "
                  f"hdg={p['hdg']:.2f} pitch={p['pitch']:+.2f} roll={p['roll']:+.2f}  "
                  f"(raw pitch={raw['PLANE_PITCH_DEGREES']:.4f} bank={raw['PLANE_BANK_DEGREES']:.4f})")
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        sim.close()


def _setup(cfg, out):
    rw = derive_runway_from_corners(cfg["runway"])
    frame = LocalFrame(rw["thr_lat"], rw["thr_lon"], rw["thr_alt_m"])
    corners = runway_corners_enu(rw, frame)
    traj = make_trajectory(cfg, frame)
    out.mkdir(parents=True, exist_ok=True)
    return frame, corners, traj


def mode_plan(cfg, args):
    out = Path(args.out)
    frame, corners, traj = _setup(cfg, out)
    w, h = cfg["camera"]["plan_width"], cfg["camera"]["plan_height"]
    K = intrinsics(w, h, cfg["camera"]["hfov_deg"])
    env = plan_environment(cfg, cfg["runway"], frame, download=True)
    labels = [make_label(p, f"frame_{p['i']:05d}.png", cfg, frame, corners, K, w, h) for p in traj]
    write_meta(out, cfg, frame, corners, K, w, h, env, keypoint_report(cfg, labels))
    with open(out / "labels_plan.csv", "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, LABEL_FIELDS)
        wr.writeheader()
        wr.writerows(labels)
    vis = sum(r["all_corners_visible"] for r in labels)
    print(f"{len(traj)} frames planned ({traj[-1]['t']:.1f} s of video), "
          f"full runway visible in {vis}. -> {out / 'labels_plan.csv'}")
    write_cesium_poses(out, cfg, frame, corners, traj, w, h, env)
    if args.preview:
        import cv2
        pdir = out / "preview"
        if pdir.exists():
            shutil.rmtree(pdir)
        pdir.mkdir()
        scene = scene_info(cfg)
        lights = airport_lights_for(cfg, cfg["runway"], env)
        L_enu = lights_enu(lights, cfg["runway"])
        env_pts = env_points_enu(env)
        for k, (r, pose) in enumerate(zip(labels, traj)):
            img = np.zeros((h, w, 3), np.uint8)
            draw_scene_background(img, pose, cfg, frame, scene, lights, L_enu, K, env_pts)
            _draw(img, r)
            cv2.imwrite(str(pdir / r["file"]), img)
            _progress(k + 1, len(labels), "preview")
        _encode(pdir, out / "preview.mp4", cfg["trajectory"]["fps"] // cfg["trajectory"]["frame_step"])


def write_cesium_poses(out, cfg, frame, corners, traj, w, h, env=None):
    """Exports for CesiumJS the camera ECEF position and direction/up vectors,
    computed with exactly the same rotation used for the label projection,
    plus the scene (time, sun, lighting palette), the runway lights and the environment lights."""
    lights = airport_lights_for(cfg, cfg["runway"], env)
    env_out = None
    for f in ("env_lights.bin", "env_lightmap.png", "env_lightmap.jpg"):
        if (out / f).exists():
            (out / f).unlink()
    if env and env.get("points") is not None and len(env["points"]["h"]):
        import env_lights
        rw = cfg["runway"]
        n = env_lights.write_points_bin(out / "env_lights.bin", env["points"])
        env_out = {"points": "env_lights.bin", "count": n, "record": "f4 dlat, f4 dlon, f4 height_agl, u1 rgb[3], u1 size*40",
                   "origin": [rw["thr_lat"], rw["thr_lon"], rw["thr_alt_m"]], "credits": env.get("credits", []),
                   "summary": env.get("summary", {})}
        if env.get("lightmap") is not None:
            import cv2
            cv2.imwrite(str(out / "env_lightmap.jpg"), env["lightmap"], [cv2.IMWRITE_JPEG_QUALITY, 92])
            env_out.update(lightmap="env_lightmap.jpg", extent_m=env["extent_m"])
        print(f"Environment lights: {n} points" + (", light map" if env.get("lightmap") is not None else "")
              + f" ({'; '.join(env.get('credits', []))})")
    def ned_vec_to_ecef(v):
        enu = np.array([v[1], v[0], -v[2]])
        return frame.R.T @ enu

    frames_out = []
    for p in traj:
        ac = frame.to_enu(p["lat"], p["lon"], p["alt_m"])
        cam_ned, R_wc = camera_pose(ac, p["hdg"], p["pitch"], p["roll"], cfg["camera"])
        cam_enu = np.array([cam_ned[1], cam_ned[0], -cam_ned[2]])
        pos = frame.ecef0 + frame.R.T @ cam_enu
        fwd = ned_vec_to_ecef(R_wc @ np.array([1.0, 0, 0]))
        up = ned_vec_to_ecef(-(R_wc @ np.array([0, 0, 1.0])))
        frames_out.append({"i": p["i"], "file": f"frame_{p['i']:05d}.png", "t": round(p["t"], 4),
                           "pos": [round(float(x), 4) for x in pos],
                           "dir": [round(float(x), 9) for x in fwd],
                           "up": [round(float(x), 9) for x in up]})
    data = {
        "width": w, "height": h, "hfov_deg": cfg["camera"]["hfov_deg"],
        "runway_corners_ecef": [list(map(float, frame.ecef0 + frame.R.T @ c)) for c in corners],
        "scene": scene_info(cfg),
        "env": env_out,
        "lights": [dict({k: v for k, v in l.items() if k in ("color", "kind", "angle_deg")},
                        pos=[round(float(x), 3) for x in frame.ecef0 + frame.R.T @ q],
                        up=[round(float(x), 6) for x in frame.R.T @ np.array([0.0, 0.0, 1.0])])
                   for l, q in zip(lights, lights_enu(lights, cfg["runway"]))],
        "frames": frames_out,
    }
    (out / "cesium_poses.json").write_text(json.dumps(data), encoding="utf-8")
    print(f"CesiumJS poses -> {out / 'cesium_poses.json'}")


def mode_capture(cfg, args):
    import cv2
    out = Path(args.out)
    frame, corners, traj = _setup(cfg, out)
    fdir = out / "frames"
    fdir.mkdir(exist_ok=True)
    lpath = out / "labels.csv"
    done = set()
    if args.resume and lpath.exists():
        with open(lpath, encoding="utf-8") as f:
            done = {int(r["frame"]) for r in csv.DictReader(f)}
    new_file = not lpath.exists() or not args.resume

    sim = Sim(cfg)
    sc = cfg["sim"]
    print("Switch to borderless fullscreen, hide the UI and lock the camera. Starting in 5 s...")
    time.sleep(5)
    sim.event("SLEW_ON")
    K = None
    t0 = time.time()
    try:
        with open(lpath, "w" if new_file else "a", newline="", encoding="utf-8") as f:
            wr = csv.DictWriter(f, LABEL_FIELDS)
            if new_file:
                wr.writeheader()
            first = True
            for p in traj:
                if p["i"] in done:
                    continue
                sim.set_pose(p)
                time.sleep(sc["settle_first_s"] if first else sc["settle_s"])
                img = grab_screen(sc["monitor"])
                real = sim.read_pose()
                real.update(i=p["i"], t=p["t"], keypoint=p.get("keypoint", ""))
                h, w = img.shape[:2]
                if K is None:
                    K = intrinsics(w, h, cfg["camera"]["hfov_deg"])
                    write_meta(out, cfg, frame, corners, K, w, h)
                fname = f"frame_{p['i']:05d}.png"
                cv2.imwrite(str(fdir / fname), img)
                wr.writerow(make_label(real, fname, cfg, frame, corners, K, w, h))
                f.flush()
                first = False
                if p["i"] % 50 == 0:
                    el = time.time() - t0
                    print(f"frame {p['i']}/{len(traj)}  ({el/60:.1f} min)")
    except KeyboardInterrupt:
        print("\nInterrupted. Resume with --resume.")
    finally:
        sim.close()
    print(f"Done -> {out}")


def _draw(img, r):
    import cv2
    if r.get("visible_poly"):
        pts = np.array([[float(v) for v in p.split()] for p in r["visible_poly"].split(";")])
        over = img.copy()
        cv2.fillPoly(over, [np.round(pts).astype(np.int32)], (0, 255, 0), cv2.LINE_AA)
        cv2.addWeighted(over, 0.18, img, 0.82, 0, dst=img)
        cv2.polylines(img, [np.round(pts).astype(np.int32)], True, (0, 255, 0), 2, cv2.LINE_AA)
    hh, ww = img.shape[:2]
    for k in range(1, 5):
        if r[f"u{k}"] == "":
            continue
        x, y = float(r[f"u{k}"]), float(r[f"v{k}"])
        if 0 <= x < ww and 0 <= y < hh:
            cv2.circle(img, (int(round(x)), int(round(y))), 4, (0, 0, 255), -1, cv2.LINE_AA)
            cv2.putText(img, str(k), (int(x) + 6, int(y) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 0, 255), 1, cv2.LINE_AA)
    gd = f"  gs={float(r['glide_dev_m']):+.1f} m" if r.get("glide_dev_m") not in ("", None) else ""
    txt = (f"{r.get('phase', '')}  d={float(r['dist_to_thr_m']):.0f} m  "
           f"h={float(r['height_above_rwy_m']):.1f} m  lat={float(r['lateral_dev_m']):+.1f} m{gd}")
    cv2.putText(img, txt, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)


def mode_overlay(cfg, args):
    import cv2
    out = Path(args.out)
    odir = out / f"{args.frames}_overlay"
    odir.mkdir(exist_ok=True)
    with open(out / args.labels, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    n = 0
    for k, r in enumerate(rows):
        _progress(k + 1, len(rows), "overlay")
        fp = out / args.frames / r["file"]
        img = cv2.imread(str(fp)) if fp.exists() else None
        if img is None:
            continue
        _draw(img, r)
        cv2.imwrite(str(odir / r["file"]), img)
        n += 1
    print(f"{n} frames with overlay -> {odir}")


def _progress(k, n, what):
    """Machine-readable progress line for studio.py (only when APPROACH_GEN_PROGRESS=1);
    printed about 100 times per task."""
    if os.environ.get("APPROACH_GEN_PROGRESS") != "1":
        return
    if k == n or k % max(1, n // 100) == 0:
        print(f"progress {k}/{n} {what}", flush=True)


def _encode(src_dir, dst, fps):
    files = sorted(src_dir.glob("frame_*.png"))
    if not files:
        sys.exit(f"No frames in {src_dir}")
    if shutil.which("ffmpeg"):
        subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "warning", "-y", "-framerate", str(fps), "-pattern_type", "sequence",
                        "-start_number", files[0].stem.split("_")[1].lstrip("0") or "0",
                        "-i", str(src_dir / "frame_%05d.png"),
                        "-c:v", "libx264", "-preset", "veryfast", "-crf", "18",
                        "-pix_fmt", "yuv420p", str(dst)], check=True)
    else:
        import cv2
        first = cv2.imread(str(files[0]))
        h, w = first.shape[:2]
        vw = cv2.VideoWriter(str(dst), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
        for k, p in enumerate(files):
            vw.write(cv2.imread(str(p)))
            _progress(k + 1, len(files), "encode")
        vw.release()
    print(f"Video -> {dst}")


def mode_video(cfg, args):
    out = Path(args.out)
    name = f"{args.frames}_overlay" if args.overlay else args.frames
    fps = cfg["trajectory"]["fps"] // cfg["trajectory"]["frame_step"]
    _encode(out / name, out / f"{name}.mp4", max(fps, 1))


# =============================================================================
def _merge(base, over):
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v


def load_config(path=None, seed=None, override=None):
    """Default CONFIG merged with a JSON file and/or a dict of overrides (same keys)."""
    cfg = json.loads(json.dumps(CONFIG))
    if path:
        _merge(cfg, json.loads(Path(path).read_text(encoding="utf-8")))
    if override:
        _merge(cfg, json.loads(json.dumps(override)))
    if seed is not None:
        cfg["trajectory"]["seed"] = seed
    return cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["read", "plan", "capture", "overlay", "video"])
    ap.add_argument("--out", default="runs/run_01")
    ap.add_argument("--config", help="JSON with the CONFIG keys to override")
    ap.add_argument("--seed", type=int, help="trajectory random seed")
    ap.add_argument("--preview", action="store_true", help="(plan) generate a schematic preview video")
    ap.add_argument("--resume", action="store_true", help="(capture) resume an interrupted capture")
    ap.add_argument("--overlay", action="store_true", help="(video) use the overlay frames")
    ap.add_argument("--frames", default="frames",
                    help="(overlay/video) frames folder: frames (MSFS) or cesium_frames (CesiumJS)")
    ap.add_argument("--labels", default="labels.csv",
                    help="(overlay) labels file: labels.csv (MSFS) or labels_plan.csv (CesiumJS)")
    args = ap.parse_args()

    cfg = load_config(args.config, args.seed)

    {"read": mode_read, "plan": mode_plan, "capture": mode_capture,
     "overlay": mode_overlay, "video": mode_video}[args.mode](cfg, args)


if __name__ == "__main__":
    main()

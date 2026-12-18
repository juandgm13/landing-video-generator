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
        "thr_alt_m": 609.0,         # threshold elevation, m MSL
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
    },
    # --- Camera (calibrate with overlay mode) ---
    "camera": {
        "hfov_deg": 60.0,               # actual horizontal FOV of the captured image
        "offset_body_m": [0.0, 0.0, 0.0],  # [forward, right, down] from the aircraft reference point
        "tilt_deg": 0.0,                # extra camera tilt (+ = up)
        "plan_width": 1920,             # image size, plan mode only
        "plan_height": 1080,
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
    return rows


# =============================================================================
# Labels
# =============================================================================
LABEL_FIELDS = (
    ["frame", "file", "t_s", "phase", "lat", "lon", "alt_msl_m", "hdg_true_deg", "pitch_deg", "roll_deg",
     "dist_to_thr_m", "lateral_dev_m", "height_above_thr_m", "height_above_rwy_m", "glide_dev_m"]
    + [f"{c}{k}" for k in range(1, 5) for c in ("u", "v")]
    + ["all_corners_visible", "bbox_x1", "bbox_y1", "bbox_x2", "bbox_y2", "visible_poly"]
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
        "all_corners_visible": int(inside),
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


def write_meta(out, cfg, frame, corners, K, w, h):
    meta = {
        "image_size": [w, h], "K": K.tolist(),
        "runway_corners_llh": [list(frame.to_llh(c)) for c in corners],
        "corner_order": ["threshold_left", "threshold_right", "far_right", "far_left"],
        "conventions": {
            "heading": "true, clockwise from north",
            "pitch": "+ nose up", "roll": "+ right wing down",
            "pixels": "origin top-left, u to the right, v downwards",
        },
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
        "summary": {"frames": n, "duration_s": round(n / fps, 2), "fps": fps,
                    "visible_pct": round(100.0 * visible / len(samples), 1), "phases_s": phases},
        "warnings": warnings,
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
    write_meta(out, cfg, frame, corners, K, w, h)
    labels = [make_label(p, f"frame_{p['i']:05d}.png", cfg, frame, corners, K, w, h) for p in traj]
    with open(out / "labels_plan.csv", "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, LABEL_FIELDS)
        wr.writeheader()
        wr.writerows(labels)
    vis = sum(r["all_corners_visible"] for r in labels)
    print(f"{len(traj)} frames planned ({traj[-1]['t']:.1f} s of video), "
          f"full runway visible in {vis}. -> {out / 'labels_plan.csv'}")
    write_cesium_poses(out, cfg, frame, corners, traj, w, h)
    if args.preview:
        import cv2
        pdir = out / "preview"
        if pdir.exists():
            shutil.rmtree(pdir)
        pdir.mkdir()
        for k, r in enumerate(labels):
            img = np.full((h, w, 3), (60, 45, 30), np.uint8)
            _draw(img, r)
            cv2.imwrite(str(pdir / r["file"]), img)
            _progress(k + 1, len(labels), "preview")
        _encode(pdir, out / "preview.mp4", cfg["trajectory"]["fps"] // cfg["trajectory"]["frame_step"])


def write_cesium_poses(out, cfg, frame, corners, traj, w, h):
    """Exports for CesiumJS the camera ECEF position and direction/up vectors,
    computed with exactly the same rotation used for the label projection."""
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
        frames_out.append({"i": p["i"], "file": f"frame_{p['i']:05d}.png",
                           "pos": [round(float(x), 4) for x in pos],
                           "dir": [round(float(x), 9) for x in fwd],
                           "up": [round(float(x), 9) for x in up]})
    data = {
        "width": w, "height": h, "hfov_deg": cfg["camera"]["hfov_deg"],
        "runway_corners_ecef": [list(map(float, frame.ecef0 + frame.R.T @ c)) for c in corners],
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
                real.update(i=p["i"], t=p["t"])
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

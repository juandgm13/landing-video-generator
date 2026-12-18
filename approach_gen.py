#!/usr/bin/env python3
"""
approach_gen.py
Vídeos sintéticos de aproximación a pista en MSFS 2024 con ground truth.
No depende de LARD.

Modos:
  leer      Lee la pose actual del avión (para sacar umbral, rumbo y signos de actitud).
  plan      Genera trayectoria + etiquetas + cesium_poses.json (para CesiumJS), sin simulador.
  capturar  Mueve el avión frame a frame, captura la pantalla y guarda pose REAL + etiquetas.
  overlay   Dibuja la pista proyectada sobre los frames (para calibrar FOV / offset de cámara).
  video     Monta los frames (o el overlay) en un MP4.

Ejemplos:
  python approach_gen.py leer
  python approach_gen.py plan --preview
  python approach_gen.py capturar --out runs/lemd_32l_01
  python approach_gen.py overlay  --out runs/lemd_32l_01
  python approach_gen.py video    --out runs/lemd_32l_01 --overlay
  CesiumJS:
  python approach_gen.py plan    --config prueba_cesium.json --out runs/cesium_01
  python serve_capture.py --run runs/cesium_01      (y abrir http://localhost:8000)
  python approach_gen.py overlay --out runs/cesium_01 --frames cesium_frames --labels labels_plan.csv
  python approach_gen.py video   --out runs/cesium_01 --frames cesium_frames --config prueba_cesium.json

Requisitos (Windows, Python 64 bits):
  pip install numpy opencv-python mss SimConnect
  (ffmpeg en el PATH es opcional; si no está, se usa OpenCV para el vídeo)
"""

import argparse
import csv
import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

# =============================================================================
# CONFIGURACIÓN  (edita esto o pasa --config mi_config.json con las mismas claves)
# =============================================================================
CONFIG = {
    # --- Pista (usa las coordenadas DEL SIMULADOR: modo "leer" con el avión en el umbral) ---
    "runway": {
        "name": "LEMD_32L",
        "thr_lat": 40.463000,       # centro del umbral, grados
        "thr_lon": -3.554000,
        "thr_alt_m": 609.0,         # elevación del umbral, m MSL
        "heading_true_deg": 321.0,  # rumbo verdadero de la pista
        "length_m": 4100.0,
        "width_m": 60.0,
        "far_end_delta_alt_m": 0.0, # desnivel del extremo opuesto respecto al umbral
        # Opcional: 4 esquinas exactas [[lat, lon, alt_m], ...] en orden
        # umbral-izq, umbral-der, fondo-der, fondo-izq. Si se rellena, sustituye a lo anterior.
        "corners_llh": None,
    },
    # --- Trayectoria ---
    "trajectory": {
        "start_dist_m": 7400.0,     # distancia de inicio antes del umbral (~4 NM)
        "glide_slope_deg": 3.0,
        "aim_point_m": 300.0,       # punto de visada tras el umbral
        "ground_speed_mps": 70.0,   # ~136 kt en aproximación
        "fps": 30,
        "frame_step": 1,            # 1 = todos los frames; 2 = la mitad, etc.
        "seed": 1,
        # Recogida (flare), toma y carrera por la pista
        "eye_height_m": 5.0,        # altura de la cámara sobre la pista con el avión en el suelo
        "flare_height_m": 12.0,     # altura sobre la pista a la que empieza la recogida
        "flare_float_m": 150.0,     # metros que "flota" tras el punto de visada antes de tocar
        "flare_pitch_deg": 5.0,     # actitud durante la recogida
        "ground_pitch_deg": 0.5,    # actitud con la rueda de morro en el suelo
        "derotation_m": 150.0,      # distancia para bajar el morro tras la toma
        "rollout_m": 500.0,         # metros de carrera por la pista tras la toma (0 = acaba en la toma)
        "rollout_end_speed_mps": 35.0,
        # Ruido suave (amplitud máxima; se anula al llegar a la toma)
        "lateral_dev_m": 40.0,
        "vertical_dev_m": 15.0,
        "crab_deg": 3.0,
        "pitch_mean_deg": 2.5,      # morro arriba típico en aproximación
        "pitch_var_deg": 1.0,
        "roll_deg": 3.0,
        "noise_period_s": [4.0, 40.0],  # periodos de las oscilaciones (más largos = más suave)
    },
    # --- Cámara (calibrar con el modo overlay) ---
    "camera": {
        "hfov_deg": 60.0,               # FOV horizontal real de la imagen capturada
        "offset_body_m": [0.0, 0.0, 0.0],  # [adelante, derecha, abajo] desde el punto de referencia del avión
        "tilt_deg": 0.0,                # inclinación extra de la cámara (+ = hacia arriba)
        "plan_width": 1920,             # tamaño de imagen solo para el modo plan
        "plan_height": 1080,
    },
    # --- Simulador ---
    "sim": {
        "monitor": 1,               # monitor de mss (1 = principal). Sim en pantalla completa sin bordes.
        "settle_first_s": 8.0,      # espera del primer frame (carga de escenario)
        "settle_s": 0.35,           # espera entre frames
        # Convenciones de SimConnect: verifícalas con el modo "leer"
        "angles_in_radians": True,  # Python-SimConnect devuelve actitud en radianes
        "pitch_sign": -1,           # en MSFS el morro arriba suele ser negativo
        "bank_sign": -1,            # comprobar: alabeo a la derecha debe salir POSITIVO en "convertido"
    },
}

FT = 0.3048

# =============================================================================
# Geodesia WGS84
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
    """Sistema ENU con origen en el centro del umbral."""

    def __init__(self, lat0, lon0, h0):
        self.o = (lat0, lon0, h0)
        self.ecef0 = geodetic_to_ecef(lat0, lon0, h0)
        self.R = enu_rotation(lat0, lon0)

    def to_enu(self, lat, lon, h):
        return self.R @ (geodetic_to_ecef(lat, lon, h) - self.ecef0)

    def to_llh(self, enu):
        return ecef_to_geodetic(*(self.ecef0 + self.R.T @ np.asarray(enu)))


# =============================================================================
# Pista y proyección
# =============================================================================
def runway_axes(hdg_deg):
    h = math.radians(hdg_deg)
    fwd = np.array([math.sin(h), math.cos(h), 0.0])    # ENU: dirección de aterrizaje
    right = np.array([math.cos(h), -math.sin(h), 0.0])
    up = np.array([0.0, 0.0, 1.0])
    return fwd, right, up


def normalize_corners(c):
    """Acepta las esquinas en varios formatos habituales y las devuelve como
    [[lat, lon, h], x4] con números. Si algo no cuadra, explica qué pasa."""
    orig = c
    # Se pegó el JSON completo de "Copiar JSON" dentro de corners_llh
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
            raise SystemExit(f"Esquina {k}: formato no reconocido -> {p!r}")
        if len(p) != 3 or any(v is None for v in p):
            raise SystemExit(f"Esquina {k}: hacen falta 3 valores [lat, lon, altura_m] y hay {p!r}. "
                             "Usa los que da el botón 'Copiar JSON' (incluyen la altura).")
        try:
            lat, lon, h = (float(str(v).strip()) for v in p)
        except ValueError:
            raise SystemExit(f"Esquina {k}: algún valor no es un número -> {p!r}. "
                             "Usa punto decimal (40.47), no coma (40,47).")
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise SystemExit(f"Esquina {k}: lat/lon fuera de rango -> {p!r} (¿están al revés?)")
        return [lat, lon, h]

    if not isinstance(c, (list, tuple)) or len(c) != 4:
        n = len(c) if isinstance(c, (list, tuple)) else "?"
        raise SystemExit(f"corners_llh debe ser una lista de 4 esquinas y tiene {n}.\n"
                         f"Valor leído: {json.dumps(orig, ensure_ascii=False)[:300]}")
    return [point(p, k + 1) for k, p in enumerate(c)]


def derive_runway_from_corners(rw):
    """Si hay 4 esquinas (umbral-izq, umbral-der, fondo-der, fondo-izq), calcula a partir de ellas
    el centro del umbral, el rumbo, la longitud, la anchura y el desnivel."""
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
    print(f"Pista desde esquinas: rumbo {rw['heading_true_deg']:.2f}°, "
          f"{rw['length_m']:.0f} x {rw['width_m']:.0f} m, desnivel {d[2]:+.1f} m")
    _, right, _ = runway_axes(rw["heading_true_deg"])
    if (e[1] - e[0]) @ right < 0:
        print("[aviso] Las esquinas 1 y 2 parecen invertidas (izquierda/derecha). "
              "Orden correcto mirando en el sentido del aterrizaje: umbral-izq, umbral-der, fondo-der, fondo-izq.")
    if rw["length_m"] < 300 or rw["width_m"] > 150 or rw["width_m"] < 10:
        print("[aviso] Las dimensiones no parecen de una pista: revisa el orden de las esquinas.")
    return rw


def runway_corners_enu(rw, frame):
    if rw.get("corners_llh"):
        return np.array([frame.to_enu(*c) for c in rw["corners_llh"]])
    fwd, right, up = runway_axes(rw["heading_true_deg"])
    w2, L, dz = rw["width_m"] / 2, rw["length_m"], rw["far_end_delta_alt_m"]
    return np.array([
        -w2 * right,                          # umbral izquierda
        +w2 * right,                          # umbral derecha
        L * fwd + w2 * right + dz * up,       # fondo derecha
        L * fwd - w2 * right + dz * up,       # fondo izquierda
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
    """Devuelve (posición de la cámara en NED local, rotación cámara->NED).
    Convención: rumbo verdadero horario, pitch + = morro arriba, roll + = ala derecha abajo."""
    R_wb = _rz(math.radians(hdg_deg)) @ _ry(math.radians(pitch_deg)) @ _rx(math.radians(roll_deg))
    R_wc = R_wb @ _ry(math.radians(cam["tilt_deg"]))
    cam_ned = enu_to_ned(ac_enu) + R_wb @ np.array(cam["offset_body_m"], float)
    return cam_ned, R_wc


def camera_coords(points_enu, ac_enu, hdg_deg, pitch_deg, roll_deg, cam):
    """Coordenadas en el sistema de la cámara (OpenCV: x derecha, y abajo, z adelante)."""
    cam_ned, R_wc = camera_pose(ac_enu, hdg_deg, pitch_deg, roll_deg, cam)
    rel = enu_to_ned(points_enu) - cam_ned
    body = rel @ R_wc                         # = (R_wc^T @ rel^T)^T
    return body[:, [1, 2, 0]]


def project(points_enu, ac_enu, hdg_deg, pitch_deg, roll_deg, cam, K):
    """Proyecta puntos ENU a píxeles (modelo pinhole, sin distorsión)."""
    xc = camera_coords(points_enu, ac_enu, hdg_deg, pitch_deg, roll_deg, cam)
    z = xc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = K[0, 0] * xc[:, 0] / z + K[0, 2]
        v = K[1, 1] * xc[:, 1] / z + K[1, 2]
    return np.stack([u, v], 1), z


def _clip_poly(poly, inside, intersect):
    """Sutherland–Hodgman contra un semiplano."""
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
    """Parte visible del polígono de la pista en píxeles: recorta por el plano cercano
    (esquinas detrás de la cámara) y por los bordes de la imagen."""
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
# Trayectoria
# =============================================================================
def smooth_noise(t, rng, n_comp=4, pmin=4.0, pmax=40.0):
    """Suma de senoides con fases aleatorias, normalizada a [-1, 1]."""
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
    """Puntos clave a lo largo del eje (x = metros tras el umbral; negativo = antes)."""
    tr = cfg["trajectory"]
    tg = math.tan(math.radians(tr["glide_slope_deg"]))
    x_flare = tr["aim_point_m"] - tr["flare_height_m"] / tg   # donde la senda pasa por flare_height
    x_td = tr["aim_point_m"] + tr["flare_float_m"]
    return tg, x_flare, x_td


def runway_surface_up(x, rw):
    """Altura de la superficie de la pista en el plano tangente del umbral (incluye curvatura)."""
    L, dz = rw["length_m"], rw["far_end_delta_alt_m"]
    xc = np.clip(x, 0.0, L)
    return np.where(x >= 0, dz * xc / L + xc * (L - xc) / (2 * 6371000.0), 0.0)


def height_profile(x, cfg):
    """Altura de la cámara sobre la pista (sin ruido) según la fase."""
    tr = cfg["trajectory"]
    tg, x_f, x_td = flight_profile(cfg)
    eye, hf = tr["eye_height_m"], tr["flare_height_m"]
    h = eye + (tr["aim_point_m"] - x) * tg                    # senda de planeo
    L = x_td - x_f
    t = np.clip((x - x_f) / L, 0, 1)                          # recogida: Hermite cúbica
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

    # Integración de la posición a lo largo del eje con la velocidad de cada fase
    xs = [x0]
    while xs[-1] < x_end:
        x = xs[-1]
        v = v0 if x < x_td else v0 + (v1 - v0) * min((x - x_td) / max(tr["rollout_m"], 1e-6), 1.0)
        xs.append(min(x + v * dt, x_end))
    x = np.array(xs)
    t = np.arange(len(x)) * dt

    # El ruido se anula de forma suave al llegar a la toma: va directo al punto de contacto
    taper = _smoothstep((x_td - x) / (x_td - x0))
    pmin, pmax = tr.get("noise_period_s", [4.0, 40.0])
    lat_dev = tr["lateral_dev_m"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)
    vert_dev = tr["vertical_dev_m"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)
    crab = tr["crab_deg"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)
    roll = tr["roll_deg"] * taper * smooth_noise(t, rng, pmin=pmin * 0.75, pmax=pmax * 0.5)
    pitch_app = tr["pitch_mean_deg"] + tr["pitch_var_deg"] * taper * smooth_noise(t, rng, pmin=pmin, pmax=pmax)

    # Actitud por fases: aproximación -> recogida (morro arriba) -> toma -> bajar el morro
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
        })
    return rows


# =============================================================================
# Etiquetas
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
    x = float(ac @ fwd)                       # metros tras el umbral (negativo = antes)
    tg, x_f, x_td = flight_profile(cfg)
    phase = "aproximacion" if x < x_f else ("recogida" if x < x_td else "carrera")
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
                       if phase == "aproximacion" else "",
        "all_corners_visible": int(inside),
    }
    # Esquinas: se dan las que están delante de la cámara (pueden caer fuera de la imagen)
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
        "corner_order": ["umbral_izq", "umbral_der", "fondo_der", "fondo_izq"],
        "conventions": {
            "heading": "verdadero, horario desde el norte",
            "pitch": "+ morro arriba", "roll": "+ ala derecha abajo",
            "pixels": "origen arriba-izquierda, u a la derecha, v hacia abajo",
        },
        "config": cfg,
    }
    (out / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")


# =============================================================================
# SimConnect
# =============================================================================
class Sim:
    def __init__(self, cfg):
        try:
            from SimConnect import SimConnect, AircraftRequests, AircraftEvents
        except ImportError:
            sys.exit("Falta la librería: pip install SimConnect   (Python 64 bits, Windows)")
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
            print(f"[aviso] evento {name} no disponible")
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
        for _ in range(2):  # dos pasadas para evitar que el sim "recoloque" algún valor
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
# Modos
# =============================================================================
def mode_leer(cfg, args):
    sim = Sim(cfg)
    print("Leyendo pose (Ctrl+C para salir). Alabea a la derecha: 'roll' convertido debe ser POSITIVO;"
          " morro arriba: 'pitch' POSITIVO.\n")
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
    print(f"{len(traj)} frames planificados ({traj[-1]['t']:.1f} s de vídeo), "
          f"pista completa visible en {vis}. -> {out / 'labels_plan.csv'}")
    write_cesium_poses(out, cfg, frame, corners, traj, w, h)
    if args.preview:
        import cv2
        pdir = out / "preview"
        if pdir.exists():
            shutil.rmtree(pdir)
        pdir.mkdir()
        for r in labels:
            img = np.full((h, w, 3), (60, 45, 30), np.uint8)
            _draw(img, r)
            cv2.imwrite(str(pdir / r["file"]), img)
        _encode(pdir, out / "preview.mp4", cfg["trajectory"]["fps"] // cfg["trajectory"]["frame_step"])


def write_cesium_poses(out, cfg, frame, corners, traj, w, h):
    """Exporta para CesiumJS la posición ECEF y los vectores dirección/arriba de la cámara,
    calculados con exactamente la misma rotación que usa la proyección de etiquetas."""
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
    print(f"Poses para CesiumJS -> {out / 'cesium_poses.json'}")


def mode_capturar(cfg, args):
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
    print("Activa pantalla completa (sin bordes), oculta la interfaz y fija la cámara. Empezando en 5 s...")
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
        print("\nInterrumpido. Reanuda con --resume.")
    finally:
        sim.close()
    print(f"Listo -> {out}")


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
    for r in rows:
        fp = out / args.frames / r["file"]
        img = cv2.imread(str(fp)) if fp.exists() else None
        if img is None:
            continue
        _draw(img, r)
        cv2.imwrite(str(odir / r["file"]), img)
        n += 1
    print(f"{n} frames con overlay -> {odir}")


def _encode(src_dir, dst, fps):
    files = sorted(src_dir.glob("frame_*.png"))
    if not files:
        sys.exit(f"No hay frames en {src_dir}")
    if shutil.which("ffmpeg"):
        subprocess.run(["ffmpeg", "-y", "-framerate", str(fps), "-pattern_type", "sequence",
                        "-start_number", files[0].stem.split("_")[1].lstrip("0") or "0",
                        "-i", str(src_dir / "frame_%05d.png"),
                        "-c:v", "libx264", "-preset", "veryfast", "-crf", "18",
                        "-pix_fmt", "yuv420p", str(dst)], check=True)
    else:
        import cv2
        first = cv2.imread(str(files[0]))
        h, w = first.shape[:2]
        vw = cv2.VideoWriter(str(dst), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
        for p in files:
            vw.write(cv2.imread(str(p)))
        vw.release()
    print(f"Vídeo -> {dst}")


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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["leer", "plan", "capturar", "overlay", "video"])
    ap.add_argument("--out", default="runs/run_01")
    ap.add_argument("--config", help="JSON con las claves de CONFIG que quieras sobrescribir")
    ap.add_argument("--seed", type=int, help="semilla de la trayectoria")
    ap.add_argument("--preview", action="store_true", help="(plan) genera vídeo esquemático")
    ap.add_argument("--resume", action="store_true", help="(capturar) continúa una captura cortada")
    ap.add_argument("--overlay", action="store_true", help="(video) usa los frames con overlay")
    ap.add_argument("--frames", default="frames",
                    help="(overlay/video) carpeta de frames: frames (MSFS) o cesium_frames (CesiumJS)")
    ap.add_argument("--labels", default="labels.csv",
                    help="(overlay) etiquetas: labels.csv (MSFS) o labels_plan.csv (CesiumJS)")
    args = ap.parse_args()

    cfg = json.loads(json.dumps(CONFIG))
    if args.config:
        _merge(cfg, json.loads(Path(args.config).read_text(encoding="utf-8")))
    if args.seed is not None:
        cfg["trajectory"]["seed"] = args.seed

    {"leer": mode_leer, "plan": mode_plan, "capturar": mode_capturar,
     "overlay": mode_overlay, "video": mode_video}[args.mode](cfg, args)


if __name__ == "__main__":
    main()

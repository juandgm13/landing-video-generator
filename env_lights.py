#!/usr/bin/env python3
"""
env_lights.py
Night environment lighting for approach_gen.py from free, worldwide sources:

  - OpenStreetMap (ODbL, "(c) OpenStreetMap contributors") through the public Overpass API:
    roads -> street lamps, airport geometry (runways, taxiways, aprons, terminals, PAPI) -> airport lights.
  - NASA Black Marble (VIIRS night lights) through NASA GIBS WMTS (no key): city glow and distant lights.

Downloads are cached in cache/ (one Overpass query per area, as the public servers ask), and a failed
download only drops that layer. Positions are exported as offsets in degrees from the threshold plus a
height above the ground, so the renderer can put them on its own ground; the light map is in the
threshold's local ENU plane (x east, y north, metres).
Only the standard library, numpy and OpenCV are used.
"""
import hashlib
import json
import math
import os
import urllib.parse
import urllib.request
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CACHE = HERE / "cache"
OVERPASS_URLS = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
]
GIBS_URL = ("https://gibs.earthdata.nasa.gov/wmts/epsg3857/best/VIIRS_Black_Marble/default/2016-01-01/"
            "GoogleMapsCompatible_Level8/{z}/{y}/{x}.png")
USER_AGENT = "landing-video-generator/1.0 (synthetic runway approach videos)"
CREDITS = {"osm": "\u00a9 OpenStreetMap contributors", "night_lights": "NASA Black Marble (VIIRS)"}
EARTH_R = 6371000.0

# light colors (RGB) and sizes (relative point size)
SODIUM, LED, WARM = (255, 168, 72), (240, 236, 224), (255, 214, 160)
TAXI_BLUE, TAXI_GREEN, FLOOD = (70, 120, 255), (60, 255, 140), (255, 246, 228)
RWY_RGB = {"white": (255, 244, 214), "yellow": (255, 205, 80), "green": (60, 255, 140), "red": (255, 50, 40)}
ROAD_STYLE = {   # class: (lamp spacing m, lateral offset m (0 = one side), lit by default, light-map width m, sodium share)
    "motorway": (50, 14, True, 34, 0.7), "trunk": (45, 11, True, 28, 0.6), "primary": (35, 9, True, 22, 0.5),
    "secondary": (35, 8, True, 18, 0.5), "tertiary": (32, 6, True, 14, 0.45), "unclassified": (35, 5, True, 10, 0.4),
    "residential": (30, 5, True, 10, 0.4), "living_street": (25, 4, True, 8, 0.3), "service": (45, 4, False, 8, 0.3),
}


def _progress(k, n, what):
    if os.environ.get("APPROACH_GEN_PROGRESS") == "1" and (k == n or k % max(1, n // 50) == 0):
        print(f"progress {k}/{n} {what}", flush=True)


class LocalGeo:
    """Small-area conversion between lat/lon and metres east/north of an origin (good to a few cm over
    tens of km horizontally; heights are handled by the renderer)."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self.kx = math.radians(1) * EARTH_R * math.cos(math.radians(lat0))
        self.ky = math.radians(1) * EARTH_R

    def xy(self, lat, lon):
        return (np.asarray(lon) - self.lon0) * self.kx, (np.asarray(lat) - self.lat0) * self.ky

    def dll(self, x, y):
        """Degree offsets (dlat, dlon) for metres east/north."""
        return np.asarray(y) / self.ky, np.asarray(x) / self.kx


# =============================================================================
# Downloads (cached)
# =============================================================================
def _http(url, data=None, timeout=90):
    req = urllib.request.Request(url, data=data, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def _bbox(lat0, lon0, radius_m):
    dlat = radius_m / (math.radians(1) * EARTH_R)
    dlon = dlat / max(0.05, math.cos(math.radians(lat0)))
    return lat0 - dlat, lon0 - dlon, lat0 + dlat, lon0 + dlon


def osm_query(lat0, lon0, radius_m, airport_radius_m):
    s, w, n, e = _bbox(lat0, lon0, radius_m)
    sa, wa, na, ea = _bbox(lat0, lon0, airport_radius_m)
    road = "|".join(ROAD_STYLE) + "|motorway_link|trunk_link|primary_link|secondary_link|tertiary_link"
    bb, ba = f"({s:.5f},{w:.5f},{n:.5f},{e:.5f})", f"({sa:.5f},{wa:.5f},{na:.5f},{ea:.5f})"
    return (f'[out:json][timeout:180];('
            f'way["highway"~"^({road})$"]{bb};'
            f'node["highway"="street_lamp"]{bb};'
            f'way["aeroway"~"^(runway|taxiway|apron|terminal|hangar)$"]{ba};'
            f'way["building"~"^(terminal|hangar)$"]{ba};'
            f'node["aeroway"~"^(papi|navigationaid)$"]{ba};'
            f');out geom qt;')


def fetch_osm(lat0, lon0, radius_m, airport_radius_m=6000, download=True, log=print):
    """OSM elements around the threshold (cached). Returns the Overpass JSON or None."""
    key = hashlib.sha1(f"{lat0:.3f},{lon0:.3f},{radius_m:.0f},{airport_radius_m:.0f}".encode()).hexdigest()[:16]
    path = CACHE / "osm" / f"{key}.json"
    if path.exists():
        return json.loads(path.read_text(encoding="utf-8"))
    if not download:
        return None
    q = osm_query(lat0, lon0, radius_m, airport_radius_m).encode()
    for url in OVERPASS_URLS:
        log(f"OpenStreetMap: downloading {radius_m / 1000:.0f} km around the threshold from {urllib.parse.urlsplit(url).netloc}...")
        try:
            raw = _http(url, urllib.parse.urlencode({"data": q}).encode(), timeout=200)
            data = json.loads(raw)
            if "elements" not in data:
                raise ValueError(data.get("remark", "no elements"))
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(raw)
            log(f"OpenStreetMap: {len(data['elements'])} elements (cached in {path.relative_to(HERE)})")
            return data
        except Exception as e:     # noqa: BLE001 - try the next mirror
            log(f"[warning] OpenStreetMap download failed at {urllib.parse.urlsplit(url).netloc}: {e}")
    return None


def _tile_xy(lat, lon, z):
    n = 2 ** z
    x = (lon + 180) / 360 * n
    y = (1 - math.log(math.tan(math.radians(lat)) + 1 / math.cos(math.radians(lat))) / math.pi) / 2 * n
    return x, y


def fetch_black_marble(lat0, lon0, radius_m, download=True, log=print):
    """Night-light radiance (0..1, from the Black Marble image brightness) around the threshold.
    Returns (image float32, sampler(lat, lon) -> radiance) or None."""
    import cv2
    z = 8
    s, w, n, e = _bbox(lat0, lon0, radius_m)
    x0, y0 = _tile_xy(n, w, z)
    x1, y1 = _tile_xy(s, e, z)
    tiles = {}
    for ty in range(int(y0), int(y1) + 1):
        for tx in range(int(x0), int(x1) + 1):
            path = CACHE / "blackmarble" / f"{z}_{tx}_{ty}.png"
            if not path.exists():
                if not download:
                    return None
                try:
                    data = _http(GIBS_URL.format(z=z, x=tx, y=ty), timeout=60)
                    path.parent.mkdir(parents=True, exist_ok=True)
                    path.write_bytes(data)
                except Exception as ex:   # noqa: BLE001
                    log(f"[warning] NASA Black Marble download failed: {ex}")
                    return None
            img = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                return None
            tiles[(tx, ty)] = img
    tx0, ty0 = int(x0), int(y0)
    nx, ny = int(x1) - tx0 + 1, int(y1) - ty0 + 1
    mosaic = np.zeros((ny * 256, nx * 256), np.float32)
    for (tx, ty), img in tiles.items():
        lum = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
        mosaic[(ty - ty0) * 256:(ty - ty0 + 1) * 256, (tx - tx0) * 256:(tx - tx0 + 1) * 256] = cv2.resize(lum, (256, 256))
    rad = np.clip((mosaic - 0.08) / 0.92, 0, 1) ** 1.6       # drop the dark-blue background, stretch the lights

    def sample(lat, lon):
        lat, lon = np.asarray(lat, float), np.asarray(lon, float)
        nn = 2 ** z
        px = ((lon + 180) / 360 * nn - tx0) * 256
        py = ((1 - np.log(np.tan(np.radians(lat)) + 1 / np.cos(np.radians(lat))) / np.pi) / 2 * nn - ty0) * 256
        x0f, y0f = np.floor(px - 0.5), np.floor(py - 0.5)          # bilinear, zero outside the mosaic
        fx, fy = px - 0.5 - x0f, py - 0.5 - y0f
        H, W = rad.shape

        def at(yy, xx):
            ok = (xx >= 0) & (xx < W) & (yy >= 0) & (yy < H)
            return np.where(ok, rad[np.clip(yy, 0, H - 1).astype(int), np.clip(xx, 0, W - 1).astype(int)], 0.0)
        return ((1 - fy) * ((1 - fx) * at(y0f, x0f) + fx * at(y0f, x0f + 1))
                + fy * ((1 - fx) * at(y0f + 1, x0f) + fx * at(y0f + 1, x0f + 1)))
    return rad, sample


# =============================================================================
# Geometry helpers
# =============================================================================
def _way_xy(el, geo):
    g = el.get("geometry") or []
    if len(g) < 2:
        return None
    x, y = geo.xy([p["lat"] for p in g], [p["lon"] for p in g])
    return np.stack([x, y], 1)


def _resample(poly, spacing, offset=0.0, phase=0.0):
    """Points every `spacing` m along a polyline, shifted `offset` m to its right."""
    seg = np.diff(poly, axis=0)
    lens = np.hypot(seg[:, 0], seg[:, 1])
    total = lens.sum()
    if total < 1:
        return np.zeros((0, 2))
    d = np.arange(phase % spacing, total, spacing)
    cum = np.concatenate([[0], np.cumsum(lens)])
    k = np.clip(np.searchsorted(cum, d, side="right") - 1, 0, len(seg) - 1)
    t = ((d - cum[k]) / np.maximum(lens[k], 1e-9))[:, None]
    pts = poly[k] + seg[k] * t
    if offset:
        nrm = np.stack([seg[k, 1], -seg[k, 0]], 1) / np.maximum(lens[k], 1e-9)[:, None]   # right-hand normal
        pts = pts + nrm * offset
    return pts


def _width(tags, default):
    try:
        return float(str(tags.get("width", default)).split()[0].replace(",", "."))
    except ValueError:
        return default


class Points:
    """Accumulates lights as metres east/north + height above ground, RGB and size."""

    def __init__(self):
        self.xy, self.h, self.rgb, self.size, self.prio = [], [], [], [], []

    def add(self, xy, h, rgb, size, prio=1):
        xy = np.asarray(xy, float).reshape(-1, 2)
        if not len(xy):
            return
        self.xy.append(xy)
        self.h.append(np.full(len(xy), h, np.float32))
        self.rgb.append(np.tile(np.array(rgb, np.uint8), (len(xy), 1)))
        self.size.append(np.full(len(xy), size, np.float32))
        self.prio.append(np.full(len(xy), prio, np.uint8))

    def arrays(self):
        if not self.xy:
            return np.zeros((0, 2)), np.zeros(0, np.float32), np.zeros((0, 3), np.uint8), np.zeros(0, np.float32), np.zeros(0, np.uint8)
        return (np.concatenate(self.xy), np.concatenate(self.h), np.concatenate(self.rgb),
                np.concatenate(self.size), np.concatenate(self.prio))


# =============================================================================
# Airport lights from OpenStreetMap
# =============================================================================
NAVAID_STYLE = {   # OSM navigationaid=*: default colour, size, height (m)
    "als": ("white", 1.1, 0.6), "rwc": ("white", 0.9, 0.3), "rwe": ("white", 1.0, 0.6), "rwt": ("green", 1.3, 0.6),
    "tdz": ("white", 0.9, 0.3), "txc": ("green", 0.7, 0.2), "txe": ("blue", 0.8, 0.4), "sbl": ("red", 0.8, 0.3),
}
NAVAID_RGB = {"white": (255, 244, 214), "yellow": (255, 205, 80), "green": (60, 255, 140), "red": (255, 50, 40),
              "blue": (70, 120, 255), "amber": (255, 176, 60), "orange": (255, 150, 40)}


def _faces_camera(tags, toward):
    """Directional OSM lights (light:direction = bearing they shine to) are kept when they shine
    towards the approaching aircraft (within 90 degrees of `toward`)."""
    d = str(tags.get("light:direction", "")).split(";")[0].strip()
    try:
        b = float(d)
    except ValueError:
        return True
    return abs((b - toward + 180) % 360 - 180) <= 90


def _near_counts(points_xy, grid, cell):
    """For each point, number of mapped lights in its grid cell and the 8 neighbours."""
    if not grid or not len(points_xy):
        return np.zeros(len(points_xy), int)
    ij = np.floor(points_xy / cell).astype(int)
    out = np.zeros(len(points_xy), int)
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            out += np.array([grid.get((a + di, b + dj), 0) for a, b in ij])
    return out


def osm_airport(osm, geo, landing, light_set, papi_fn, log=print):
    """Lights of the whole airport from OSM. Individually mapped lights (navigationaid=als/rwc/rwe/rwt/
    txc/txe..., with light:colour and light:direction) are used as they are; runways and taxiways without
    mapped lights get lights generated from their geometry; aprons get floodlight masts.
    landing: dict(heading_deg, length_m, width_m) of the runway being landed on (threshold = geo origin).
    Returns (Points, papi_units_or_None, summary); summary["landing_mapped"] tells whether the landing
    runway's own lights come from OSM (then the generated ones are not needed)."""
    pts, els = Points(), osm.get("elements", [])
    h = math.radians(landing["heading_deg"])
    fwd, right = np.array([math.sin(h), math.cos(h)]), np.array([math.cos(h), -math.sin(h)])
    toward = (landing["heading_deg"] + 180) % 360     # lights facing the approach shine to this bearing
    flat = lambda x: 0.0
    # 1) individually mapped lights
    mapped_xy, mapped_kind = [], []
    for el in els:
        t = el.get("tags", {})
        kind = t.get("navigationaid")
        if el.get("type") != "node" or t.get("aeroway") != "navigationaid" or kind not in NAVAID_STYLE:
            continue
        if not _faces_camera(t, toward):
            continue
        col, size, hgt = NAVAID_STYLE[kind]
        col = str(t.get("light:colour", col)).split(";")[0].strip().lower()
        x, y = geo.xy(el["lat"], el["lon"])
        pts.add([[float(x), float(y)]], hgt, NAVAID_RGB.get(col, NAVAID_RGB["white"]), size, prio=0)
        mapped_xy.append((float(x), float(y)))
        mapped_kind.append(kind)
    mapped_xy = np.array(mapped_xy).reshape(-1, 2)
    cell = 25.0
    grid_rw, grid_tx = {}, {}
    for (x, y), k in zip(mapped_xy, mapped_kind):
        g = grid_tx if k in ("txc", "txe") else grid_rw
        key = (int(math.floor(x / cell)), int(math.floor(y / cell)))
        g[key] = g.get(key, 0) + 1
    # 2) runways: generated from the centreline where nothing is mapped
    n_rwy = n_rwy_mapped = 0
    landing_mapped = False
    for el in els:
        tags = el.get("tags", {})
        if el.get("type") != "way" or tags.get("aeroway") != "runway" or tags.get("runway") == "displaced_threshold":
            continue
        poly = _way_xy(el, geo)
        if poly is None:
            continue
        a, b = poly[0], poly[-1]
        if (b - a) @ fwd < 0:                       # orient like the landing direction
            a, b = b, a
        d = b - a
        L = float(np.hypot(*d))
        if L < 200:
            continue
        u = d / L
        r = np.array([u[1], -u[0]])
        samples = a + np.outer(np.linspace(0, L, 40), u)
        is_mapped = int((_near_counts(samples, grid_rw, cell) > 0).sum()) >= 20
        rhdg = math.degrees(math.atan2(d[0], d[1])) % 360
        is_landing = abs((rhdg - landing["heading_deg"] + 180) % 360 - 180) < 10 and abs(a @ right) < 40
        if is_landing:
            landing_mapped = is_mapped
            continue                                 # generated from its corners unless mapped
        if is_mapped:
            n_rwy_mapped += 1
            continue
        W = _width(tags, 45.0)
        for lt in light_set(L, W, flat, approach="none", landing=False, tdz=False):
            pts.add(a + u * lt["x"] + r * lt["y"], 0.6, RWY_RGB[lt["color"]], 1.0, prio=0)
        n_rwy += 1
    # 3) taxiways without mapped lights, aprons, terminals
    n_taxi = n_apron = 0
    for el in els:
        tags = el.get("tags", {})
        if el.get("type") != "way":
            continue
        kind = tags.get("aeroway")
        poly = _way_xy(el, geo)
        if poly is None:
            continue
        if kind == "taxiway":
            centre = _resample(poly, 30, 0, 15)
            if len(centre) and (_near_counts(centre, grid_tx, cell) > 0).mean() > 0.3:
                continue                             # mapped in OSM
            W = _width(tags, 23.0)
            for side in (-1, 1):
                pts.add(_resample(poly, 30, side * W / 2), 0.4, TAXI_BLUE, 0.8, prio=0)
            pts.add(centre, 0.2, TAXI_GREEN, 0.7, prio=0)
            n_taxi += 1
        elif kind == "apron":
            closed = np.vstack([poly, poly[:1]])
            pts.add(_resample(closed, 90), 22.0, FLOOD, 2.2, prio=0)        # high-mast floodlights
            n_apron += 1
        elif kind in ("terminal", "hangar") or tags.get("building") in ("terminal", "hangar"):
            closed = np.vstack([poly, poly[:1]])
            pts.add(_resample(closed, 15), 8.0, WARM, 1.0, prio=0)
    # 4) PAPI mapped near the landing runway
    papi = None
    nodes = [el for el in els if el.get("type") == "node"
             and (el.get("tags", {}).get("aeroway") == "papi" or el.get("tags", {}).get("navigationaid") == "papi")]
    if nodes:
        xs, ys = geo.xy([n["lat"] for n in nodes], [n["lon"] for n in nodes])
        P = np.stack([xs, ys], 1)
        along, lat_ = P @ fwd, P @ right
        ok = (along > -100) & (along < 1500) & (np.abs(lat_) < landing["width_m"] / 2 + 120)
        if ok.any():
            sides, xpos, offs = [], [], {}
            for side, mask in (("left", ok & (lat_ < 0)), ("right", ok & (lat_ > 0))):
                if mask.any():
                    sides.append(side)
                    xpos.append(float(np.median(along[mask])))
                    offs[side] = max(5.0, float(np.min(np.abs(lat_[mask]))) - landing["width_m"] / 2)
            papi = papi_fn(sides, float(np.mean(xpos)), offs)
            log(f"OpenStreetMap: PAPI mapped on the {' and '.join(sides)} side at {np.mean(xpos):.0f} m")
    summary = {"mapped_lights": int(len(mapped_xy)), "runways_generated": n_rwy, "runways_mapped": n_rwy_mapped,
               "taxiways_generated": n_taxi, "aprons": n_apron, "landing_mapped": landing_mapped}
    return pts, papi, summary


# =============================================================================
# Environment (streets, buildings, city) and the light map
# =============================================================================
def osm_streets(osm, geo, seed=1):
    pts, rng = Points(), np.random.default_rng(seed)
    roads = []
    for el in osm.get("elements", []):
        tags = el.get("tags", {})
        if el.get("type") == "node" and tags.get("highway") == "street_lamp":
            x, y = geo.xy(el["lat"], el["lon"])
            pts.add([[float(x), float(y)]], 8.0, LED, 0.9, prio=2)
            continue
        hw = tags.get("highway", "")
        cls = hw.replace("_link", "")
        if el.get("type") != "way" or cls not in ROAD_STYLE or tags.get("lit") == "no":
            continue
        spacing, off, lit_default, width, sodium = ROAD_STYLE[cls]
        if not lit_default and tags.get("lit") != "yes":
            continue
        poly = _way_xy(el, geo)
        if poly is None:
            continue
        col = SODIUM if rng.random() < sodium else LED
        ph = rng.uniform(0, spacing)
        if off and cls in ("motorway", "trunk", "primary", "secondary"):
            for side in (-1, 1):
                pts.add(_resample(poly, spacing, side * off, ph), 10.0, col, 1.0, prio=2)
        else:
            pts.add(_resample(poly, spacing, off * (1 if rng.random() < 0.5 else -1), ph), 8.0, col, 0.9, prio=2)
        roads.append((poly, width, col))
    return pts, roads


def city_points(sample, geo, r_inner, r_outer, seed=1, cell=250.0, per_cell=6.0):
    """Lights scattered in proportion to the Black Marble radiance between two radii."""
    rng = np.random.default_rng(seed + 7)
    g = np.arange(-r_outer, r_outer, cell) + cell / 2
    X, Y = np.meshgrid(g, g)
    R = np.hypot(X, Y)
    m = (R >= r_inner) & (R <= r_outer)
    X, Y = X[m], Y[m]
    dlat, dlon = geo.dll(X, Y)
    rad = sample(geo.lat0 + dlat, geo.lon0 + dlon)
    n = rng.poisson(rad * per_cell)
    keep = n > 0
    X, Y = np.repeat(X[keep], n[keep]), np.repeat(Y[keep], n[keep])
    X = X + rng.uniform(-cell / 2, cell / 2, len(X))
    Y = Y + rng.uniform(-cell / 2, cell / 2, len(Y))
    pts = Points()
    sod = rng.random(len(X)) < 0.5
    pts.add(np.stack([X[sod], Y[sod]], 1), 8.0, SODIUM, 0.9, prio=3)
    pts.add(np.stack([X[~sod], Y[~sod]], 1), 8.0, LED, 0.9, prio=3)
    return pts


def build_lightmap(roads, airport_polys, sample, geo, radius_m, size=4096):
    """Ground illumination in the threshold ENU plane: uint8 RGB (sRGB) image, row 0 = north."""
    import cv2
    px = 2 * radius_m / size
    acc = np.zeros((size, size, 3), np.float32)
    to_px = lambda p: np.round(np.stack([(p[:, 0] + radius_m) / px, (radius_m - p[:, 1]) / px], 1) * 4).astype(np.int32)
    for poly, width, col in roads:
        c = np.array(col[::-1], np.float32) / 255 * (0.6 if col == SODIUM else 0.55)
        cv2.polylines(acc, [to_px(poly)], False, c.tolist(), max(1, int(round(width / px))), cv2.LINE_AA, shift=2)
    for poly, kind in airport_polys:
        if kind == "apron":
            cv2.fillPoly(acc, [to_px(poly)], (np.array(FLOOD[::-1], np.float32) / 255 * 0.6).tolist(), cv2.LINE_AA, shift=2)
        else:
            cv2.fillPoly(acc, [to_px(poly)], (np.array(WARM[::-1], np.float32) / 255 * 0.45).tolist(), cv2.LINE_AA, shift=2)
    sig = max(1.0, 6.0 / px)                     # pools of light ~6 m around the sources
    acc = cv2.GaussianBlur(acc, (0, 0), sig) * 1.6
    if sample is not None:                       # soft glow from the night-light image
        g = (np.arange(size // 8) + 0.5) * px * 8 - radius_m
        X, Y = np.meshgrid(g, -g)
        dlat, dlon = geo.dll(X, Y)
        rad = sample(geo.lat0 + dlat, geo.lon0 + dlon).astype(np.float32)
        glow = cv2.resize(rad, (size, size), interpolation=cv2.INTER_CUBIC)[..., None]
        acc += glow ** 1.5 * (np.array(SODIUM[::-1], np.float32) / 255 * 0.05)
    return (np.clip(acc, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)


def build_environment(cfg, rw, frame, light_set, papi_fn, download=True, lightmap=True, log=print):
    """Everything the renderer needs for the night environment. Returns a dict with:
    points (dlat, dlon, h, rgb, size), osm_papi (or None), lightmap (BGR uint8 or None), extent, credits, summary."""
    sc = cfg.get("scene", {})
    env = sc.get("environment", {}) or {}
    use_osm_env, use_bm = bool(env.get("osm")), bool(env.get("night_lights"))
    use_osm_airport = sc.get("airport_lights", "generated") == "osm"
    radius = float(env.get("radius_km", 8)) * 1000
    far = max(radius, float(env.get("far_km", 25)) * 1000)
    geo = LocalGeo(rw["thr_lat"], rw["thr_lon"])
    out = {"points": None, "osm_papi": None, "lightmap": None, "extent_m": [-radius, radius, -radius, radius],
           "credits": [], "summary": {}}
    if not (use_osm_env or use_bm or use_osm_airport):
        return out
    osm = None
    if use_osm_env or use_osm_airport:
        osm = fetch_osm(rw["thr_lat"], rw["thr_lon"], radius if use_osm_env else 6000.0, 6000.0,
                        download=download, log=log)
        if osm is None and download:
            log("[warning] No OpenStreetMap data: airport lights fall back to 'generated', no street lights.")
    bm = fetch_black_marble(rw["thr_lat"], rw["thr_lon"], far, download=download, log=log) if use_bm else None
    total, roads, apolys = Points(), [], []
    if osm is not None:
        out["credits"].append(CREDITS["osm"])
        if use_osm_airport:
            landing = {"heading_deg": rw["heading_true_deg"], "length_m": rw["length_m"], "width_m": rw["width_m"]}
            ap, papi, summ = osm_airport(osm, geo, landing, light_set, papi_fn, log=log)
            _merge(total, ap)
            out["osm_papi"], out["summary"]["airport"] = papi, summ
            log(f"OpenStreetMap airport: {summ['mapped_lights']} mapped lights, {summ['runways_mapped']} runways mapped and "
                f"{summ['runways_generated']} generated, {summ['taxiways_generated']} taxiways generated, {summ['aprons']} aprons"
                + ("; landing runway lights from OSM" if summ["landing_mapped"] else "; landing runway lights generated from the corners"))
        if use_osm_env:
            st, roads = osm_streets(osm, geo, cfg["trajectory"].get("seed", 1))
            _merge(total, st)
            out["summary"]["street_lights"] = int(sum(len(a) for a in st.xy))
        for el in osm.get("elements", []):
            t = el.get("tags", {})
            k = t.get("aeroway") or t.get("building")
            if el.get("type") == "way" and k in ("apron", "terminal", "hangar"):
                p = _way_xy(el, geo)
                if p is not None:
                    apolys.append((p, k))
    sample = None
    if bm is not None:
        out["credits"].append(CREDITS["night_lights"])
        sample = bm[1]
        cp = city_points(sample, geo, radius if (use_osm_env and osm is not None) else 300.0, far,
                         seed=cfg["trajectory"].get("seed", 1))
        _merge(total, cp)
        out["summary"]["city_lights"] = int(sum(len(a) for a in cp.xy))
    xy, h, rgb, size, prio = total.arrays()
    cap = int(env.get("max_points", 150000))
    if len(xy) > cap:                            # keep all airport lights, subsample the rest evenly
        rng = np.random.default_rng(3)
        keep = prio == 0
        others = np.flatnonzero(~keep)
        room = max(0, cap - int(keep.sum()))
        keep[rng.choice(others, size=min(room, len(others)), replace=False)] = True
        xy, h, rgb, size, prio = xy[keep], h[keep], rgb[keep], size[keep], prio[keep]
    dlat, dlon = geo.dll(xy[:, 0], xy[:, 1])
    out["points"] = {"dlat": dlat.astype(np.float32), "dlon": dlon.astype(np.float32), "h": h, "rgb": rgb,
                     "size": size, "x": xy[:, 0].astype(np.float32), "y": xy[:, 1].astype(np.float32),
                     "airport": prio == 0}
    out["summary"]["points"] = int(len(xy))
    if lightmap and (roads or apolys or sample is not None):
        out["lightmap"] = build_lightmap(roads, apolys, sample, geo, radius)
    return out


def _merge(dst, src):
    dst.xy += src.xy
    dst.h += src.h
    dst.rgb += src.rgb
    dst.size += src.size
    dst.prio += src.prio


def write_points_bin(path, pts):
    """Little-endian records of 16 bytes: float32 dlat, float32 dlon, float32 height above ground,
    uint8 r, g, b, uint8 size*40."""
    n = len(pts["h"])
    rec = np.zeros(n, dtype=[("dlat", "<f4"), ("dlon", "<f4"), ("h", "<f4"), ("rgb", "u1", 3), ("s", "u1")])
    rec["dlat"], rec["dlon"], rec["h"], rec["rgb"] = pts["dlat"], pts["dlon"], pts["h"], pts["rgb"]
    rec["s"] = np.clip(np.round(pts["size"] * 40), 1, 255)
    Path(path).write_bytes(rec.tobytes())
    return n

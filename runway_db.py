#!/usr/bin/env python3
"""
runway_db.py
Local runway database built from OurAirports (https://ourairports.com/data/, public domain).

  python runway_db.py update                 download the CSVs and (re)build cache/runways.sqlite
  python runway_db.py search LEMD            quick search from the console

Each runway gives two rows in `runway_ends`, one per landing direction (e.g. LEMD 32L and 14R), with the
landing threshold and far-end coordinates, so the 4 corners can be computed (`corners()`).
OurAirports elevations are feet above mean sea level; CesiumJS needs ellipsoid heights, so the studio
replaces them with heights sampled from the 3D source when the map is loaded.
Only the standard library is used (sqlite3, csv, urllib).
"""
import argparse
import csv
import math
import os
import sqlite3
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
CACHE = HERE / "cache"
DB_PATH = CACHE / "runways.sqlite"
CSV_DIR = CACHE / "ourairports"
BASE_URL = "https://davidmegginson.github.io/ourairports-data/"
FILES = ("airports.csv", "runways.csv", "countries.csv", "regions.csv")
USER_AGENT = "landing-video-generator/1.0 (synthetic runway approach videos)"
CREDIT = "Runway data: OurAirports (public domain)"
GEOID_URL = "https://cdn.proj.org/us_nga_egm96_15.tif"     # NGA EGM96, 15' grid (public domain)
GEOID_PATH = CACHE / "geoid" / "egm96_15.tif"
FT = 0.3048
EARTH_R = 6371000.0

PAVED = ("ASP", "CON", "PEM", "BIT", "PAV", "TAR", "MAC", "CEM", "BRI", "SEAL", "TRTD", "ASFALT", "BETON")
UNPAVED = ("TURF", "GRS", "GRAS", "GRE", "GVL", "GRV", "GRAV", "DIRT", "EARTH", "SAND", "CLAY", "SOIL",
           "COR", "LAT", "MATS", "SOD", "GROUND", "SNOW", "ICE", "SHALE", "PIÇ", "PIC", "U")


def surface_category(s):
    """paved / unpaved / water / unknown from OurAirports' free-text surface."""
    u = (s or "").strip().upper()
    if not u or u in ("UNK", "X", "N", "U?"):
        return "unknown"
    if u.startswith("WAT") or u == "W":
        return "water"
    if u.startswith(("TURF", "GRS", "GRAS", "GRE", "GVL", "GRAV", "GRVL", "DIRT")):
        return "unpaved"
    if any(k in u for k in PAVED) or u in ("A", "C", "B", "P", "PAVED"):
        return "paved"
    if any(u.startswith(k) for k in UNPAVED) or u in ("G", "S", "D", "E"):
        return "unpaved"
    return "unknown"


def _progress(k, n, what):
    if os.environ.get("APPROACH_GEN_PROGRESS") == "1":
        print(f"progress {k}/{n} {what}", flush=True)


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _bearing(lat1, lon1, lat2, lon2):
    p1, p2, dl = math.radians(lat1), math.radians(lat2), math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return math.degrees(math.atan2(y, x)) % 360


def _dist(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(a))


# =============================================================================
# Build
# =============================================================================
def download(log=print):
    CSV_DIR.mkdir(parents=True, exist_ok=True)
    for k, f in enumerate(FILES):
        log(f"Downloading {f} from OurAirports...")
        req = urllib.request.Request(BASE_URL + f, headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(req, timeout=180) as r:
            data = r.read()
        (CSV_DIR / f).write_bytes(data)
        _progress(k + 1, len(FILES) + 1, "download")
        log(f"  {f}: {len(data) / 1e6:.1f} MB")


def _rows(name):
    with open(CSV_DIR / name, encoding="utf-8", newline="") as fh:
        yield from csv.DictReader(fh)


SCHEMA = """
CREATE TABLE runway_ends (
  id INTEGER PRIMARY KEY,           -- runway id * 2 (+1 for the 'he' direction)
  runway_id INTEGER, end_ident TEXT, opposite_ident TEXT,
  icao TEXT, iata TEXT, gps_code TEXT, local_code TEXT, airport_ident TEXT,
  airport TEXT, municipality TEXT, country TEXT, country_name TEXT, region TEXT, region_name TEXT,
  continent TEXT, airport_type TEXT, scheduled INTEGER, airport_lat REAL, airport_lon REAL,
  length_m REAL, width_m REAL, length_ft REAL, width_ft REAL, surface TEXT, surface_cat TEXT,
  lighted INTEGER, closed INTEGER, displaced_m REAL, heading_true REAL,
  thr_lat REAL, thr_lon REAL, thr_elev_m REAL, far_lat REAL, far_lon REAL, far_elev_m REAL,
  has_coords INTEGER, search TEXT
);
CREATE INDEX ix_country ON runway_ends(country);
CREATE INDEX ix_type ON runway_ends(airport_type);
CREATE INDEX ix_icao ON runway_ends(icao);
CREATE TABLE info (key TEXT PRIMARY KEY, value TEXT);
"""


def build(log=print):
    countries = {r["code"]: r["name"] for r in _rows("countries.csv")}
    regions = {r["code"]: r["name"] for r in _rows("regions.csv")}
    airports = {r["id"]: r for r in _rows("airports.csv")}
    tmp = DB_PATH.with_suffix(".tmp")
    if tmp.exists():
        tmp.unlink()
    con = sqlite3.connect(tmp)
    con.executescript(SCHEMA)
    out = []
    for rw in _rows("runways.csv"):
        ap = airports.get(rw["airport_ref"])
        if not ap:
            continue
        L, W = _num(rw["length_ft"]), _num(rw["width_ft"])
        ends = []
        for a, b in (("le", "he"), ("he", "le")):
            ident = rw[f"{a}_ident"].strip()
            if not ident:
                continue
            tlat, tlon = _num(rw[f"{a}_latitude_deg"]), _num(rw[f"{a}_longitude_deg"])
            flat, flon = _num(rw[f"{b}_latitude_deg"]), _num(rw[f"{b}_longitude_deg"])
            has = all(v is not None for v in (tlat, tlon, flat, flon)) and _dist(tlat, tlon, flat, flon) > 100
            hdg = _num(rw[f"{a}_heading_degT"])
            if has:
                hdg = _bearing(tlat, tlon, flat, flon)        # true heading from the end points (more precise)
            te, fe = _num(rw[f"{a}_elevation_ft"]), _num(rw[f"{b}_elevation_ft"])
            ap_el = _num(ap["elevation_ft"])
            ends.append((a, ident, rw[f"{b}_ident"].strip(), tlat, tlon, flat, flon, has, hdg,
                         (te if te is not None else ap_el), (fe if fe is not None else (te if te is not None else ap_el)),
                         _num(rw[f"{a}_displaced_threshold_ft"])))
        for a, ident, opp, tlat, tlon, flat, flon, has, hdg, te, fe, disp in ends:
            code = ap["icao_code"] or ap["gps_code"] or ap["ident"]
            out.append((
                int(rw["id"]) * 2 + (1 if a == "he" else 0), int(rw["id"]), ident, opp,
                code, ap["iata_code"], ap["gps_code"], ap["local_code"], ap["ident"],
                ap["name"], ap["municipality"], ap["iso_country"], countries.get(ap["iso_country"], ap["iso_country"]),
                ap["iso_region"], regions.get(ap["iso_region"], ap["iso_region"]), ap["continent"], ap["type"],
                1 if ap["scheduled_service"] == "yes" else 0, _num(ap["latitude_deg"]), _num(ap["longitude_deg"]),
                L * FT if L else None, W * FT if W else None, L, W, rw["surface"], surface_category(rw["surface"]),
                1 if rw["lighted"] == "1" else 0, 1 if rw["closed"] == "1" or ap["type"] == "closed" else 0,
                (disp or 0) * FT, hdg, tlat, tlon, te * FT if te is not None else None,
                flat, flon, fe * FT if fe is not None else None, 1 if has else 0,
                " ".join(x for x in (code, ap["iata_code"], ap["ident"], ap["name"], ap["municipality"],
                                     ap["keywords"], ident) if x).lower(),
            ))
    con.executemany(f"INSERT INTO runway_ends VALUES ({','.join('?' * len(out[0]))})", out)
    con.executemany("INSERT INTO info VALUES (?, ?)", [("built", time.strftime("%Y-%m-%d %H:%M")),
                                                       ("source", BASE_URL), ("credit", CREDIT)])
    con.commit()
    con.close()
    os.replace(tmp, DB_PATH)
    _progress(len(FILES) + 1, len(FILES) + 1, "build")
    log(f"Runway database: {len(out)} runway ends -> {DB_PATH.relative_to(HERE)}")
    return len(out)


def update(log=print):
    download(log)
    load_geoid(download=True, log=log)
    return build(log)


# =============================================================================
# Geoid (OurAirports elevations are MSL; CesiumJS and Google 3D Tiles use WGS84 ellipsoid heights)
# =============================================================================
_GEOID = None


def load_geoid(download=True, log=print):
    """EGM96 geoid undulation grid (721 x 1440, 0.25 deg, rows from 90N, columns from 180W) or None."""
    global _GEOID
    if _GEOID is not None:
        return _GEOID
    if not GEOID_PATH.exists() and download:
        try:
            log("Downloading the EGM96 geoid grid (2.7 MB)...")
            req = urllib.request.Request(GEOID_URL, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=120) as r:
                data = r.read()
            GEOID_PATH.parent.mkdir(parents=True, exist_ok=True)
            GEOID_PATH.write_bytes(data)
        except Exception as e:     # noqa: BLE001
            log(f"[warning] Could not download the geoid grid: {e}")
    if GEOID_PATH.exists():
        import cv2
        try:                                   # the GeoTIFF tags are unknown to OpenCV: hide its warnings
            cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_ERROR)
        except AttributeError:
            pass
        g = cv2.imread(str(GEOID_PATH), cv2.IMREAD_UNCHANGED)
        if g is not None and g.shape[:2] == (721, 1440):
            _GEOID = g.astype("float64")
    return _GEOID


def geoid_undulation(lat, lon, download=True):
    """Height of the EGM96 geoid above the WGS84 ellipsoid (m), bilinear; None if the grid is not available.
    Ellipsoid height = MSL height + undulation."""
    g = load_geoid(download=download)
    if g is None:
        return None
    r = (90.0 - lat) / 0.25
    c = ((lon + 180.0) % 360.0) / 0.25
    r0, c0 = min(int(math.floor(r)), 719), int(math.floor(c)) % 1440
    fr, fc = r - r0, c - math.floor(c)
    c1 = (c0 + 1) % 1440
    return float((1 - fr) * ((1 - fc) * g[r0, c0] + fc * g[r0, c1]) + fr * ((1 - fc) * g[r0 + 1, c0] + fc * g[r0 + 1, c1]))


# =============================================================================
# Queries
# =============================================================================
def _db():
    if not DB_PATH.exists():
        return None
    con = sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
    con.row_factory = sqlite3.Row
    return con


def status():
    con = _db()
    if con is None:
        return {"built": False, "credit": CREDIT}
    with con:
        info = dict(con.execute("SELECT key, value FROM info").fetchall())
        n = con.execute("SELECT COUNT(*) FROM runway_ends").fetchone()[0]
        na = con.execute("SELECT COUNT(DISTINCT airport_ident) FROM runway_ends").fetchone()[0]
    return {"built": True, "date": info.get("built"), "runway_ends": n, "airports": na, "credit": CREDIT}


def countries():
    con = _db()
    if con is None:
        return []
    with con:
        return [dict(r) for r in con.execute(
            "SELECT country AS code, country_name AS name, COUNT(*) AS n FROM runway_ends GROUP BY country ORDER BY country_name")]


def regions(country):
    con = _db()
    if con is None:
        return []
    with con:
        return [dict(r) for r in con.execute(
            "SELECT region AS code, region_name AS name, COUNT(*) AS n FROM runway_ends WHERE country = ? "
            "GROUP BY region ORDER BY region_name", (country,))]


SORTS = {"icao": "icao, end_ident", "airport": "airport, end_ident", "country": "country_name, icao, end_ident",
         "length": "length_m DESC", "width": "width_m DESC", "elevation": "thr_elev_m DESC", "type": "airport_type, icao"}
TYPE_ORDER = "CASE airport_type WHEN 'large_airport' THEN 0 WHEN 'medium_airport' THEN 1 WHEN 'small_airport' THEN 2 ELSE 3 END"


def search(q="", country="", region="", types=(), surfaces=(), lighted=None, scheduled=None, has_coords=None,
           min_len=None, max_len=None, min_width=None, include_closed=False, sort="", limit=50, offset=0):
    con = _db()
    if con is None:
        return {"total": 0, "rows": [], "built": False}
    where, args = [], []
    for word in (q or "").lower().split():
        where.append("search LIKE ?")
        args.append(f"%{word}%")
    if country:
        where.append("country = ?"); args.append(country)
    if region:
        where.append("region = ?"); args.append(region)
    if types:
        where.append(f"airport_type IN ({','.join('?' * len(types))})"); args += list(types)
    if surfaces:
        where.append(f"surface_cat IN ({','.join('?' * len(surfaces))})"); args += list(surfaces)
    for col, val in (("lighted", lighted), ("scheduled", scheduled), ("has_coords", has_coords)):
        if val is not None:
            where.append(f"{col} = ?"); args.append(1 if val else 0)
    if min_len:
        where.append("length_m >= ?"); args.append(float(min_len))
    if max_len:
        where.append("length_m <= ?"); args.append(float(max_len))
    if min_width:
        where.append("width_m >= ?"); args.append(float(min_width))
    if not include_closed:
        where.append("closed = 0")
    w = ("WHERE " + " AND ".join(where)) if where else ""
    # exact code matches first, then the bigger airports
    q1 = (q or "").strip().upper()
    order = SORTS.get(sort) or f"(icao = ? OR iata = ?) DESC, {TYPE_ORDER}, icao, end_ident"
    oargs = [] if sort in SORTS else [q1, q1]
    with con:
        total = con.execute(f"SELECT COUNT(*) FROM runway_ends {w}", args).fetchone()[0]
        rows = [dict(r) for r in con.execute(
            f"SELECT * FROM runway_ends {w} ORDER BY {order} LIMIT ? OFFSET ?", args + oargs + [int(limit), int(offset)])]
    for r in rows:
        r.pop("search", None)
    return {"total": total, "rows": rows, "built": True}


def get(end_id):
    con = _db()
    if con is None:
        return None
    with con:
        r = con.execute("SELECT * FROM runway_ends WHERE id = ?", (int(end_id),)).fetchone()
    if r is None:
        return None
    r = dict(r)
    r.pop("search", None)
    return r


def corners(row, use_displaced=True, width=None, centerline=None, ellipsoid=True):
    """4 corners [[lat, lon, h_m], ...] (threshold-left, threshold-right, far-right, far-left) of a
    runway end. centerline = (thr_lat, thr_lon, far_lat, far_lon) overrides the end points (OSM).
    With ellipsoid=True the OurAirports MSL elevations are converted to WGS84 ellipsoid heights with the
    EGM96 geoid (what CesiumJS / Google 3D Tiles use); the studio can then refine them on the 3D mesh."""
    if centerline:
        tlat, tlon, flat, flon = centerline
    else:
        tlat, tlon, flat, flon = row["thr_lat"], row["thr_lon"], row["far_lat"], row["far_lon"]
    if None in (tlat, tlon, flat, flon):
        return None
    W = float(width or row["width_m"] or 45.0)
    kx = math.radians(1) * EARTH_R * math.cos(math.radians(tlat))
    ky = math.radians(1) * EARTH_R
    dx, dy = (flon - tlon) * kx, (flat - tlat) * ky
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L                       # along the landing direction (east, north)
    rx, ry = uy, -ux                              # to the right
    d0 = (row.get("displaced_m") or 0.0) if use_displaced else 0.0
    he = row.get("thr_elev_m") or 0.0
    hf = row.get("far_elev_m") if row.get("far_elev_m") is not None else he
    if ellipsoid:
        n = geoid_undulation(tlat, tlon)
        if n is not None:
            he, hf = he + n, hf + n
    he_d = he + (hf - he) * (d0 / L if L else 0)

    def pt(along, side, h):
        x, y = ux * along + rx * side, uy * along + ry * side
        return [round(tlat + y / ky, 8), round(tlon + x / kx, 8), round(h, 2)]
    return [pt(d0, -W / 2, he_d), pt(d0, W / 2, he_d), pt(L, W / 2, hf), pt(L, -W / 2, hf)]


def osm_check(row, download=True, log=print):
    """Match the runway end with OpenStreetMap (cached): OSM centreline, width, offset from OurAirports
    and which lights are mapped around it."""
    import env_lights
    if row.get("thr_lat") is None:
        lat, lon = row["airport_lat"], row["airport_lon"]
    else:
        lat, lon = (row["thr_lat"] + row["far_lat"]) / 2, (row["thr_lon"] + row["far_lon"]) / 2
    osm = env_lights.fetch_osm(round(lat, 3), round(lon, 3), 5000, 5000, download=download, log=log)
    if osm is None:
        return {"ok": False, "reason": "No OpenStreetMap data (offline or the servers did not answer)."}
    geo = env_lights.LocalGeo(row["thr_lat"] or lat, row["thr_lon"] or lon)
    hdg = math.radians(row["heading_true"] or 0)
    fwd, right = (math.sin(hdg), math.cos(hdg)), (math.cos(hdg), -math.sin(hdg))
    best = None
    for el in osm.get("elements", []):
        t = el.get("tags", {})
        if el.get("type") != "way" or t.get("aeroway") != "runway" or t.get("runway") == "displaced_threshold":
            continue
        g = el.get("geometry") or []
        if len(g) < 2:
            continue
        a, b = g[0], g[-1]
        ax, ay = geo.xy(a["lat"], a["lon"])
        bx, by = geo.xy(b["lat"], b["lon"])
        if (bx - ax) * fwd[0] + (by - ay) * fwd[1] < 0:
            a, b, ax, ay, bx, by = b, a, bx, by, ax, ay
        ohdg = _bearing(a["lat"], a["lon"], b["lat"], b["lon"])
        dh = abs((ohdg - math.degrees(hdg) + 180) % 360 - 180)
        lat_off = float(ax * right[0] + ay * right[1])
        along_off = float(ax * fwd[0] + ay * fwd[1])
        score = dh * 10 + abs(lat_off)
        if dh < 8 and abs(lat_off) < 150 and (best is None or score < best[0]):
            best = (score, a, b, t, dh, lat_off, along_off, ohdg)
    if best is None:
        return {"ok": False, "reason": "This runway was not found in OpenStreetMap."}
    _, a, b, t, dh, lat_off, along_off, ohdg = best
    # lights mapped within the runway area (+ approach zone)
    ax, ay = geo.xy(a["lat"], a["lon"])
    bx, by = geo.xy(b["lat"], b["lon"])
    L = math.hypot(bx - ax, by - ay)
    counts = {}
    for el in osm.get("elements", []):
        tt = el.get("tags", {})
        if el.get("type") != "node":
            continue
        kind = tt.get("navigationaid") or (tt.get("aeroway") if tt.get("aeroway") == "papi" else None)
        if not kind:
            continue
        x, y = geo.xy(el["lat"], el["lon"])
        s = (x - ax) * fwd[0] + (y - ay) * fwd[1]
        d = abs((x - ax) * right[0] + (y - ay) * right[1])
        if -1000 < s < L + 100 and d < 200:
            counts[kind] = counts.get(kind, 0) + 1
    width = env_lights._width(t, row.get("width_m") or 45.0)
    return {
        "ok": True, "ref": t.get("ref", ""), "width_m": width, "heading_true": round(ohdg, 2),
        "heading_diff_deg": round(dh, 2), "lateral_offset_m": round(lat_off, 1), "along_offset_m": round(along_off, 1),
        "centerline": [a["lat"], a["lon"], b["lat"], b["lon"]], "length_m": round(L, 1),
        "lights": counts, "runway_lights_mapped": counts.get("rwe", 0) + counts.get("rwc", 0) >= 20,
        "approach_lights_mapped": counts.get("als", 0) > 10, "papi_mapped": counts.get("papi", 0) > 0,
        "credit": env_lights.CREDITS["osm"],
    }


def main():
    ap = argparse.ArgumentParser(description="Local runway database from OurAirports (public domain)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("update", help="download the OurAirports CSVs and rebuild cache/runways.sqlite")
    sub.add_parser("build", help="rebuild the database from the CSVs already downloaded")
    s = sub.add_parser("search", help="search runway ends")
    s.add_argument("q", nargs="*")
    s.add_argument("--country")
    a = ap.parse_args()
    if a.cmd == "update":
        update()
    elif a.cmd == "build":
        build()
    else:
        res = search(" ".join(a.q), country=a.country or "")
        print(f"{res['total']} results")
        for r in res["rows"]:
            print(f"{r['icao']:6} {r['end_ident']:4} {r['airport'][:40]:40} {r['country']} "
                  f"{(r['length_m'] or 0):6.0f} x {(r['width_m'] or 0):3.0f} m  {r['surface_cat']}")


if __name__ == "__main__":
    main()

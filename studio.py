#!/usr/bin/env python3
"""
studio.py
Approach Studio: local web UI for approach_gen.py.

  python studio.py [--port 8000]
  -> open http://127.0.0.1:8000 in Chrome or Edge

Runs the same approach_gen.py commands (plan, overlay, video) as subprocesses and shows
their output live, lets you edit and visualize the trajectory, mark the runway corners and
render the frames with CesiumJS. Runs live in runs/<name>/, saved configs in configs/.
Only the Python standard library is used here (plus approach_gen.py's numpy).
"""
import argparse
import contextlib
import io
import json
import mimetypes
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit

import approach_gen
import runway_db

HERE = Path(__file__).resolve().parent
STATIC = HERE / "studio"
RUNS = HERE / "runs"
CONFIGS = HERE / "configs"
NAME_OK = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,79}$")
FRAME_OK = re.compile(r"^frame_\d{5}\.png$")
PROGRESS = re.compile(r"^progress (\d+)/(\d+)(?: (\S+))?")
MODES = {"plan", "overlay", "video"} | ({"read", "capture"} if sys.platform == "win32" else set())

mimetypes.add_type("text/javascript", ".js")
mimetypes.add_type("text/css", ".css")
mimetypes.add_type("video/mp4", ".mp4")


class ApiError(Exception):
    def __init__(self, status, msg):
        super().__init__(msg)
        self.status = status


def check_name(name, what="name"):
    if not name or not NAME_OK.match(name):
        raise ApiError(400, f"Invalid {what} {name!r}: use letters, digits, '_', '-' or '.'")
    return name


def run_dir(name):
    return RUNS / check_name(name, "run name")


def rel(p):
    try:
        return Path(p).resolve().relative_to(HERE).as_posix()
    except ValueError:
        return str(p)


# =============================================================================
# Jobs: approach_gen.py subprocesses with live output
# =============================================================================
class Job:
    def __init__(self, run, mode, cmd, display):
        self.id = uuid.uuid4().hex[:12]
        self.run, self.mode, self.cmd, self.display = run, mode, cmd, display
        self.lines, self.status, self.code = [], "running", None
        self.progress = None          # [k, n, what]
        self.started, self.ended = time.time(), None
        self.cond = threading.Condition()
        self.proc = None

    def info(self):
        return {"id": self.id, "run": self.run, "mode": self.mode, "command": self.display,
                "status": self.status, "code": self.code, "progress": self.progress,
                "started": self.started, "ended": self.ended, "lines": len(self.lines)}

    def start(self):
        env = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONIOENCODING="utf-8", APPROACH_GEN_PROGRESS="1")
        self.proc = subprocess.Popen(self.cmd, cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, text=True, encoding="utf-8",
                                     errors="replace", bufsize=1, env=env)
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        for line in self.proc.stdout:
            line = line.rstrip("\n")
            if not line.strip():
                continue
            m = PROGRESS.match(line)
            with self.cond:
                if m:
                    self.progress = [int(m.group(1)), int(m.group(2)), m.group(3) or ""]
                else:
                    self.lines.append(line)
                self.cond.notify_all()
        code = self.proc.wait()
        with self.cond:
            self.code = code
            if self.status != "cancelled":
                self.status = "done" if code == 0 else "failed"
            self.ended = time.time()
            self.cond.notify_all()

    def cancel(self):
        if self.status == "running" and self.proc:
            self.status = "cancelled"
            self.proc.terminate()


JOBS = {}
JOBS_LOCK = threading.Lock()


def start_runway_db_job():
    """Download OurAirports and rebuild the local runway database (python runway_db.py update)."""
    with JOBS_LOCK:
        for j in JOBS.values():
            if j.mode == "runway_db" and j.status == "running":
                raise ApiError(409, "The runway database is already being updated.")
    cmd = [sys.executable, "-u", str(HERE / "runway_db.py"), "update"]
    job = Job("", "runway_db", cmd, "python runway_db.py update")
    with JOBS_LOCK:
        JOBS[job.id] = job
    job.lines.append(f"$ {job.display}")
    job.start()
    return job.info()


def _flag(v):
    return None if v in (None, "", "any") else v in ("1", "true", "yes")


def runway_detail(end_id, use_osm=False, use_displaced=True):
    row = runway_db.get(end_id)
    if row is None:
        raise ApiError(404, "Runway not found")
    n = runway_db.geoid_undulation(row["thr_lat"] or row["airport_lat"], row["thr_lon"] or row["airport_lon"])
    out = {"row": row, "credit": runway_db.CREDIT, "osm": None, "geoid_m": n,
           "height_ref": "ellipsoid (EGM96)" if n is not None else "MSL (geoid unavailable)"}
    if use_osm:
        osm = runway_db.osm_check(row, download=True)
        out["osm"] = osm
        if osm.get("ok"):
            # OSM usually draws the runway from the (displaced) threshold already
            starts_at_thr = abs(osm["along_offset_m"] - (row.get("displaced_m") or 0)) < 150
            out["corners"] = runway_db.corners(row, use_displaced=use_displaced and not starts_at_thr,
                                               width=osm["width_m"], centerline=osm["centerline"])
            out["source"] = "OpenStreetMap centreline"
            return out
    out["corners"] = runway_db.corners(row, use_displaced=use_displaced)
    out["source"] = "OurAirports"
    return out


def start_job(body):
    run = check_name(body.get("run"), "run name")
    mode = body.get("mode")
    if mode not in MODES:
        raise ApiError(400, f"Unsupported mode {mode!r}")
    with JOBS_LOCK:
        for j in JOBS.values():
            if j.run == run and j.status == "running":
                raise ApiError(409, f"A '{j.mode}' job is already running for this run.")
    out = run_dir(run)
    out.mkdir(parents=True, exist_ok=True)
    if body.get("config") is not None:
        save_run_config(run, body["config"])
    cfg_path = out / "config.json"
    opts = body.get("options") or {}

    args = [mode, "--out", rel(out)]
    if cfg_path.exists():
        args += ["--config", rel(cfg_path)]
    if mode == "plan" and opts.get("preview"):
        args.append("--preview")
    if mode in ("overlay", "video"):
        frames = check_name(opts.get("frames", "cesium_frames"), "frames folder")
        args += ["--frames", frames]
    if mode == "overlay":
        args += ["--labels", check_name(opts.get("labels", "labels_plan.csv"), "labels file")]
    if mode == "video" and opts.get("overlay"):
        args.append("--overlay")
    if mode == "capture" and opts.get("resume"):
        args.append("--resume")

    cmd = [sys.executable, "-u", str(HERE / "approach_gen.py")] + args
    display = "python approach_gen.py " + " ".join(args)
    job = Job(run, mode, cmd, display)
    with JOBS_LOCK:
        JOBS[job.id] = job
    job.lines.append(f"$ {display}")
    job.start()
    return job.info()


# =============================================================================
# Runs and configs
# =============================================================================
def _dump(cfg):
    return json.dumps(cfg, indent=2, ensure_ascii=False) + "\n"


def save_run_config(run, cfg):
    if not isinstance(cfg, dict):
        raise ApiError(400, "config must be a JSON object")
    out = run_dir(run)
    out.mkdir(parents=True, exist_ok=True)
    p = out / "config.json"
    txt = _dump(cfg)
    changed = not p.exists() or p.read_text(encoding="utf-8") != txt
    if changed:                       # keep the mtime when nothing changed (stale detection)
        p.write_text(txt, encoding="utf-8")
    return {"saved": True, "changed": changed, "path": rel(p)}


def _frame_dirs(d):
    out = {}
    for sub in sorted(x for x in d.iterdir() if x.is_dir()):
        n = sum(1 for _ in sub.glob("frame_*.png"))
        if n:
            out[sub.name] = n
    return out


def run_status(name):
    d = run_dir(name)
    if not d.is_dir():
        raise ApiError(404, f"Run {name!r} does not exist")

    def mt(p):
        return p.stat().st_mtime if p.exists() else None

    labels = d / "labels_plan.csv"
    n_planned = 0
    if labels.exists():
        with open(labels, encoding="utf-8") as f:
            n_planned = max(0, sum(1 for _ in f) - 1)
    frames = _frame_dirs(d)
    cfg_t, lab_t = mt(d / "config.json"), mt(labels)
    thumb = None
    for sub in ("cesium_frames", "frames", "preview"):
        if sub in frames:
            files = sorted((d / sub).glob("frame_*.png"))
            thumb = f"/runs/{name}/{sub}/{files[len(files) // 2].name}"
            break
    return {
        "name": name, "path": rel(d), "modified": max([t for t in (mt(d), cfg_t, lab_t) if t] or [0]),
        "has_config": cfg_t is not None, "has_plan": lab_t is not None and (d / "cesium_poses.json").exists(),
        "plan_stale": bool(cfg_t and lab_t and cfg_t > lab_t + 0.5),
        "planned_frames": n_planned, "frames": frames,
        "has_labels_msfs": (d / "labels.csv").exists(),
        "videos": {p.name: {"size": p.stat().st_size, "mtime": p.stat().st_mtime}
                   for p in sorted(d.glob("*.mp4"))},
        "thumbnail": thumb,
        "plan_mtime": mt(d / "cesium_poses.json"),     # lets the page notice a re-plan
        "jobs": [j.info() for j in JOBS.values() if j.run == name][-5:],
    }


def list_runs():
    RUNS.mkdir(exist_ok=True)
    out = []
    for d in RUNS.iterdir():
        if d.is_dir() and NAME_OK.match(d.name):
            try:
                out.append(run_status(d.name))
            except (ApiError, OSError):
                pass
    return sorted(out, key=lambda r: -r["modified"])


# =============================================================================
# GPU detection (to size the CesiumJS tile cache; browsers do not expose GPU memory)
# =============================================================================
DISPLAY_CLASS = r"SYSTEM\CurrentControlSet\Control\Class\{4d36e968-e325-11ce-bfc1-08002be10318}"


def _reg_int(value):
    """Registry memory sizes come as REG_QWORD/REG_DWORD (int) or REG_BINARY (little-endian bytes)."""
    if isinstance(value, int):
        return value
    if isinstance(value, (bytes, bytearray)) and value:
        return int.from_bytes(bytes(value[:8]), "little")
    return None


def _gpus_windows(winreg=None):
    if winreg is None:
        import winreg  # noqa: PLW0621 - Windows only
    out = []
    try:
        root = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, DISPLAY_CLASS)
    except OSError:
        return out
    k = 0
    while True:
        try:
            sub = winreg.EnumKey(root, k)
        except OSError:
            break
        k += 1
        if not sub.isdigit():
            continue
        try:
            key = winreg.OpenKey(root, sub)
        except OSError:
            continue
        vals = {}
        for name in ("DriverDesc", "HardwareInformation.qwMemorySize", "HardwareInformation.MemorySize"):
            try:
                vals[name] = winreg.QueryValueEx(key, name)[0]
            except OSError:
                pass
        mem = _reg_int(vals.get("HardwareInformation.qwMemorySize")) or _reg_int(vals.get("HardwareInformation.MemorySize"))
        if vals.get("DriverDesc") and mem:
            out.append({"name": str(vals["DriverDesc"]).strip(), "vram_mb": int(mem // 2 ** 20), "source": "registry"})
    return out


def _parse_nvidia_smi(text):
    out = []
    for line in text.strip().splitlines():
        parts = [x.strip() for x in line.rsplit(",", 1)]
        if len(parts) == 2 and parts[1].replace(".", "", 1).isdigit():
            out.append({"name": parts[0], "vram_mb": int(float(parts[1])), "source": "nvidia-smi"})
    return out


def _gpus_nvidia_smi():
    exe = shutil.which("nvidia-smi")
    if not exe:
        return []
    try:
        r = subprocess.run([exe, "--query-gpu=name,memory.total", "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, timeout=3)
        return _parse_nvidia_smi(r.stdout) if r.returncode == 0 else []
    except (OSError, subprocess.SubprocessError):
        return []


def _gpus_linux_drm():
    out = []
    for f in sorted(Path("/sys/class/drm").glob("card*/device/mem_info_vram_total")):
        try:
            mem = int(f.read_text().strip())
        except (OSError, ValueError):
            continue
        name = "GPU " + f.parent.parent.name
        try:
            name = (f.parent / "product_name").read_text().strip() or name
        except OSError:
            pass
        out.append({"name": name, "vram_mb": mem // 2 ** 20, "source": "sysfs"})
    return out


_GPU_CACHE = None


def detect_gpus():
    """Installed GPUs with their dedicated memory, best effort, stdlib only. Cached."""
    global _GPU_CACHE
    if _GPU_CACHE is None:
        found = []
        if sys.platform == "win32":
            try:
                found += _gpus_windows()
            except Exception:   # noqa: BLE001 - detection must never break the studio
                pass
        found += _gpus_nvidia_smi()
        if sys.platform.startswith("linux"):
            found += _gpus_linux_drm()
        best = {}
        for g in found:                  # same GPU from several sources: keep the largest figure
            key = g["name"].lower()
            if key not in best or g["vram_mb"] > best[key]["vram_mb"]:
                best[key] = g
        _GPU_CACHE = sorted(best.values(), key=lambda g: -g["vram_mb"])
    return _GPU_CACHE


def list_configs():
    items = []
    for p in sorted(HERE.glob("*.json")):
        items.append({"name": p.stem, "file": rel(p), "builtin": True})
    CONFIGS.mkdir(exist_ok=True)
    for p in sorted(CONFIGS.glob("*.json")):
        items.append({"name": p.stem, "file": rel(p), "builtin": False})
    return items


def config_path(name):
    check_name(name, "config name")
    for p in (CONFIGS / f"{name}.json", HERE / f"{name}.json"):
        if p.exists():
            return p
    raise ApiError(404, f"Config {name!r} not found")


# =============================================================================
# HTTP
# =============================================================================
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "ApproachStudio/1.0"

    # ---- helpers ----
    def _send(self, status, body=b"", ctype="application/json; charset=utf-8", extra=None):
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if self.command != "HEAD" and body:
            self.wfile.write(body)

    def _json(self, obj, status=200):
        self._send(status, json.dumps(obj, ensure_ascii=False, default=float).encode("utf-8"))

    def _body(self):
        n = int(self.headers.get("Content-Length", 0))
        return self.rfile.read(n) if n else b""

    def _body_json(self):
        try:
            return json.loads(self._body() or b"{}")
        except json.JSONDecodeError as e:
            raise ApiError(400, f"Invalid JSON: {e}")

    def log_message(self, fmt, *args):
        if self.command == "GET" and not self.path.startswith("/api/jobs"):
            return  # keep the console readable: only show POSTs and errors
        if self.path.startswith("/runs/") and "/save/" in self.path:
            return
        sys.stderr.write("%s - %s\n" % (self.log_date_time_string(), fmt % args))

    def log_error(self, fmt, *args):
        sys.stderr.write("%s - %s\n" % (self.log_date_time_string(), fmt % args))

    def _dispatch(self, method):
        url = urlsplit(self.path)
        path = unquote(url.path)
        query = {k: v[-1] for k, v in parse_qs(url.query).items()}
        try:
            if path.startswith("/api/"):
                with contextlib.redirect_stdout(io.StringIO()):   # approach_gen prints are for the CLI
                    return self._api(method, path[5:].strip("/").split("/"), query)
            if path.startswith("/runs/") and method == "POST":
                return self._save_frame(path)
            if method in ("GET", "HEAD"):
                return self._static(path)
            raise ApiError(405, "Method not allowed")
        except ApiError as e:
            self._json({"error": str(e)}, e.status)
        except SystemExit as e:         # approach_gen raises SystemExit with a readable message
            self._json({"error": str(e)}, 400)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as e:          # noqa: BLE001 - report anything to the UI
            import traceback
            traceback.print_exc()
            self._json({"error": f"{type(e).__name__}: {e}"}, 500)

    def do_GET(self):
        self._dispatch("GET")

    def do_HEAD(self):
        self._dispatch("HEAD")

    def do_POST(self):
        self._dispatch("POST")

    def do_DELETE(self):
        self._dispatch("DELETE")

    # ---- API ----
    def _api(self, method, parts, query):
        head = parts[0]
        if head == "runways":
            sub = parts[1] if len(parts) > 1 else ""
            if sub == "status" and method == "GET":
                return self._json(runway_db.status())
            if sub == "update" and method == "POST":
                return self._json(start_runway_db_job())
            if sub == "countries" and method == "GET":
                return self._json(runway_db.countries())
            if sub == "regions" and method == "GET":
                return self._json(runway_db.regions(query.get("country", "")))
            if sub == "search" and method == "GET":
                lst = lambda k: [x for x in query.get(k, "").split(",") if x]
                return self._json(runway_db.search(
                    q=query.get("q", ""), country=query.get("country", ""), region=query.get("region", ""),
                    types=lst("type"), surfaces=lst("surface"), lighted=_flag(query.get("lighted")),
                    scheduled=_flag(query.get("scheduled")), has_coords=_flag(query.get("has_coords")),
                    min_len=query.get("min_len") or None, max_len=query.get("max_len") or None,
                    min_width=query.get("min_width") or None, include_closed=query.get("closed") == "1",
                    sort=query.get("sort", ""), limit=min(200, int(query.get("limit", 50))),
                    offset=int(query.get("offset", 0))))
            if sub.isdigit() and method == "GET":
                return self._json(runway_detail(int(sub), use_osm=len(parts) > 2 and parts[2] == "osm",
                                                use_displaced=query.get("displaced", "1") == "1"))
        if head == "gpu" and method == "GET":
            return self._json({"gpus": detect_gpus()})
        if head == "defaults" and method == "GET":
            return self._json({"config": approach_gen.CONFIG, "platform": sys.platform,
                               "modes": sorted(MODES)})
        if head == "simulate" and method == "POST":
            body = self._body_json()
            cfg = approach_gen.load_config(override=body.get("config") or {})
            return self._json(approach_gen.simulate(cfg, int(body.get("max_points", 900))))
        if head == "frame" and method == "POST":
            body = self._body_json()
            cfg = approach_gen.load_config(override=body.get("config") or {})
            return self._json(approach_gen.frame_detail(cfg, int(body.get("i", 0))))
        if head == "sun_presets" and method == "POST":
            cfg = approach_gen.load_config(override=self._body_json().get("config") or {})
            return self._json(approach_gen.sun_presets(cfg))
        if head == "configs":
            if len(parts) == 1 and method == "GET":
                return self._json(list_configs())
            name = parts[1] if len(parts) > 1 else ""
            if method == "GET":
                return self._json(json.loads(config_path(name).read_text(encoding="utf-8")))
            if method == "POST":
                cfg = self._body_json()
                CONFIGS.mkdir(exist_ok=True)
                p = CONFIGS / f"{check_name(name, 'config name')}.json"
                p.write_text(_dump(cfg), encoding="utf-8")
                return self._json({"saved": True, "file": rel(p)})
        if head == "runs":
            if len(parts) == 1 and method == "GET":
                return self._json(list_runs())
            name = parts[1] if len(parts) > 1 else ""
            sub = parts[2] if len(parts) > 2 else ""
            if method == "GET" and not sub:
                return self._json(run_status(name))
            if method == "GET" and sub == "config":
                p = run_dir(name) / "config.json"
                if not p.exists():
                    raise ApiError(404, "This run has no config.json yet")
                return self._json(json.loads(p.read_text(encoding="utf-8")))
            if method == "POST" and sub == "config":
                return self._json(save_run_config(name, self._body_json()))
            if method == "POST" and not sub:
                d = run_dir(name)
                d.mkdir(parents=True, exist_ok=True)
                body = self._body_json()
                if body.get("config") is not None:
                    save_run_config(name, body["config"])
                return self._json(run_status(name))
            if method == "GET" and sub == "frames":
                folder = check_name(query.get("dir", "cesium_frames"), "frames folder")
                d = run_dir(name) / folder
                files = sorted(p.name for p in d.glob("frame_*.png")) if d.is_dir() else []
                return self._json(files)
        if head == "jobs":
            if len(parts) == 1 and method == "GET":
                return self._json([j.info() for j in JOBS.values()][-30:])
            if len(parts) == 1 and method == "POST":
                return self._json(start_job(self._body_json()))
            job = JOBS.get(parts[1]) if len(parts) > 1 else None
            if job is None:
                raise ApiError(404, "Unknown job")
            sub = parts[2] if len(parts) > 2 else ""
            if method == "GET" and not sub:
                return self._json(dict(job.info(), log=job.lines))
            if method == "GET" and sub == "events":
                return self._events(job, int(query.get("from", 0)))
            if method == "POST" and sub == "cancel":
                job.cancel()
                return self._json(job.info())
        raise ApiError(404, f"Unknown endpoint /api/{'/'.join(parts)}")

    def _events(self, job, start):
        """Server-sent events: log lines, progress and the final status."""
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        sent, last_prog = start, None

        def emit(event, data):
            self.wfile.write(f"event: {event}\ndata: {json.dumps(data)}\n\n".encode("utf-8"))

        try:
            while True:
                with job.cond:
                    if sent >= len(job.lines) and job.progress == last_prog and job.status == "running":
                        job.cond.wait(timeout=15)
                    lines, prog, info = job.lines[sent:], job.progress, job.info()
                for ln in lines:
                    emit("log", ln)
                sent += len(lines)
                new_prog = prog != last_prog
                if new_prog:
                    emit("progress", prog)
                    last_prog = prog
                if info["status"] != "running" and sent >= len(job.lines):
                    emit("end", info)
                    self.wfile.flush()
                    return
                if not lines and not new_prog:
                    self.wfile.write(b": keep-alive\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            return

    # ---- files ----
    def _save_frame(self, path):
        m = re.match(r"^/runs/([^/]+)/save/([^/]+)$", path)
        if not m or not FRAME_OK.match(m.group(2)):
            raise ApiError(400, "invalid name")
        data = self._body()
        out = run_dir(m.group(1)) / "cesium_frames"
        out.mkdir(parents=True, exist_ok=True)
        (out / m.group(2)).write_bytes(data)
        self._send(204)

    def _static(self, path):
        if path.startswith("/runs/"):
            parts = path[len("/runs/"):].split("/")
            base = run_dir(parts[0])
            target = (base / "/".join(parts[1:])).resolve()
        else:
            base = STATIC
            target = (STATIC / (path.lstrip("/") or "index.html")).resolve()
        if base.resolve() not in target.parents and target != base.resolve():
            raise ApiError(403, "Forbidden")
        if target.is_dir():
            target = target / "index.html"
        if not target.is_file():
            raise ApiError(404, f"Not found: {path}")
        self._file(target)

    def _file(self, p):
        size = p.stat().st_size
        ctype = mimetypes.guess_type(p.name)[0] or "application/octet-stream"
        start, end, status = 0, size - 1, 200
        rng = self.headers.get("Range")
        m = re.match(r"bytes=(\d*)-(\d*)$", rng or "")
        if m and size:
            if m.group(1):
                start = int(m.group(1))
                end = int(m.group(2)) if m.group(2) else size - 1
            else:                                   # suffix range: last N bytes
                start = max(0, size - int(m.group(2) or 0))
            end = min(end, size - 1)
            if start > end:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
            status = 206
        length = end - start + 1 if size else 0
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(length))
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Cache-Control", "no-store")
        if status == 206:
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.end_headers()
        if self.command == "HEAD":
            return
        with open(p, "rb") as f:
            f.seek(start)
            left = length
            while left > 0:
                chunk = f.read(min(1 << 20, left))
                if not chunk:
                    break
                self.wfile.write(chunk)
                left -= len(chunk)


def main():
    ap = argparse.ArgumentParser(description="Approach Studio: web UI for approach_gen.py")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1", help="interface to listen on (default: local only)")
    a = ap.parse_args()
    RUNS.mkdir(exist_ok=True)
    CONFIGS.mkdir(exist_ok=True)
    srv = None
    for port in range(a.port, a.port + 10):
        try:
            srv = ThreadingHTTPServer((a.host, port), Handler)
            break
        except OSError:
            print(f"[warning] Port {port} is busy. Trying {port + 1}...")
    if srv is None:
        raise SystemExit("No free ports. Close the other servers and try again.")
    srv.daemon_threads = True
    print(f"Runs:    {RUNS}")
    print(f"Configs: {CONFIGS}")
    print(f"\n>>> Approach Studio: open http://{a.host}:{port}  (Ctrl+C to stop)\n")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for j in list(JOBS.values()):
            j.cancel()


if __name__ == "__main__":
    main()

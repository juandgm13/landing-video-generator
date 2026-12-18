#!/usr/bin/env python3
"""
serve_capture.py
Servidor local para cesium_render.html: sirve la página y la carpeta de la ejecución,
y guarda en disco los frames que envía el navegador.

  python serve_capture.py --run runs/cesium_01 [--port 8000]
  -> abre http://localhost:8000 en Chrome
Los frames se guardan en <run>/cesium_frames/.
"""
import argparse
import re
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
NAME_OK = re.compile(r"^frame_\d{5}\.png$")


class Handler(SimpleHTTPRequestHandler):
    run_dir: Path = None

    def translate_path(self, path):
        path = path.split("?", 1)[0].split("#", 1)[0]
        if path in ("/", "/index.html"):
            return str(HERE / "cesium_render.html")
        if path.startswith("/run/"):
            return str(self.run_dir / path[len("/run/"):])
        return str(HERE / path.lstrip("/"))

    def do_POST(self):
        m = re.match(r"^/save/(.+)$", self.path)
        if not m or not NAME_OK.match(m.group(1)):
            self.send_error(400, "nombre no válido")
            return
        n = int(self.headers.get("Content-Length", 0))
        data = self.rfile.read(n)
        out = self.run_dir / "cesium_frames"
        out.mkdir(exist_ok=True)
        (out / m.group(1)).write_bytes(data)
        self.send_response(204)
        self.end_headers()

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, fmt, *args):
        if self.command == "POST":
            return  # no llenar la consola con cada frame
        super().log_message(fmt, *args)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="carpeta generada por 'approach_gen.py plan'")
    ap.add_argument("--port", type=int, default=8000)
    a = ap.parse_args()
    run = Path(a.run).resolve()
    run.mkdir(parents=True, exist_ok=True)
    if not (run / "cesium_poses.json").exists():
        print(f"[aviso] Aún no hay {run / 'cesium_poses.json'}: solo funcionará el modo "
              f"'Marcar esquinas'. Para renderizar, ejecuta antes: "
              f"python approach_gen.py plan --out {a.run}")
    Handler.run_dir = run
    srv = None
    for port in range(a.port, a.port + 10):
        try:
            srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
            break
        except OSError:
            print(f"[aviso] El puerto {port} está ocupado (¿otro servidor abierto en otra terminal?). "
                  f"Probando el {port + 1}...")
    if srv is None:
        raise SystemExit("No hay puertos libres. Cierra las otras terminales con el servidor y repite.")
    print(f"Página: {HERE / 'cesium_render.html'}")
    print(f"Datos : {run}")
    print(f"\n>>> Abre http://127.0.0.1:{port}  (Ctrl+C para parar)\n")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

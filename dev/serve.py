"""Serve TinyFC Mission Control with a simulated board, for testing without hardware.

    py dev/serve.py            then open http://127.0.0.1:8765/

The page is public/ as deployed, except that index.html also loads dev/fake.js, which stands in for the ST-Link
and a TinyFC on firmware v7 (rocking slowly, so the 3D view moves). Put an exported recording at dev/sample.bin to
have something to export; without one the simulated flash is blank.
"""
import http.server, os, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8765


class Handler(http.server.SimpleHTTPRequestHandler):
    def translate_path(self, path):
        path = path.split("?")[0].split("#")[0]
        if path.startswith("/dev/"):
            return os.path.join(ROOT, "dev", os.path.basename(path))
        return os.path.join(ROOT, "public", *[p for p in path.split("/") if p and p != ".."])

    def do_GET(self):
        p = self.path.split("?")[0]
        if p in ("/", "/index.html"):
            html = open(os.path.join(ROOT, "public", "index.html"), encoding="utf-8").read()
            html = html.replace('<script src="stlink.js"></script>', '<script src="stlink.js"></script>\n<script src="/dev/fake.js"></script>')
            body = html.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif p == "/sw.js":
            self.send_error(404, "no service worker in dev")      # so nothing is cached while testing
        else:
            super().do_GET()

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        for name, value in SITE_HEADERS:                         # the same security headers as on Cloudflare
            self.send_header(name, value)
        super().end_headers()


def site_headers():
    """The headers public/_headers sets for every path (/*), so testing here catches what production would block."""
    out, on = [], False
    for line in open(os.path.join(ROOT, "public", "_headers"), encoding="utf-8"):
        if not line.strip() or line.startswith("#"):
            continue
        if not line[0].isspace():
            on = line.strip() == "/*"
        elif on:
            name, value = line.strip().split(":", 1)
            out.append((name, value.strip()))
    return out


SITE_HEADERS = site_headers()


print("TinyFC Mission Control with a simulated board: http://127.0.0.1:%d/  (in the console: useDevice({productId: 0x374b}))" % PORT)
http.server.ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()

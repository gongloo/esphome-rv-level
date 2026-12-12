#!/usr/bin/env python3
"""Local preview server and 2x retina screenshot generator for RV Level."""

import argparse
import glob
import http.server
import json
import os
import shutil
import socketserver
import subprocess
import sys
import threading
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HTDOCS_DIR = os.path.join(REPO_ROOT, "data", "htdocs")


def find_meshopt_decoder():
    matches = sorted(
        glob.glob(os.path.join(REPO_ROOT, ".esphome", "web_host", "*", "js", "meshopt_decoder_reference.js"))
    )
    return matches[-1] if matches else None


def find_chrome():
    candidates = [
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
        shutil.which("google-chrome"),
        shutil.which("chromium"),
        shutil.which("chromium-browser"),
    ]
    for path in candidates:
        if path and os.path.exists(path):
            return path
    return None


def make_handler(meshopt_path, pitch, roll, heading, scale, settle_sec):
    class DevHandler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=HTDOCS_DIR, **kwargs)

        def log_message(self, fmt, *args):
            # Keep output quiet during screenshot runs
            if not getattr(self.server, "quiet", False):
                super().log_message(fmt, *args)

        def translate_path(self, path):
            clean = path.split("?", 1)[0].split("#", 1)[0]
            if clean == "/meshopt_decoder.js" and meshopt_path:
                return meshopt_path
            return super().translate_path(path)

        def do_GET(self):
            clean = self.path.split("?", 1)[0].split("#", 1)[0]
            if clean == "/wait.png":
                time.sleep(settle_sec)
                self.send_response(204)
                self.end_headers()
                return

            if clean == "/level_shot.html":
                with open(os.path.join(HTDOCS_DIR, "level.html"), "rb") as f:
                    body = (
                        f.read()
                        .replace(b"</head>", f"<style>html{{zoom:{scale};}}</style></head>".encode())
                        .replace(b"window.devicePixelRatio || 1", str(scale).encode())
                        .replace(b"</body>", b'<img src="/wait.png" alt=""></body>')
                    )
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if clean == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                events = [
                    {"id": "sensor/Van Pitch", "value": pitch},
                    {"id": "sensor/Van Roll", "value": roll},
                    {"id": "sensor/Van Heading", "value": heading},
                    {"id": "binary_sensor/Van Heading Valid", "value": True},
                ]
                payload = "".join(f"event: state\ndata: {json.dumps(e)}\n\n" for e in events).encode("utf-8")
                try:
                    self.wfile.write(payload)
                    self.wfile.flush()
                    while True:
                        time.sleep(10)
                        self.wfile.write(b"event: ping\ndata: {}\n\n")
                        self.wfile.flush()
                except OSError:
                    pass
                return

            super().do_GET()

    return DevHandler


class QuietTCPServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def handle_error(self, request, client_address):
        _, exc, _ = sys.exc_info()
        if isinstance(exc, (ConnectionResetError, BrokenPipeError)):
            return
        super().handle_error(request, client_address)


def run_screenshot(args, meshopt_path):
    chrome = find_chrome()
    if not chrome:
        print("Error: Google Chrome / Chromium not found.", file=sys.stderr)
        sys.exit(1)

    out_path = os.path.abspath(os.path.join(REPO_ROOT, args.out) if not os.path.isabs(args.out) else args.out)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    handler = make_handler(meshopt_path, args.pitch, args.roll, args.heading, args.scale, args.settle)
    with QuietTCPServer(("127.0.0.1", 0), handler) as httpd:
        httpd.quiet = True
        port = httpd.server_address[1]
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()

        phys_w = args.width * args.scale
        phys_h = args.height * args.scale
        timeout_ms = int((args.settle + 3.5) * 1000)
        url = f"http://127.0.0.1:{port}/level_shot.html"
        cmd = [
            chrome,
            "--headless=new",
            f"--window-size={phys_w},{phys_h}",
            f"--timeout={timeout_ms}",
            f"--screenshot={out_path}",
            url,
        ]
        res = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        httpd.shutdown()
        if res.returncode != 0 or not os.path.exists(out_path):
            print(res.stderr, file=sys.stderr)
            sys.exit(res.returncode or 1)
        print(f"Saved {phys_w}x{phys_h} ({args.scale}x of {args.width}x{args.height}) screenshot to {out_path}")


def main():
    parser = argparse.ArgumentParser(description="RV Level local dev server & screenshot tool")
    parser.add_argument("--screenshot", action="store_true", help="Capture 2x retina screenshot and exit")
    parser.add_argument("--port", type=int, default=8123, help="HTTP server port (default: 8123)")
    parser.add_argument("--pitch", type=float, default=-2.4, help="Mock live SSE pitch in degrees")
    parser.add_argument("--roll", type=float, default=-1.2, help="Mock live SSE roll in degrees")
    parser.add_argument("--heading", type=float, default=312.0, help="Mock live SSE heading in degrees")
    parser.add_argument("--width", type=int, default=382, help="Screenshot CSS width (default: 382)")
    parser.add_argument("--height", type=int, default=644, help="Screenshot CSS height (default: 644)")
    parser.add_argument("--scale", type=int, default=2, help="Retina scale factor (default: 2)")
    parser.add_argument("--settle", type=float, default=1.8, help="Animation settle delay in seconds")
    parser.add_argument("--out", default="docs/screenshot.png", help="Screenshot output path")
    args = parser.parse_args()

    meshopt_path = find_meshopt_decoder()
    if not meshopt_path:
        print("Warning: meshopt_decoder_reference.js not found under .esphome/web_host/", file=sys.stderr)

    if args.screenshot:
        run_screenshot(args, meshopt_path)
        return

    handler = make_handler(meshopt_path, args.pitch, args.roll, args.heading, args.scale, args.settle)
    with QuietTCPServer(("127.0.0.1", args.port), handler) as httpd:
        print(f"Serving RV Level on http://127.0.0.1:{args.port}/level.html (Live) and ?demo=1 (Demo)")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()

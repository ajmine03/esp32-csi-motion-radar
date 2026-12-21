#!/usr/bin/env python3
"""
ESP32 CSI Motion Radar - 3D live hologram server (Three.js + SSE).

Usage:
    python3 laptop/wifi_radar_3d.py <ESP32_IP> [WEB_PORT]

Opens http://localhost:8000 in your browser by default.
Keep the room still for the first 10 seconds to calibrate.
Keys in browser: R = toggle auto-rotate, C = recalibrate.
"""

import json
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from csi_radar_core import (
    CSIClient,
    DEFAULT_CALIB_S,
    DEFAULT_HOLD_S,
    DEFAULT_SENSITIVITY,
    DEFAULT_WINDOW,
    compute_metrics,
    compute_threshold,
)

HTML_PATH = Path(__file__).with_name("radar3d.html")


def main() -> None:
    if len(sys.argv) < 2:
        sys.exit("Usage: python3 laptop/wifi_radar_3d.py <ESP32_IP> [WEB_PORT]")
    if not HTML_PATH.exists():
        sys.exit(f"radar3d.html not found in {HTML_PATH.parent}")

    esp_ip = sys.argv[1]
    web_port = int(sys.argv[2]) if len(sys.argv) >= 3 else 8000

    client = CSIClient(esp_ip, history=DEFAULT_WINDOW * 2)
    client.start()

    pub = {
        "state": "waiting",
        "score": 0.0,
        "thr": 1.0,
        "fps": 0.0,
        "rssi": 0,
        "dev": [],
        "calib_left": int(DEFAULT_CALIB_S),
    }
    pub_lock = threading.Lock()
    recal = threading.Event()
    running = True

    def processor() -> None:
        calib: list[float] = []
        calib_start = None
        thr = None
        last_motion = 0.0
        rate_t, rate_n, fps = time.time(), 0, 0.0

        while running:
            time.sleep(0.05)
            if recal.is_set():
                recal.clear()
                calib, calib_start, thr = [], None, None
                print("Recalibrating... keep room still for 10 s")

            snap, total = client.snapshot()
            now = time.time()
            if now - rate_t >= 1.0:
                fps = (total - rate_n) / (now - rate_t)
                rate_t, rate_n = now, total

            out = {"fps": round(fps, 1)}
            if not snap or (now - snap[-1][0]) > 2.5:
                out.update(state="waiting")
                with pub_lock:
                    pub.update(out)
                continue

            metrics = compute_metrics(snap, DEFAULT_WINDOW)
            if metrics is None:
                out.update(state="waiting")
                with pub_lock:
                    pub.update(out)
                continue

            out.update(
                score=round(metrics.score, 2),
                rssi=metrics.rssi,
                dev=metrics.dev,
            )

            if thr is None:
                if calib_start is None:
                    calib_start = now
                calib.append(metrics.score)
                left = DEFAULT_CALIB_S - (now - calib_start)
                if left > 0:
                    out.update(state="calibrating", calib_left=int(left) + 1)
                else:
                    med, mad, thr = compute_threshold(calib, DEFAULT_SENSITIVITY)
                    print(f"Calibrated: baseline {med:.2f} (spread {mad:.2f}), threshold {thr:.2f}")

            if thr is not None:
                if metrics.score > thr:
                    last_motion = now
                out.update(
                    thr=round(thr, 2),
                    state="motion" if now - last_motion < DEFAULT_HOLD_S else "still",
                )

            with pub_lock:
                pub.update(out)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                body = HTML_PATH.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/recalibrate":
                recal.set()
                self.send_response(204)
                self.end_headers()
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while running:
                        with pub_lock:
                            payload = json.dumps(pub)
                        self.wfile.write(f"data: {payload}\n\n".encode())
                        self.wfile.flush()
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

    threading.Thread(target=processor, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", web_port), Handler)
    server.daemon_threads = True
    url = f"http://localhost:{web_port}"
    print(f"ESP32 CSI Motion Radar (3D) -> {url}  (target ESP32: {esp_ip}, Ctrl+C to stop)")
    threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        client.stop()
        server.shutdown()


if __name__ == "__main__":
    main()

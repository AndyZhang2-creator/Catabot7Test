#!/usr/bin/env python3
"""Live focus viewer for the stereo pair.

Subscribes to both compressed camera topics, overlays a sharpness score
(variance of Laplacian on the center crop), and serves an MJPEG view of
both cameras at http://<pi>:5002/ so the lenses can be focused from a
browser. Turn the lens until the number peaks.

Temporary tool — safe to kill once the lenses are focused.
"""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

PORT = 5002
PROCESS_INTERVAL = 0.12  # seconds between processed frames per camera (~8 fps)
JPEG_QUALITY = 80

CAMS = ("left", "right")

_cond = threading.Condition()
_frames = {c: {"jpg": None, "seq": 0, "peak": 0.0} for c in CAMS}


def _annotate(img, sharp, peak):
    h, w = img.shape[:2]
    # box showing the region the sharpness score is computed on
    x0, y0, x1, y1 = w // 4, h // 4, 3 * w // 4, 3 * h // 4
    cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 0), 1)
    for i, text in enumerate((f"sharp {sharp:7.1f}", f"peak  {peak:7.1f}")):
        cv2.putText(img, text, (10, 30 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, text, (10, 30 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (0, 255, 0) if sharp < peak * 0.98 else (0, 255, 255),
                    2, cv2.LINE_AA)
    return img


RX = {c: 0 for c in CAMS}  # raw messages received, pre-throttle (debug)


class FocusView(Node):
    def __init__(self):
        super().__init__("focus_view")
        self._last = {c: 0.0 for c in CAMS}
        for cam in CAMS:
            self.create_subscription(
                CompressedImage, f"/{cam}/camera/image_raw/compressed",
                lambda msg, cam=cam: self._on_image(cam, msg),
                qos_profile_sensor_data)

    def _on_image(self, cam, msg):
        RX[cam] += 1
        now = time.monotonic()
        if now - self._last[cam] < PROCESS_INTERVAL:
            return
        self._last[cam] = now

        # The camera sometimes publishes empty/truncated JPEGs; an exception
        # here would kill the whole spin thread and freeze both streams.
        if not msg.data:
            return
        try:
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8),
                               cv2.IMREAD_COLOR)
        except cv2.error:
            return
        if img is None:
            return
        h, w = img.shape[:2]
        gray = cv2.cvtColor(img[h // 4:3 * h // 4, w // 4:3 * w // 4],
                            cv2.COLOR_BGR2GRAY)
        sharp = cv2.Laplacian(gray, cv2.CV_64F).var()

        with _cond:
            st = _frames[cam]
            st["peak"] = max(st["peak"], sharp)
            ok, jpg = cv2.imencode(".jpg", _annotate(img, sharp, st["peak"]),
                                   [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                st["jpg"] = jpg.tobytes()
                st["seq"] += 1
                _cond.notify_all()


PAGE = """<!doctype html><html><head><title>Camera Focus</title>
<style>
 body{background:#111;color:#ddd;font-family:sans-serif;margin:12px}
 .row{display:flex;flex-wrap:wrap;gap:12px}
 figure{margin:0}figcaption{margin:4px 0;font-size:18px}
 img{max-width:100%;border:1px solid #444}
 button{margin-left:10px}
</style></head><body>
<div class=row>
 <figure><figcaption>LEFT (/left/camera)
   <button onclick="fetch('/reset/left')">reset peak</button></figcaption>
  <img class=stream data-src="/stream/left" src="/stream/left"></figure>
 <figure><figcaption>RIGHT (/right/camera)
   <button onclick="fetch('/reset/right')">reset peak</button></figcaption>
  <img class=stream data-src="/stream/right" src="/stream/right"></figure>
</div>
<p>Green box = region scored. Turn the lens until <b>sharp</b> peaks
(text turns yellow near the peak). Reset peak after touching the lens.</p>
<script>
// An <img> MJPEG stream dies for good if the server restarts. Poll /status;
// on a down->up transition, re-attach both streams.
let down = false;
setInterval(async () => {
  try {
    await fetch('/status', {cache: 'no-store'});
    if (down) {
      down = false;
      for (const el of document.querySelectorAll('img.stream'))
        el.src = el.dataset.src + '?t=' + Date.now();
    }
  } catch (e) { down = true; }
}, 3000);
</script>
</body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        self.path = self.path.split("?")[0]  # reconnects add a cache-buster
        if self.path in ("/", "/index.html"):
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/status":
            with _cond:
                body = repr({c: {"rx": RX[c], "seq": _frames[c]["seq"]}
                             for c in CAMS}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/reset/"):
            cam = self.path.split("/")[-1]
            if cam in _frames:
                with _cond:
                    _frames[cam]["peak"] = 0.0
            self.send_response(204)
            self.end_headers()
        elif self.path.startswith("/stream/"):
            cam = self.path.split("/")[-1]
            if cam not in _frames:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            seq = -1
            try:
                while True:
                    with _cond:
                        _cond.wait_for(lambda: _frames[cam]["seq"] != seq,
                                       timeout=5.0)
                        if _frames[cam]["seq"] == seq or _frames[cam]["jpg"] is None:
                            continue
                        seq = _frames[cam]["seq"]
                        jpg = _frames[cam]["jpg"]
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: " +
                                     str(len(jpg)).encode() + b"\r\n\r\n")
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)


def main():
    rclpy.init()
    node = FocusView()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"focus viewer on http://0.0.0.0:{PORT}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

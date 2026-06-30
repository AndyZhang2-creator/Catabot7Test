#!/usr/bin/env python3
"""
camera_stream.py
Serves both camera feeds as MJPEG over HTTP.
  http://<pi-ip>:8080/left   — left camera
  http://<pi-ip>:8080/right  — right camera
  http://<pi-ip>:8080/       — simple index page with both feeds
"""

import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

PORT = 8080

# Shared latest frames (JPEG bytes), protected by a lock
_lock = threading.Lock()
_frames = {'left': None, 'right': None}

BOUNDARY = b'--frame'


class CameraStreamNode(Node):
    def __init__(self):
        super().__init__('camera_stream')
        self.br = CvBridge()
        self.create_subscription(Image, '/left/camera/image_raw',
                                 lambda m: self._cb(m, 'left'), 5)
        self.create_subscription(Image, '/right/camera/image_raw',
                                 lambda m: self._cb(m, 'right'), 5)
        self.get_logger().info(f'Camera stream serving on port {PORT}')

    def _cb(self, msg, side):
        frame = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        _, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        with _lock:
            _frames[side] = buf.tobytes()


class MJPEGHandler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # silence request logs

    def do_GET(self):
        if self.path == '/':
            self._serve_index()
        elif self.path in ('/left', '/right'):
            self._serve_stream(self.path.lstrip('/'))
        else:
            self.send_error(404)

    def _serve_index(self):
        html = f"""<!DOCTYPE html>
<html>
<head><title>Camera Feeds</title>
<style>body{{background:#111;color:#eee;font-family:sans-serif;text-align:center}}
img{{max-width:48%;margin:4px}}</style></head>
<body>
<h2>Left Camera</h2><img src="/left"><br>
<h2>Right Camera</h2><img src="/right">
</body></html>"""
        body = html.encode()
        self.send_response(200)
        self.send_header('Content-Type', 'text/html')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _serve_stream(self, side):
        self.send_response(200)
        self.send_header('Content-Type',
                         'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        try:
            while True:
                with _lock:
                    frame = _frames.get(side)
                if frame is None:
                    import time; time.sleep(0.05)
                    continue
                header = (
                    b'--frame\r\n'
                    b'Content-Type: image/jpeg\r\n'
                    b'Content-Length: ' + str(len(frame)).encode() + b'\r\n\r\n'
                )
                self.wfile.write(header + frame + b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    rclpy.init()
    node = CameraStreamNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    server = HTTPServer(('0.0.0.0', PORT), MJPEGHandler)
    print(f'[camera_stream] Serving on http://0.0.0.0:{PORT}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

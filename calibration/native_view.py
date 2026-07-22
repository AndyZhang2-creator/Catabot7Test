#!/usr/bin/env python3
"""Native fullscreen viewer for the calibration capture streams.

Opens one OpenCV window on the local display showing both annotated
camera streams side by side, plus the saved-pair count and tag stats
from capture_calib_pairs.py's /status endpoint. No browser involved —
this replaced the Firefox kiosk, which kept getting killed by snap
refreshes.

Needs capture_calib_pairs.py running (it serves the streams on :5002)
and a graphical session (run with DISPLAY=:0 etc., see the "Calib View"
tmux window). Quit with q or ESC.
"""
import json
import threading
import time
import urllib.request

import cv2
import numpy as np

BASE = 'http://127.0.0.1:5002'
CAMS = ('left', 'right')
CAM_W, CAM_H = 800, 600
BAR_H = 48  # status bar above the two views

frames = {c: None for c in CAMS}


def reader(cam):
    """Consume the MJPEG stream for one camera, keeping the latest frame.
    Reconnects forever — the capture tool restarts from time to time."""
    url = f'{BASE}/stream/{cam}'
    while True:
        try:
            r = urllib.request.urlopen(url, timeout=10)
            while True:
                line = r.readline()
                if not line:
                    break  # stream closed — reconnect
                if line.strip().lower().startswith(b'content-length:'):
                    n = int(line.split(b':', 1)[1])
                    r.readline()  # blank line after headers
                    data = r.read(n)
                    img = cv2.imdecode(np.frombuffer(data, np.uint8),
                                       cv2.IMREAD_COLOR)
                    if img is not None:
                        frames[cam] = img
        except Exception:
            time.sleep(2)


def fetch_status():
    try:
        with urllib.request.urlopen(f'{BASE}/status', timeout=2) as r:
            return json.loads(r.read())
    except Exception:
        return None


def main():
    for cam in CAMS:
        threading.Thread(target=reader, args=(cam,), daemon=True).start()

    win = 'Calibration capture'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN,
                          cv2.WINDOW_FULLSCREEN)

    placeholder = np.zeros((CAM_H, CAM_W, 3), np.uint8)
    cv2.putText(placeholder, 'waiting for stream...', (200, CAM_H // 2),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (120, 120, 120), 2, cv2.LINE_AA)

    status, last_status = None, 0.0
    while True:
        now = time.monotonic()
        if now - last_status > 1.0:
            status = fetch_status()
            last_status = now

        tiles = []
        for cam in CAMS:
            img = frames[cam]
            if img is None:
                img = placeholder
            elif img.shape[:2] != (CAM_H, CAM_W):
                img = cv2.resize(img, (CAM_W, CAM_H))
            tiles.append(img)
        canvas = np.zeros((BAR_H + CAM_H, 2 * CAM_W, 3), np.uint8)
        canvas[BAR_H:, :CAM_W] = tiles[0]
        canvas[BAR_H:, CAM_W:] = tiles[1]

        if status is None:
            text = 'capture tool unreachable on :5002'
            color = (60, 60, 255)
        else:
            text = f"pairs saved: {status['pairs_saved']}   |   {status['board']}"
            ts = status.get('tags_seen')
            if ts:
                text += (f"   |   tags L/R/common: {ts['left']}/{ts['right']}"
                         f"/{ts['common']} (need {status['min_markers']})")
            color = (80, 255, 80)
        cv2.putText(canvas, text, (16, 33), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, color, 2, cv2.LINE_AA)
        cv2.putText(canvas, 'LEFT', (16, BAR_H + 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(canvas, 'RIGHT', (CAM_W + 16, BAR_H + 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2, cv2.LINE_AA)

        cv2.imshow(win, canvas)
        key = cv2.waitKey(120) & 0xFF
        if key in (ord('q'), 27):
            break
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()

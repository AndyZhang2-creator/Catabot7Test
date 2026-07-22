#!/usr/bin/env python3
"""
bag_uploader.py — move finished ROS bags to Dropbox so the SD card stays empty.

Runs at boot from start_ros.sh (tmux window "Bag Upload"). Since 2026-07-14
the recorder writes one bag per boot (the whole mission) that only finishes
when the recorder stops — normally at shutdown/power cut — so in practice
each mission bag uploads at the NEXT boot, not during the mission. Every
SCAN_SECONDS this script looks in ~/bags for bag directories that are done
being written:

  - clean:   metadata.yaml exists (ros2 bag record writes it on clean stop)
             and nothing in the dir changed for QUIET_CLEAN seconds
  - unclean: no metadata.yaml but nothing changed for QUIET_UNCLEAN seconds
             (power was cut mid-recording; upload what we have)

Each finished bag is uploaded with rclone to <REMOTE>:<REMOTE_DIR>/<bag name>,
verified with `rclone check`, and only then deleted locally. Failures (WiFi
down, Dropbox full) are retried on the next scan and never delete anything.
Bags recorded while the network was down upload on the next boot.

REMOTE and REMOTE_DIR come from ~/bag_upload.conf (simple KEY=VALUE, see
load_config() below) so the destination can change without editing this
file. Defaults (dropbox / catabot_bags) apply if that file is absent or a
key is missing from it. The tmux restart loop in start_ros.sh picks up
config edits the next time this window restarts (Ctrl-C is enough — see
commands.txt).

One-time setup (needs a browser; see commands.txt): configure an rclone
remote named `dropbox`. Until it exists this script just waits and says so.

Only directories named like 20260709_134502 are ever touched. MP4 exports and
anything else in ~/bags are ignored. No ROS dependencies on purpose, so the
same file works on the Jetson later.
"""

import re
import shutil
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

BAGS_DIR = Path.home() / 'bags'
RCLONE = str(Path.home() / '.local' / 'bin' / 'rclone')
CONFIG_FILE = Path.home() / 'bag_upload.conf'
BAG_NAME_RE = re.compile(r'^\d{8}_\d{6}$')

# Fallback destination when ~/bag_upload.conf is absent or missing a key.
DEFAULT_REMOTE = 'dropbox'
DEFAULT_REMOTE_DIR = 'catabot_bags'


def load_config():
    """Read ~/bag_upload.conf: 'KEY=VALUE' lines, '#' comments, blank lines
    ignored. Returns a dict with REMOTE, REMOTE_DIR, DROPBOX_URL always
    present — missing file or missing keys fall back to the defaults above
    (DROPBOX_URL defaults to '', it's reference-only and never read by
    rclone directly)."""
    cfg = {'REMOTE': DEFAULT_REMOTE, 'REMOTE_DIR': DEFAULT_REMOTE_DIR, 'DROPBOX_URL': ''}
    if CONFIG_FILE.exists():
        for line in CONFIG_FILE.read_text().splitlines():
            line = line.strip()
            if not line or line.startswith('#') or '=' not in line:
                continue
            key, _, value = line.partition('=')
            key = key.strip()
            if key in cfg:
                cfg[key] = value.strip()
    return cfg


_CONFIG = load_config()
REMOTE = _CONFIG['REMOTE']
REMOTE_DIR = _CONFIG['REMOTE_DIR']
DROPBOX_URL = _CONFIG['DROPBOX_URL']

SCAN_SECONDS = 30          # how often to look for finished bags
QUIET_CLEAN = 20           # metadata.yaml present + this quiet -> finished
QUIET_UNCLEAN = 600        # no metadata.yaml but quiet this long -> power cut
UPLOAD_TIMEOUT_FLOOR = 1800   # never give up on a bag sooner than 30 min
UPLOAD_SECONDS_PER_MB = 4     # scale the give-up timeout with bag size
                              # (~0.25 MB/s worst-case WiFi) — mission bags
                              # are multi-GB, a fixed 30 min would make every
                              # big upload "fail" forever


def log(msg):
    print(f'[{datetime.now().strftime("%H:%M:%S")}] {msg}', flush=True)


def newest_mtime(path):
    """Most recent mtime of the dir or anything inside it."""
    latest = path.stat().st_mtime
    for f in path.rglob('*'):
        try:
            latest = max(latest, f.stat().st_mtime)
        except OSError:
            pass
    return latest


def remote_configured():
    try:
        out = subprocess.run([RCLONE, 'listremotes'], capture_output=True,
                             text=True, timeout=30).stdout
        return f'{REMOTE}:' in out
    except (OSError, subprocess.TimeoutExpired):
        return False


def finished_bags():
    if not BAGS_DIR.is_dir():
        return []
    now = time.time()
    done = []
    for d in sorted(BAGS_DIR.iterdir()):
        if not d.is_dir() or not BAG_NAME_RE.match(d.name):
            continue
        quiet = now - newest_mtime(d)
        if (d / 'metadata.yaml').exists():
            if quiet >= QUIET_CLEAN:
                done.append((d, 'clean'))
        elif quiet >= QUIET_UNCLEAN:
            done.append((d, 'unclean'))
    return done


def upload_and_delete(bag, kind):
    dest = f'{REMOTE}:{REMOTE_DIR}/{bag.name}'
    size_mb = sum(f.stat().st_size for f in bag.rglob('*') if f.is_file()) / 1e6
    timeout = max(UPLOAD_TIMEOUT_FLOOR, int(size_mb * UPLOAD_SECONDS_PER_MB))
    log(f'Uploading {bag.name} ({kind}, {size_mb:.0f} MB, '
        f'timeout {timeout // 60} min) -> {dest}')
    try:
        copy = subprocess.run(
            [RCLONE, 'copy', str(bag), dest,
             '--transfers', '2', '--checkers', '2', '--retries', '3'],
            capture_output=True, text=True, timeout=timeout)
        if copy.returncode != 0:
            log(f'FAILED (will retry): rclone copy: {copy.stderr.strip()[-300:]}')
            return False
        check = subprocess.run(
            [RCLONE, 'check', str(bag), dest, '--one-way'],
            capture_output=True, text=True, timeout=600)
        if check.returncode != 0:
            log(f'FAILED (will retry): verification: {check.stderr.strip()[-300:]}')
            return False
    except subprocess.TimeoutExpired:
        log(f'FAILED (will retry): {bag.name} timed out')
        return False
    shutil.rmtree(bag)
    log(f'Done: {bag.name} uploaded and removed locally')
    return True


def main():
    src = '~/bag_upload.conf' if CONFIG_FILE.exists() else 'built-in defaults (no ~/bag_upload.conf)'
    log(f'Watching {BAGS_DIR}, uploading to {REMOTE}:{REMOTE_DIR} (config: {src})')
    if DROPBOX_URL and REMOTE_DIR == DEFAULT_REMOTE_DIR:
        log(f'NOTE: DROPBOX_URL is set in bag_upload.conf but REMOTE_DIR is still '
            f'the default "{DEFAULT_REMOTE_DIR}" — see the TODO in that file to '
            f'point REMOTE_DIR at the real shared-folder path once rclone is authenticated.')
    warned = False
    while True:
        if not remote_configured():
            if not warned:
                log(f"rclone remote '{REMOTE}' not set up yet — bags will pile "
                    f"up locally until it is. Setup commands are in commands.txt "
                    f"under 'Bag upload'.")
                warned = True
        else:
            warned = False
            for bag, kind in finished_bags():
                upload_and_delete(bag, kind)
        time.sleep(SCAN_SECONDS)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)

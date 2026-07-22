#!/usr/bin/env python3
"""Convert ROS 2 MCAP bags with camera image topics to MP4 without ROS.

Reads sensor_msgs/CompressedImage from --topic. If that topic yields no
frames (bags recorded before 2026-05-08 hold raw sensor_msgs/Image), it
falls back to the same topic name without the /compressed suffix and
decodes the raw frames instead.

Empty or corrupt frames are skipped: the recorder captures a few zero-byte
CompressedImage messages at startup, and one of those used to abort the
whole bag.

Usage:
  python3 mcap_compressed_to_mp4.py --all
  python3 mcap_compressed_to_mp4.py 20260630_104445
  python3 mcap_compressed_to_mp4.py --all --out-dir ~/exports
"""

from __future__ import annotations

import argparse
import struct
import subprocess
import sys
from pathlib import Path

try:
    import cv2
    import numpy as np
    from mcap.reader import make_reader
except ImportError as exc:
    print(f"Missing Python dependency: {exc}", file=sys.stderr)
    print("Install with: python3 -m pip install mcap opencv-python", file=sys.stderr)
    sys.exit(2)


class CdrReader:
    def __init__(self, data: bytes):
        self.data = memoryview(data)
        self.offset = 4
        self.endian = "<"
        if len(data) >= 2 and data[:2] not in (b"\x00\x01", b"\x01\x00"):
            self.offset = 0

    def align(self, size: int) -> None:
        remainder = self.offset % size
        if remainder:
            self.offset += size - remainder

    def u32(self) -> int:
        self.align(4)
        value = struct.unpack_from(self.endian + "I", self.data, self.offset)[0]
        self.offset += 4
        return value

    def i32(self) -> int:
        self.align(4)
        value = struct.unpack_from(self.endian + "i", self.data, self.offset)[0]
        self.offset += 4
        return value

    def string(self) -> str:
        # No padding after the chars: CDR aligns before the *next* field,
        # which u32()/i32() already do themselves.
        length = self.u32()
        raw = bytes(self.data[self.offset : self.offset + length])
        self.offset += length
        return raw.rstrip(b"\x00").decode("utf-8", errors="replace")

    def bytes(self, length: int) -> bytes:
        raw = bytes(self.data[self.offset : self.offset + length])
        self.offset += length
        return raw


def compressed_image_frame(serialized: bytes):
    """sensor_msgs/CompressedImage -> BGR ndarray, or None if empty/corrupt."""
    cdr = CdrReader(serialized)
    cdr.i32()  # header.stamp.sec
    cdr.u32()  # header.stamp.nanosec
    cdr.string()  # header.frame_id
    cdr.string()  # format, usually jpeg
    payload = cdr.bytes(cdr.u32())
    if not payload:
        return None
    try:
        return cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
    except cv2.error:
        return None


RAW_CHANNELS = {"bgra8": 4, "rgba8": 4, "bgr8": 3, "rgb8": 3, "mono8": 1}
RAW_TO_BGR = {
    "bgra8": cv2.COLOR_BGRA2BGR,
    "rgba8": cv2.COLOR_RGBA2BGR,
    "rgb8": cv2.COLOR_RGB2BGR,
    "mono8": cv2.COLOR_GRAY2BGR,
}


def raw_image_frame(serialized: bytes):
    """sensor_msgs/Image -> BGR ndarray, or None if unsupported/truncated."""
    cdr = CdrReader(serialized)
    cdr.i32()  # header.stamp.sec
    cdr.u32()  # header.stamp.nanosec
    cdr.string()  # header.frame_id
    height = cdr.u32()
    width = cdr.u32()
    encoding = cdr.string()
    cdr.bytes(1)  # is_bigendian
    step = cdr.u32()
    data = cdr.bytes(cdr.u32())

    channels = RAW_CHANNELS.get(encoding)
    if not channels or not height or len(data) < height * step:
        return None
    rows = np.frombuffer(data[: height * step], dtype=np.uint8).reshape(height, step)
    image = rows[:, : width * channels].reshape(height, width, channels)
    conversion = RAW_TO_BGR.get(encoding)
    return cv2.cvtColor(image, conversion) if conversion is not None else image


def mcap_files(bag_dir: Path) -> list[Path]:
    files = sorted(bag_dir.glob("*.mcap"))
    if not files:
        raise FileNotFoundError(f"No .mcap files found in {bag_dir}")
    return files


def iter_frames(bag_dir: Path, topic: str, raw_topic: str | None):
    """Yield BGR frames, preferring the compressed topic over the raw one."""
    compressed_seen = False
    for use_raw in (False, True):
        if use_raw and (compressed_seen or raw_topic is None):
            return
        for mcap_path in mcap_files(bag_dir):
            with mcap_path.open("rb") as stream:
                reader = make_reader(stream)
                for _, channel, message in reader.iter_messages():
                    if not use_raw and channel.topic == topic:
                        compressed_seen = True
                        frame = compressed_image_frame(message.data)
                    elif use_raw and channel.topic == raw_topic:
                        frame = raw_image_frame(message.data)
                    else:
                        continue
                    if frame is not None:
                        yield frame


def convert_bag(bag_dir: Path, topic: str, fps: int, crf: int, out_dir: Path | None) -> Path:
    bag_dir = bag_dir.expanduser().resolve()
    out_path = (out_dir or bag_dir.parent) / f"{bag_dir.name}.mp4"
    raw_topic = topic[: -len("/compressed")] if topic.endswith("/compressed") else None
    ffmpeg = None
    width = height = None
    frames = 0

    try:
        for image in iter_frames(bag_dir, topic, raw_topic):
            if ffmpeg is None:
                height, width = image.shape[:2]
                ffmpeg = subprocess.Popen(
                    [
                        "ffmpeg", "-y",
                        "-f", "rawvideo",
                        "-pix_fmt", "bgr24",
                        "-s", f"{width}x{height}",
                        "-r", str(fps),
                        "-i", "-",
                        "-an",
                        "-vcodec", "libx264",
                        "-preset", "fast",
                        "-crf", str(crf),
                        "-pix_fmt", "yuv420p",
                        str(out_path),
                    ],
                    stdin=subprocess.PIPE,
                )
                print(f"Writing {out_path}")
            elif image.shape[1] != width or image.shape[0] != height:
                image = cv2.resize(image, (width, height))

            ffmpeg.stdin.write(image.tobytes())
            frames += 1
            if frames % 250 == 0:
                print(f"  {bag_dir.name}: {frames} frames")
    finally:
        return_code = 0
        if ffmpeg is not None:
            ffmpeg.stdin.close()
            return_code = ffmpeg.wait()
    if return_code != 0:
        raise RuntimeError(f"ffmpeg failed with exit code {return_code}")

    if frames == 0:
        raise RuntimeError(
            f"No decodable frames on {topic}"
            + (f" or {raw_topic}" if raw_topic else "")
            + f" in {bag_dir}"
        )
    print(f"Done {out_path}: {frames} frames")
    return out_path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("bags", nargs="*", help="Extracted bag directories to convert")
    parser.add_argument("--all", action="store_true", help="Convert every extracted 20*/ bag directory here")
    parser.add_argument("--topic", default="/left/camera/image_raw/compressed")
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--crf", type=int, default=23, help="Lower is higher quality/larger file")
    parser.add_argument("--out-dir", type=Path, default=None, help="Write MP4s here instead of next to the bags")
    args = parser.parse_args()

    if args.all:
        bags = sorted(p.parent for p in Path.cwd().glob("20*/metadata.yaml"))
    else:
        bags = [Path(p) for p in args.bags]

    if not bags:
        print("No bags selected. Use --all or pass bag directories.", file=sys.stderr)
        return 2

    if args.out_dir:
        args.out_dir = args.out_dir.expanduser().resolve()
        args.out_dir.mkdir(parents=True, exist_ok=True)

    failures = 0
    for bag in bags:
        try:
            convert_bag(bag, args.topic, args.fps, args.crf, args.out_dir)
        except Exception as exc:
            failures += 1
            print(f"FAILED {bag}: {exc}", file=sys.stderr)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
# view_bag_direct.py — View or export camera footage from a ROS2 bag file
# No DDS/ROS2 running required — reads the bag file directly
# Usage:
#   python3 view_bag_direct.py                         → plays most recent bag on screen
#   python3 view_bag_direct.py ~/bags/20260416_165931  → plays specific bag on screen
#   python3 view_bag_direct.py ~/bags/20260416_165931 --save  → saves to .mp4 next to the bag folder

import os
import subprocess
import sys
import time

import cv2
import numpy as np

BAGS_DIR = os.path.expanduser('~/bags')


def get_bag_path():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if args:
        return os.path.expanduser(args[0])
    bags = sorted(os.listdir(BAGS_DIR), reverse=True)
    if not bags:
        print('No bags found in ~/bags/')
        sys.exit(1)
    path = os.path.join(BAGS_DIR, bags[0])
    print(f'Using most recent bag: {path}')
    return path


def decode_image(msg):
    channels = len(msg.data) // (msg.height * msg.width)
    img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, channels)
    if msg.encoding == 'rgb8':
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    elif msg.encoding == 'rgba8':
        img = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    elif msg.encoding == 'bgra8':
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    elif channels == 4:
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    return img


def open_reader(bag_path):
    from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
    db3_files = [f for f in os.listdir(bag_path) if f.endswith('.db3')]
    storage_id = 'sqlite3' if db3_files else 'mcap'
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag_path, storage_id=storage_id), ConverterOptions('', ''))
    return reader


def process_bag(bag_path, save=False):
    try:
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Image, CompressedImage
    except ImportError as e:
        print(f'Import error: {e}')
        print('Make sure ROS2 is sourced: source /opt/ros/jazzy/setup.bash')
        sys.exit(1)

    reader = open_reader(bag_path)
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    print(f'Topics in bag: {list(topic_types.keys())}')

    # Prefer compressed if available (smaller, modern bags), fall back to raw
    if '/left/camera/image_raw/compressed' in topic_types:
        target_topic = '/left/camera/image_raw/compressed'
        is_compressed = True
    elif '/left/camera/image_raw' in topic_types:
        target_topic = '/left/camera/image_raw'
        is_compressed = False
    else:
        print('No camera images found in this bag.')
        sys.exit(1)

    frame_count = 0
    last_stamp = None
    ffmpeg = None
    out_path = None
    paused = False

    if not save:
        print('Press Q to quit, SPACE to pause/resume.')
        cv2.namedWindow('Bag Playback', cv2.WINDOW_NORMAL)

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic != target_topic:
            continue

        if is_compressed:
            msg = deserialize_message(data, CompressedImage)
            img = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8),
                               cv2.IMREAD_COLOR)
        else:
            img = decode_image(deserialize_message(data, Image))
        frame_count += 1
        cv2.putText(img, f'Frame {frame_count}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        if save:
            if ffmpeg is None:
                h, w = img.shape[:2]
                out_path = bag_path.rstrip('/') + '.mp4'
                ffmpeg = subprocess.Popen(
                    ['ffmpeg', '-y',
                     '-f', 'rawvideo', '-vcodec', 'rawvideo',
                     '-pix_fmt', 'bgr24', '-s', f'{w}x{h}', '-r', '10',
                     '-i', '-',
                     '-vcodec', 'libx264', '-preset', 'fast', '-crf', '23',
                     '-pix_fmt', 'yuv420p',
                     out_path],
                    stdin=subprocess.PIPE
                )
                print(f'Saving to: {out_path}')
            ffmpeg.stdin.write(img.tobytes())
            if frame_count % 100 == 0:
                print(f'  {frame_count} frames written...')
        else:
            if last_stamp is not None:
                dt = (stamp - last_stamp) / 1e9
                if 0 < dt < 1.0:
                    time.sleep(dt)

            cv2.imshow('Bag Playback', img)

            while paused:
                key = cv2.waitKey(100) & 0xFF
                if key == ord(' '):
                    paused = False
                elif key == ord('q'):
                    cv2.destroyAllWindows()
                    return

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord(' '):
                paused = True

        last_stamp = stamp

    if save:
        if ffmpeg:
            ffmpeg.stdin.close()
            ffmpeg.wait()
            print(f'Done. {frame_count} frames saved to: {out_path}')
        else:
            print('No frames written.')
    else:
        cv2.destroyAllWindows()
        print(f'Playback complete. {frame_count} frames shown.')


if __name__ == '__main__':
    save_mode = '--save' in sys.argv
    bag_path = get_bag_path()
    if not os.path.exists(bag_path):
        print(f'Bag not found: {bag_path}')
        sys.exit(1)
    process_bag(bag_path, save=save_mode)

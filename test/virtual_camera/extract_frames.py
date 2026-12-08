#!/usr/bin/env python3
# Copyright 2026 usb_cam Authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Extract JPEG frames from a rosbag2 ``sensor_msgs/msg/CompressedImage`` topic.

The virtual camera (``v4l2_virtual_camera.cpp``) replays a directory of JPEG
files as an MJPEG V4L2 stream.  This script turns a real recording into that
directory, so the test uses the same images the back camera produced on the
robot instead of a synthetic test pattern.

It only needs ``python3`` and the standard library (sqlite3 + a small CDR
reader), so it runs on the host as well as inside a ROS container.  Both plain
``.db3`` and split recordings are supported; ``.db3.zstd`` files must be
decompressed first (rosbag2 does this on playback).

Example:

    ./extract_frames.py \
        --bag /data/rosbags/.../recording_20260605_171202 \
        --topic /rgb_camera_back/compressed \
        --out frames --count 60
"""

import argparse
import glob
import os
import sqlite3
import struct
import sys

# CDR serialization primitives are aligned to their own size, relative to the
# start of the message payload (the 4-byte encapsulation header is not part of
# the payload).
_ENCAPSULATION_SIZE = 4


def _align(offset, size):
    return (offset + size - 1) // size * size


def _read_string(blob, offset, endian):
    """Return (text, next_offset) for a CDR string at ``offset``."""
    length = struct.unpack_from(endian + 'I', blob, offset)[0]
    offset += 4
    if length == 0:
        return '', offset
    raw = blob[offset:offset + length]
    if len(raw) != length:
        raise ValueError('truncated string')
    # ROS 2 strings are serialized with a trailing NUL inside the length.
    return raw.rstrip(b'\x00').decode('utf-8', 'replace'), _align(offset + length, 4)


def parse_compressed_image(blob):
    """Parse a CDR-serialized sensor_msgs/msg/CompressedImage.

    Returns ``(format, jpeg_bytes)``.  Only the fields needed by the test are
    decoded: header (skipped), ``format`` and ``data``.
    """
    if len(blob) < _ENCAPSULATION_SIZE:
        raise ValueError('message shorter than the CDR header')
    representation = blob[1]
    # 0x01 == CDR little-endian, 0x00 == CDR big-endian.
    endian = '<' if representation == 0x01 else '>'

    offset = _ENCAPSULATION_SIZE
    # std_msgs/Header: int32 sec, uint32 nanosec, string frame_id
    struct.unpack_from(endian + 'iI', blob, offset)
    offset += 8
    _, offset = _read_string(blob, offset, endian)
    image_format, offset = _read_string(blob, offset, endian)

    length = struct.unpack_from(endian + 'I', blob, offset)[0]
    offset += 4
    if offset + length > len(blob):
        raise ValueError('truncated image payload')
    return image_format, blob[offset:offset + length]


def jpeg_size(data):
    """Return ``(width, height)`` parsed from the JPEG SOF marker, or None."""
    if len(data) < 2 or data[0] != 0xFF or data[1] != 0xD8:
        return None
    index = 2
    while index + 9 < len(data):
        if data[index] != 0xFF:
            index += 1
            continue
        marker = data[index + 1]
        # SOF0..SOF15, excluding DHT (C4), JPG (C8) and DAC (CC).
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            height, width = struct.unpack_from('>HH', data, index + 5)
            return width, height
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            index += 2
            continue
        if index + 4 > len(data):
            break
        segment_length = struct.unpack_from('>H', data, index + 2)[0]
        if segment_length < 2:
            break
        index += 2 + segment_length
    return None


def collect_messages(bag_dir, topic):
    """Return ``[(timestamp_ns, jpeg_bytes), ...]`` sorted by timestamp."""
    db_files = sorted(glob.glob(os.path.join(bag_dir, '*.db3')))
    if not db_files:
        zstd = glob.glob(os.path.join(bag_dir, '*.db3.zstd'))
        hint = ' (only .db3.zstd found: decompress them or replay the bag first)' if zstd else ''
        raise SystemExit(f'no .db3 file under {bag_dir}{hint}')

    messages = []
    for db_file in db_files:
        connection = sqlite3.connect(f'file:{db_file}?mode=ro', uri=True)
        try:
            row = connection.execute(
                'SELECT id FROM topics WHERE name = ?', (topic,)).fetchone()
            if row is None:
                continue
            topic_id = row[0]
            for timestamp, data in connection.execute(
                    'SELECT timestamp, data FROM messages WHERE topic_id = ?',
                    (topic_id,)):
                messages.append((timestamp, data))
        finally:
            connection.close()
    messages.sort(key=lambda item: item[0])
    return messages


def pick_evenly(items, count):
    """Return at most ``count`` items spread evenly over ``items``."""
    if count <= 0 or count >= len(items):
        return list(items)
    if count == 1:
        return [items[0]]
    step = (len(items) - 1) / (count - 1)
    return [items[round(index * step)] for index in range(count)]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--bag', required=True, help='rosbag2 directory')
    parser.add_argument('--topic', default='/rgb_camera_back/compressed',
                        help='CompressedImage topic (default: %(default)s)')
    parser.add_argument('--out', default=os.path.join(os.path.dirname(
        os.path.abspath(__file__)), 'frames'),
        help='output directory (default: <script dir>/frames)')
    parser.add_argument('--count', type=int, default=60,
                        help='number of frames to keep (default: %(default)s, 0 = all)')
    args = parser.parse_args()

    if not os.path.isdir(args.bag):
        raise SystemExit(f'bag directory not found: {args.bag}')

    messages = collect_messages(args.bag, args.topic)
    if not messages:
        raise SystemExit(f'no messages for topic {args.topic} in {args.bag}')

    selected = pick_evenly(messages, args.count)
    os.makedirs(args.out, exist_ok=True)
    for name in os.listdir(args.out):
        if name.startswith('frame_') and name.endswith('.jpg'):
            os.unlink(os.path.join(args.out, name))

    written = 0
    geometry = None
    for index, (_timestamp, blob) in enumerate(selected):
        try:
            image_format, payload = parse_compressed_image(blob)
        except (ValueError, struct.error) as exc:
            print(f'skip message {index}: {exc}', file=sys.stderr)
            continue
        if image_format not in ('jpeg', 'jpg'):
            print(f'skip message {index}: format {image_format!r} is not jpeg',
                  file=sys.stderr)
            continue
        size = jpeg_size(payload)
        if size is None:
            print(f'skip message {index}: not a JPEG payload', file=sys.stderr)
            continue
        geometry = geometry or size
        path = os.path.join(args.out, f'frame_{written:05d}.jpg')
        with open(path, 'wb') as handle:
            handle.write(payload)
        written += 1

    if not written:
        raise SystemExit('no JPEG frame could be extracted')

    print(f'wrote {written} frames to {args.out} '
          f'({geometry[0]}x{geometry[1]}, from {len(messages)} messages on {args.topic})')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Compare installed CFAR clouds with RADIATE tiny_foggy FFTs and vehicle boxes.

Use an isolated localhost ROS domain. A box hit measures point coverage.
Returns outside vehicle annotations may be valid surfaces.
"""
import argparse
from contextlib import ExitStack
from decimal import Decimal
import json
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points

from compare_playback import check_filtered_cloud, stop


def frames(folder):
    files = (folder/'Navtech_Polar.txt').read_text().splitlines()
    objects = json.loads((folder/'annotations/annotations.json').read_text())
    for line in files:
        _, number, _, timestamp = line.split()
        image = cv2.imread(str(folder/'Navtech_Polar'/(number+'.png')), cv2.IMREAD_GRAYSCALE)
        if image is None or image.shape != (576, 400):
            raise ValueError(f'Unexpected tiny_foggy geometry for {number}')
        index = int(number)-1
        boxes = [o['bboxes'][index] for o in objects if o['bboxes'][index]]
        yield int(Decimal(timestamp)*10**9), image.T, boxes


def box_counts(points, boxes):
    # ROS +x points up, +y left. Undo the SDK's negative rotation about
    # each box centre to test continuous coordinates without pixel rounding.
    pixels = 576 - np.column_stack((points['y'], points['x'])).astype(float)/0.173611
    inside = np.zeros(len(points), dtype=bool)
    counts = []
    for box in boxes:
        x, y, w, h = box['position']
        a = np.deg2rad(box['rotation'])
        dx, dy = (pixels - [x+w/2, y+h/2]).T
        hit = ((np.abs(dx*np.cos(a) - dy*np.sin(a)) <= w/2) &
               (np.abs(dx*np.sin(a) + dy*np.cos(a)) <= h/2))
        inside |= hit
        counts.append(int(hit.sum()))
    return int(inside.sum()), counts


def capture(folder, threshold, expected):
    clouds = {}
    with rclpy.init(), ExitStack() as cleanup:
        node = rclpy.create_node('radiate_cloud_check')
        cleanup.callback(node.destroy_node)

        def receive(msg):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp not in expected or stamp in clouds:
                raise ValueError(f'Unexpected or repeated cloud timestamp {stamp}')
            clouds[stamp] = msg

        node.create_subscription(PointCloud2, '/navtech_radar/point_cloud', receive, 5)
        launch = subprocess.Popen(['ros2', 'launch', 'navtech_radar_processing', 'playback.launch.py',
                                   f'recording:={folder}', f'recorded_threshold_8bit:={threshold}',
                                   'scan:=false', 'views:=false', 'reliable_detections:=true'], stdout=subprocess.DEVNULL)
        cleanup.callback(stop, launch)
        deadline = time.monotonic() + 20
        while len(clouds) < len(expected):
            if time.monotonic() >= deadline or launch.poll() is not None:
                raise RuntimeError(f'Clouds missing at {sorted(expected.keys() - clouds.keys())}')
            rclpy.spin_once(node, timeout_sec=0.05)
    return clouds


def check(folder, threshold, expected):
    clouds = capture(folder, threshold, expected)
    total = inside = 0
    counts = []
    errors = []
    for stamp, (fft, boxes) in expected.items():
        cloud = clouds[stamp]
        errors.append(check_filtered_cloud(cloud, fft, np.arange(400)*14, 5600,
                                           0.17361, eight_bit=True, threshold=threshold))
        points = read_points(cloud)
        n, hits = box_counts(points, boxes)
        total += len(points)
        inside += n
        counts.extend(hits)
    print(f'Floor {threshold}: {len(clouds)} frames, {total} points, {inside} in labeled boxes, '
          f'{sum(n >= 3 for n in counts)}/{len(counts)} boxes with >=3 returns, '
          f'maximum XY residual {max(errors):.7f} m', flush=True)
    return clouds


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Path to the RADIATE tiny_foggy sample')
    parser.add_argument('--thresholds', nargs='+', type=int, default=[24, 48, 72])
    args = parser.parse_args()
    if not all(0 <= level <= 255 for level in args.thresholds):
        parser.error('thresholds must be 8-bit raw FFT levels')
    folder = args.folder.resolve()
    expected = {stamp: (fft, boxes) for stamp, fft, boxes in frames(folder)}
    if len(expected) != 18:
        parser.error('expected all 18 tiny_foggy frames')
    for threshold in args.thresholds:
        check(folder, threshold, expected)


if __name__ == '__main__':
    main()

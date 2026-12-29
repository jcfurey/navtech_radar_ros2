#!/usr/bin/env python3
"""Check extended points against recorded TF during the TAMU route 1/run 2 turn.

Run in an isolated ROS domain with SciPy installed. The static radar mount is
the provisional TAMU viewer transform. Only the numerical checks are asserted.
"""
import argparse
from contextlib import ExitStack
from pathlib import Path
import subprocess
import time

from geometry_msgs.msg import TransformStamped
from nav_ross.msg import HighPrecisionFFTData
from navtech_radar_msgs.msg import RecordedRotation
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from check_tamu_turn import open_turn_bag
from compare_images import make_sweep
from compare_playback import comparison_command, stop


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def matrix(transform):
    p, q = transform.translation, transform.rotation
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [p.x, p.y, p.z]
    return result


def read_turn(bag):
    reader, start, config = open_turn_bag(bag)
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    reader.seek(start)
    _, raw, *_ = reader.read_next_ext()
    tree = {m.child_frame_id: m for m in deserialize_message(raw, TFMessage).transforms}
    mount = TransformStamped()
    mount.header.frame_id, mount.child_frame_id = 'lester/sensor_plate_link', config.header.frame_id
    mount.transform.translation.x, mount.transform.translation.y = -0.85, 0.275
    mount.transform.rotation.z = np.sin(-0.0225 / 2)
    mount.transform.rotation.w = np.cos(-0.0225 / 2)
    fixed = [mount]
    while fixed[-1].header.frame_id != 'lester/base':
        fixed.append(tree.pop(fixed[-1].header.frame_id))

    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/Navtech/FFTData']))
    reader.seek(start + 868_500_000_000)
    poses, sweeps, rows = {}, [], []
    while reader.has_next():
        topic, raw, stamp, *_ = reader.read_next_ext()
        if stamp > start + 871_300_000_000:
            break
        if topic == '/tf':
            for m in deserialize_message(raw, TFMessage).transforms:
                if m.header.frame_id == 'lester/odom' and m.child_frame_id == 'lester/base':
                    poses[ns(m.header.stamp)] = m
        else:
            ray = deserialize_message(raw, HighPrecisionFFTData)
            if rows and rows[-1].angle - ray.angle > 180:
                if len(rows) == len({r.azimuth for r in rows}) == config.azimuth_samples:
                    sweeps.append(make_sweep(config, rows, len(sweeps)))
                rows = []
            rows.append(ray)
    poses = [poses[t] for t in sorted(poses)]
    if len(poses) < 2:
        raise ValueError('Expected lester/odom to lester/base TF near 869 seconds')
    sweeps = [s for s in sweeps if ns(poses[0].header.stamp) <= min(map(ns, s.timestamps)) and
              max(map(ns, s.timestamps)) <= ns(poses[-1].header.stamp)]
    if len(sweeps) < 5:
        raise ValueError('Expected five or more complete turns within TF coverage')
    return config, sweeps, fixed, poses


def interpolate_radar_poses(poses, fixed):
    # Standard rigid transforms, independent of the driver's tf2 interpolation.
    epoch = ns(poses[0].header.stamp)
    times = np.array([ns(p.header.stamp) - epoch for p in poses])
    matrices = np.stack([matrix(p.transform) for p in poses])
    rotation = Slerp(times, Rotation.from_matrix(matrices[:, :3, :3]))
    base_from_radar = np.eye(4)
    for tf in fixed:
        base_from_radar = matrix(tf.transform) @ base_from_radar

    def pose(stamps):
        t = stamps - epoch
        out = np.repeat(np.eye(4)[None], len(t), axis=0)
        out[:, :3, :3] = rotation(t).as_matrix()
        out[:, :3, 3] = np.array([np.interp(t, times, axis) for axis in matrices[:, :3, 3].T]).T
        return out @ base_from_radar

    return pose


def check(bag):
    config, sweeps, fixed, poses = read_turn(bag)
    pose = interpolate_radar_poses(poses, fixed)
    raw, corrected, errors = [], [], []
    with rclpy.init(), ExitStack() as cleanup:
        node = rclpy.create_node('tamu_deskew_check')
        cleanup.callback(node.destroy_node)
        dynamic, static = TransformBroadcaster(node), StaticTransformBroadcaster(node)
        pub = node.create_publisher(RecordedRotation, '/navtech_radar/recording/rotation', 4)
        clouds = {}
        node.create_subscription(PointCloud2, '/navtech_radar/point_cloud',
                                 lambda m: clouds.update({ns(m.header.stamp): m}), 5)
        args = comparison_command('navtech_radar_processing', 'fft_sweep_assembler')
        proc = subprocess.Popen([*args, '--ros-args', '-p', 'recorded_input:=true', '-p', 'publish_point_cloud:=true',
                                 '-p', 'peak_selection:=cfar', '-p', 'deskew_fixed_frame:=lester/odom',
                                 '-p', 'point_cloud_format:=extended', '-p', 'reliable_detections:=true'])
        cleanup.callback(stop, proc)

        def wait(ready):
            deadline = time.monotonic() + 10
            while not ready():
                if proc.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f'Failed to receive deskewed cloud after {len(errors)} sweeps')
                rclpy.spin_once(node, timeout_sec=0.02)

        wait(lambda: node.count_subscribers('/tf') and node.count_subscribers('/tf_static')
             and pub.get_subscription_count() and node.count_publishers('/navtech_radar/point_cloud'))
        static.sendTransform(fixed)
        dynamic.sendTransform(poses)
        for sweep in sweeps:
            stamps = np.array(list(map(ns, sweep.timestamps)), dtype=np.int64)
            pub.publish(RecordedRotation(configuration=config, image=sweep.image, source_format='tamu',
                                         encoder_values=sweep.encoder_values, sweep_counters=sweep.sweep_counters,
                                         sensor_ns=stamps.tolist()))
            start = ns(sweep.header.stamp)
            wait(lambda: start in clouds)
            cloud = clouds.pop(start)
            points = read_points(cloud)
            assert cloud.header == sweep.header and len(points) and np.all(points['flags'] == 3)
            row, bins = points['sweep_row'], points['range_bin']
            encoders = np.asarray(sweep.encoder_values)[row]
            fft = np.frombuffer(sweep.image.data, '<u2').reshape(sweep.image.height, sweep.image.width)
            np.testing.assert_array_equal(points['intensity'], fft[row, bins])
            np.testing.assert_array_equal(points['encoder'], encoders)
            np.testing.assert_allclose(points['time'], (stamps[row]-start)*1e-9, rtol=0, atol=2e-8)
            r = config.range_resolution * bins
            np.testing.assert_allclose(points['range'], r, atol=1e-5)
            phi = -2*np.pi * encoders / config.encoder_size
            local = np.column_stack((r*np.cos(phi), r*np.sin(phi), np.zeros_like(r), np.ones_like(r)))
            reference = pose(np.array([start]))[0]
            world = np.einsum('ijk,ik->ij', pose(stamps)[row], local)
            expected = (np.linalg.inv(reference) @ world.T).T[:, :3]
            xyz = np.column_stack([points[key] for key in ('x', 'y', 'z')])
            errors.append(np.linalg.norm(xyz - expected, axis=1))
            raw.append((reference @ local.T).T[:, :3])
            corrected.append(xyz @ reference[:3, :3].T + reference[:3, 3])
    errors = np.concatenate(errors)
    print(f'{len(sweeps)} turns, {len(errors)} returns, maximum XYZ residual {errors.max():.8f} m')
    assert errors.max() < 5e-5
    for label, scans in [('Uncorrected', raw), ('Deskewed', corrected)]:
        distance = np.concatenate([cKDTree(b).query(a)[0] for a, b in zip(scans, scans[1:])])
        print(f'{label} median distance to nearest return in next turn {np.median(distance):.4f} m')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    check(parser.parse_args().bag)

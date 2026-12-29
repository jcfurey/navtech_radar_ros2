"""Check the installed legacy MCAP path without adding a sentinel spoke."""
from array import array
from contextlib import ExitStack
import subprocess
import time

from compare_playback import comparison_command, stop
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_ross.msg import HighPrecisionFFTData, nav_msg
from navtech_radar_msgs.msg import FftSweep
import numpy as np
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import UInt64


def write_legacy_bag(path, invalid_tail=False, count=6):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    cfg = nav_msg(range_resolution=0.125, AzimuthSamples=4, EncoderSize=360,
                  BinSize=1250, RangeInBins=96, ExpectedRotationRate=4)
    config, topic = '/Navtech/Configuration_Topic', '/Navtech/FFTData'
    writer.create_topic(rosbag2_py.TopicMetadata(0, config, 'nav_ross/msg/nav_msg', 'cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(1, topic, 'nav_ross/msg/HighPrecisionFFTData', 'cdr'))
    writer.write(config, serialize_message(cfg), 9_800_000_000)
    for tick in range(count + invalid_tail):
        levels = array('H', [0]*96)
        levels[28], levels[40], levels[65] = 25000, 30000 + tick, 60000
        angle = 90*(tick % 4)
        ray = HighPrecisionFFTData(angle=float(angle), azimuth=angle, sweepCounter=tick,
                                   data=levels, size=95 if tick == count else 96)
        stamp = 10_000_000_000 + tick*62_500_000
        ray.header.stamp.sec, ray.header.stamp.nanosec = divmod(stamp, 10**9)
        writer.write(topic, serialize_message(ray), stamp)
    writer.close()


@pytest.mark.parametrize('implementation,invalid_tail', [('cpp_composed', False), ('cpp', True)])
def test_legacy_bag_final_turn(tmp_path, implementation, invalid_tail):
    bag = tmp_path/'legacy'
    write_legacy_bag(bag, invalid_tail)
    with rclpy.init(), ExitStack() as cleanup:
        node = rclpy.create_node('legacy_eof_check')
        cleanup.callback(node.destroy_node)
        sweeps, clouds, scans, reports = [], [], [], []

        def diagnostic(msg):
            for status in msg.status:
                if status.name.endswith(': sweep assembly'):
                    reports.append((status, {v.key: v.value for v in status.values}))

        node.create_subscription(DiagnosticArray, '/diagnostics', diagnostic, 10)
        reliable = implementation == 'cpp_composed'
        qos = 5 if reliable else qos_profile_sensor_data
        node.create_subscription(FftSweep, '/navtech_radar/fft/sweep', sweeps.append, 5)
        node.create_subscription(PointCloud2, '/navtech_radar/point_cloud', clouds.append, qos)
        node.create_subscription(LaserScan, '/navtech_radar/scan', scans.append, qos)
        child = subprocess.Popen(['ros2', 'launch', 'navtech_radar_processing', 'playback.launch.py',
                                  'bag:='+str(bag), 'implementation:='+implementation, 'max_range:=7.0',
                                  'max_points_per_spoke:=1', 'azimuth_offset_degrees:=90.0',
                                  'point_cloud_format:=extended', 'views:=false',
                                  'pace_playback:=' + str(reliable).lower(),
                                  'reliable_detections:=' + str(reliable).lower()])
        cleanup.callback(stop, child)
        deadline = time.monotonic()+12
        while (min(len(sweeps), len(scans), len(clouds)) < 2 or not reports
               or reports[-1][1]['clouds_generated'] != '2'):
            assert time.monotonic() < deadline and child.poll() is None, (
                [s.image.height for s in sweeps], len(scans), len(clouds))
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.count_publishers('/navtech_radar/fft/display') == 0
        assert node.count_publishers('/navtech_radar/fft/cartesian') == 0
        assert node.count_publishers('/navtech_radar/_playback_progress') == int(reliable)
        status, report = reports[-1]
        assert int(report['bag_spoke_count']) == 6 + invalid_tail
        assert report['received_spokes'] == '6'
        assert int(report['bag_spoke_shortfall']) == int(invalid_tail)
        if invalid_tail:
            assert status.level == DiagnosticStatus.WARN and 'Bag ended' in status.message
    assert [s.image.height for s in sweeps] == [4, 2]
    for turn, (sweep, cloud, scan) in enumerate(zip(sweeps, clouds, scans, strict=True)):
        n = sweep.image.height
        assert sweep.header == cloud.header == scan.header
        assert cloud.width == n and cloud.point_step == 32 and cloud.is_dense
        assert cloud.row_step == len(cloud.data) == n * 32
        assert [field.offset for field in cloud.fields] == [0, 4, 8, 12, 16, 20, 24, 26, 28, 30]
        points = read_points(cloud)
        np.testing.assert_array_equal(points['time'], np.arange(n) * 0.0625)
        np.testing.assert_array_equal(points['flags'], 1)
        np.testing.assert_array_equal(points['encoder'], sweep.encoder_values)
        np.testing.assert_array_equal(points['sweep_row'], np.arange(n))
        np.testing.assert_array_equal(points['range_bin'], 40)
        np.testing.assert_array_equal(points['range'], 5)
        np.testing.assert_array_equal(points['intensity'], 30000 + turn*4 + np.arange(n))
        np.testing.assert_allclose(points['x'], [0, 5, 0, -5][:n], atol=1e-6)
        np.testing.assert_allclose(points['y'], [5, 0, -5, 0][:n], atol=1e-6)
        np.testing.assert_array_equal(points['z'], 0)
        # The nearest scan echo stays independent of the one-point cloud cap.
        np.testing.assert_array_equal(scan.ranges[:n], [3.5]*n)
        assert np.all(np.isnan(scan.ranges[n:]))
        assert scan.angle_min == pytest.approx(np.pi / 2)


def test_player_waits_for_assembler_and_recovers_from_stall(tmp_path):
    """Emulate one progress update followed by a disconnected assembler."""
    bag = tmp_path/'paced'
    write_legacy_bag(bag, count=580)
    with rclpy.init(), ExitStack() as cleanup:
        node = rclpy.create_node('pace_check')
        cleanup.callback(node.destroy_node)
        received = []
        node.create_subscription(HighPrecisionFFTData, '/Navtech/FFTData',
                                 lambda msg: received.append(msg.sweepCounter), 1024)
        ack = node.create_publisher(UInt64, '/navtech_radar/_playback_progress', 1)
        command = comparison_command('navtech_radar_driver', 'bag_player')
        proc = subprocess.Popen([*command, str(bag), '--rate', '100', '--delay', '4',
                                 '--legacy', '--pace-by-assembler', '--wait-for-all-acked'],
                                stderr=subprocess.PIPE, text=True)
        cleanup.callback(stop, proc)

        def wait_for_count(count, timeout):
            deadline = time.monotonic() + timeout
            while len(received) < count:
                assert time.monotonic() < deadline, (len(received), proc.poll())
                rclpy.spin_once(node, timeout_sec=0.05)

        wait_for_count(512, 10)
        rclpy.spin_once(node, timeout_sec=0.1)
        assert len(received) == 512
        ack.publish(UInt64(data=64))
        wait_for_count(576, 1.5)
        rclpy.spin_once(node, timeout_sec=0.1)
        assert len(received) == 576
        wait_for_count(580, 5)
        assert received == list(range(580))
        _, log = proc.communicate(timeout=5)
        assert proc.returncode == 0 and 'no assembler progress' in log

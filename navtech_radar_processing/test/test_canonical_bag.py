"""Record the driver's own eight-bit output, then replay it through the installed launch."""
from contextlib import ExitStack
import subprocess
import time

from compare_playback import stop
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from navtech_radar_msgs.msg import RecordedRotation
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_ros import StaticTransformBroadcaster
import yaml


def rotation(index, rows):
    msg = RecordedRotation()
    cfg = msg.configuration
    cfg.header.frame_id = 'navtech'
    cfg.header.stamp.sec = 10
    cfg.header.stamp.nanosec = index * 250_000_000
    cfg.configuration_version = 1
    cfg.azimuth_samples, cfg.encoder_size = 4, 360
    cfg.range_bins, cfg.range_resolution, cfg.sample_bit_depth = 96, 0.1, 8
    cfg.expected_rotation_rate = 4
    img = msg.image
    img.header = cfg.header
    img.width, img.height, img.step, img.encoding = 96, rows, 96, 'mono8'
    pixels = bytearray(96 * rows)
    for row in range(rows):
        pixels[96 * row + 30 + row] = 120 + index + row
    img.data = bytes(pixels)
    msg.encoder_values = [90*i for i in range(rows)]
    if index == 2:
        msg.sensor_ns = [10_500_000_000 + i*62_500_000 for i in range(rows)]
    return msg


def test_canonical_bag_round_trip(tmp_path):
    bag = tmp_path/'canonical'
    base = '/navtech_radar/'
    recorded = '/robot' + base
    with rclpy.init(), ExitStack() as cleanup:
        node = rclpy.create_node('canonical_bag_check')
        cleanup.callback(node.destroy_node)
        clouds, scans, reports = {}, {}, []
        node.create_subscription(PointCloud2, base+'point_cloud',
                                 lambda m: clouds.update({m.header.stamp.nanosec: m}), qos_profile_sensor_data)
        node.create_subscription(LaserScan, base+'scan',
                                 lambda m: scans.update({m.header.stamp.nanosec: m}), qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, '/diagnostics',
                                 lambda m: reports.extend(dict((v.key, v.value) for v in s.values)
                                                          for s in m.status if s.name.endswith(': sweep assembly')), 10)
        rotations = node.create_publisher(RecordedRotation, base+'recording/rotation', 4)
        broadcaster = StaticTransformBroadcaster(node)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id, tf.transform.rotation.w = 'odom', 'navtech', 1.0
        broadcaster.sendTransform(tf)

        def wait(condition, proc):
            deadline = time.monotonic() + 18
            while not condition():
                assert proc.poll() is None and time.monotonic() < deadline, (clouds.keys(), scans.keys(), reports[-1:])
                rclpy.spin_once(node, timeout_sec=0.05)

        with ExitStack() as source:
            recorder = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(bag), '--topics',
                                         recorded+'configuration', recorded+'fft/spoke', '--disable-keyboard-controls'])
            source.callback(stop, recorder)
            proc = subprocess.Popen(['ros2', 'run', 'navtech_radar_processing', 'fft_sweep_assembler',
                                     '--ros-args', '-p', 'recorded_input:=true', '-p', 'minimum_spokes:=1',
                                     '-p', 'publish_scan:=true',
                                     '-p', 'publish_point_cloud:=true', '-p', 'peak_selection:=cfar',
                                     '-r', base+'configuration:='+recorded+'configuration',
                                     '-r', base+'fft/spoke:='+recorded+'fft/spoke'])
            source.callback(stop, proc)
            wait(lambda: rotations.get_subscription_count() and node.count_subscribers(recorded+'fft/spoke')
                 and node.count_subscribers(recorded+'configuration') and node.count_publishers(base+'scan'), proc)
            for index, rows in enumerate((4, 1, 3)):
                rotations.publish(rotation(index, rows))
                wait(lambda: len(clouds) == len(scans) == index + 1, proc)
                assert clouds[index*250_000_000].width == rows
                assert scans[index*250_000_000].time_increment == (0.0625 if index == 2 else 0)
                if index == 0:
                    wait(lambda: reports and reports[-1]['sweep_timing'] == 'frame timestamp fallback', proc)
            wait(lambda: reports and reports[-1].get('received_spokes') == '8', proc)
            assert reports[-1]['missing_bearing_cells'] == '4'
        original_clouds, original_scans = clouds.copy(), scans.copy()
        info = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
        counts = {e['topic_metadata']['name']: e['message_count'] for e in info['topics_with_message_count']}
        assert counts == {recorded+'configuration': 1, recorded+'fft/spoke': 8}

        for impl, deskew in [('cpp_composed', False), ('cpp', True)]:
            clouds.clear()
            scans.clear()
            reports.clear()
            with ExitStack() as playback:
                cmd = ['ros2', 'launch', 'navtech_radar_processing', 'playback.launch.py',
                       'bag:='+str(bag), 'implementation:='+impl]
                if deskew:
                    cmd.append('deskew_fixed_frame:=odom')
                proc = subprocess.Popen(cmd)
                playback.callback(stop, proc)
                wait(lambda: 500_000_000 in clouds and len(scans) == 3 and reports
                     and reports[-1].get('received_spokes') == '8', proc)
                assert reports[-1]['missing_bearing_cells'] == '4'
                assert reports[-1]['rejected_spokes'] == reports[-1]['buffer_resets'] == '0'
                assert int(reports[-1]['deskew_skipped_timing']) == (2 if deskew else 0)
                assert set(clouds) == ({500_000_000} if deskew else set(original_clouds))
                for stamp, cloud in clouds.items():
                    assert cloud == original_clouds[stamp]
                for stamp, scan in scans.items():
                    # Missing bearings carry IEEE NaN. Compare their binary representation.
                    assert scan.header == original_scans[stamp].header
                    assert scan.time_increment == original_scans[stamp].time_increment
                    assert scan.ranges.tobytes() == original_scans[stamp].ranges.tobytes()
                    assert scan.intensities == original_scans[stamp].intensities


def test_extended_cloud_source_rows_and_timing():
    """Stable encoder sort must preserve duplicate rows and signed sensor times."""
    with rclpy.init(), ExitStack() as cleanup:
        node = rclpy.create_node('extended_cloud_check')
        cleanup.callback(node.destroy_node)
        clouds, reports = [], []
        node.create_subscription(PointCloud2, '/navtech_radar/point_cloud', clouds.append, qos_profile_sensor_data)
        node.create_subscription(DiagnosticArray, '/diagnostics',
                                 lambda msg: reports.extend({v.key: v.value for v in s.values}
                                                            for s in msg.status if s.name.endswith('sweep assembly')), 10)
        pub = node.create_publisher(RecordedRotation, '/navtech_radar/recording/rotation', 4)
        proc = subprocess.Popen(['ros2', 'run', 'navtech_radar_processing', 'fft_sweep_assembler',
                                 '--ros-args', '-p', 'recorded_input:=true', '-p', 'publish_point_cloud:=true',
                                 '-p', 'point_cloud_format:=extended', '-p', 'peak_selection:=cfar'])
        cleanup.callback(stop, proc)

        def wait(condition):
            deadline = time.monotonic() + 8
            while not condition():
                assert proc.poll() is None and time.monotonic() < deadline
                rclpy.spin_once(node, timeout_sec=0.05)

        wait(lambda: pub.get_subscription_count() and node.count_publishers('/navtech_radar/point_cloud'))
        msg = rotation(0, 4)
        msg.encoder_values = [270, 0, 0, 90]
        msg.configuration.range_gain = 1.25
        msg.configuration.range_offset = -0.5
        msg.sensor_ns = [1_710_000_000_000_000_000 + ns for ns in (0, -1000, 625000, 1875000)]
        pub.publish(msg)
        wait(lambda: clouds)
        data = read_points(clouds[0])
        np.testing.assert_array_equal(data['encoder'], [0, 0, 90, 270])
        np.testing.assert_array_equal(data['range_bin'], [31, 32, 33, 30])
        np.testing.assert_array_equal(data['intensity'], [121, 122, 123, 120])
        np.testing.assert_array_equal(data['sweep_row'], np.arange(4))
        np.testing.assert_array_equal(data['flags'], 1)
        np.testing.assert_allclose(data['range'], np.array([31, 32, 33, 30])*0.125 - 0.5)
        np.testing.assert_allclose(data['time'], [-0.000001, 0.000625, 0.001875, 0], atol=1e-10)
        assert clouds[0].header.stamp.sec == 1_710_000_000
        msg.receipt_ns = list(msg.sensor_ns)
        msg.sensor_ns = []
        pub.publish(msg)
        wait(lambda: len(clouds) == 2)
        recorder = read_points(clouds[1])
        np.testing.assert_array_equal(recorder['flags'], 5)
        np.testing.assert_array_equal(recorder['time'], data['time'])
        msg.receipt_ns = []
        pub.publish(msg)
        wait(lambda: len(clouds) == 3)
        fallback = read_points(clouds[2])
        np.testing.assert_array_equal(fallback['flags'], 0)
        np.testing.assert_array_equal(fallback['time'], 0)
        msg.image.data = bytes(4*96)
        pub.publish(msg)
        wait(lambda: len(clouds) == 4 and reports and reports[-1]['clouds_generated'] == '4')
        assert clouds[-1].fields == clouds[0].fields and clouds[-1].point_step == 32
        assert clouds[-1].width == clouds[-1].row_step == len(clouds[-1].data) == 0
        assert reports[-1]['points_generated'] == '12' and reports[-1]['empty_clouds'] == '1'

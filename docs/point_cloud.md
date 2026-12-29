# Using the Navtech point cloud

The assembler publishes one unorganized `sensor_msgs/msg/PointCloud2` on
`/navtech_radar/point_cloud` for each accepted sweep with a subscriber. The
default QoS is sensor data. A valid sweep with no peaks produces an empty cloud with
the same fields. Each return comes from one measured FFT bin. There is no
measured elevation, velocity or object classification.

## Choose what to run

- **Existing XYZI consumers** can keep the default playback arguments.
  Each point is 16 bytes. The cloud contains multiple peaks per bearing.
- **Mapping or registration** can use `point_cloud_format:=extended` for
  per-point timing and source indices. If the mapper handles motion itself,
  leave `deskew_fixed_frame` empty. Otherwise supply a continuous odometry
  frame with TF coverage for the whole sweep.
- **Cloud-only processing** can set `views:=false scan:=false`. This omits
  the display node. With no raw sweep or image subscribers the assembler
  also skips constructing the full FFT image. Raw topics remain available
  to consumers that subscribe later.
- **Offline recording** can set `reliable_detections:=true` and subscribe
  with reliable QoS to allow retries for scans and clouds. Readers that
  request best effort can still miss messages. Start readers before the
  player and allow time for discovery with `start_delay`. On counted ROS 2
  bags, `pace_playback:=true` lets the native player slow down when the
  assembler falls behind. It does not wait for downstream cloud readers.

```bash
ros2 launch navtech_radar_processing playback.launch.py bag:=/path/to/ros2_mcap \
  point_cloud_format:=extended views:=false scan:=false \
  reliable_detections:=true pace_playback:=true
```

For TAMU playback with the radar mount transform available, add
`frame_id:=lester/navtech deskew_fixed_frame:=lester/odom`. The installed
assembler executable uses `publish_point_cloud:=true` to enable clouds when
run directly. Playback selects CFAR by default. The standalone executable
defaults to `peak_selection:=threshold`. The extended format requires FFT
data. Vendor products with precomputed coordinates have their own schemas.

## Extended point fields

Each field has count 1. Read offsets from `fields` and respect `is_bigendian`
and `point_step`. The first four fields match the XYZI offsets, but extended
points have a **32-byte stride**. At 400 rows and the default 48-return cap,
the maximum payload is 600 KiB per full turn, compared with 300 KiB for XYZI.

| Offset | Field | Type | Meaning |
| ---: | --- | --- | --- |
| 0, 4, 8 | `x`, `y`, `z` | FLOAT32 | Metres in the radar frame. +x forward, +y left, +z up. |
| 12 | `intensity` | FLOAT32 | Original 8- or 16-bit FFT level, without normalization. |
| 16 | `time` | FLOAT32 | Signed seconds from the cloud header stamp. Check bit 0 before use. |
| 20 | `range` | FLOAT32 | Calibrated range in metres at acquisition, before deskew. |
| 24 | `encoder` | UINT16 | Native clockwise encoder count. |
| 26 | `range_bin` | UINT16 | Zero-based column in the matching sweep image. |
| 28 | `sweep_row` | UINT16 | Zero-based row in the matching, stably encoder-sorted sweep. |
| 30 | `flags` | UINT16 | Bit mask for row timing and motion compensation. |

- Bit 0 (`1`) means the sweep has usable row times. Zero seconds is a valid
  offset for the reference row. When timing is missing, indistinguishable
  or derived from a single frame timestamp, this bit is clear and `time` is 0.
- Bit 1 (`2`) means XYZ has already been deskewed to the header time. Keep
  these coordinates unchanged when applying the vehicle pose at that time.
- Bit 2 (`4`) identifies recorder time on a timed row with unset sensor clock
  fields and a receipt stamp equal to the row stamp. Account for recorder
  latency when aligning those points to other sensors.

The header retains the first accepted spoke's timestamp before sorting.
Rows with the same encoder remain distinct. Points appear in increasing
range within a row. A timestamp inversion can produce a negative offset.
Use the matching `FftSweep.timestamps[sweep_row]` for exact integer timestamps.
Deskew changes only XYZ. Pitch, roll and vertical motion can yield nonzero z.

This C++ example reads the extended layout on a host with matching byte
order. A mapper can use the signed offsets on timed points that still
need motion compensation. When aligning multiple sensors, decide whether
to accept points with recorder time (bit 2).

```cpp
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cstdint>

template <class Consume>
void visit_uncompensated(const sensor_msgs::msg::PointCloud2 &cloud, Consume consume) {
  using sensor_msgs::PointCloud2ConstIterator;
  if (cloud.data.empty())
    return;
  PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  PointCloud2ConstIterator<float> dt(cloud, "time");
  PointCloud2ConstIterator<std::uint16_t> flags(cloud, "flags");
  for (; x != x.end(); ++x, ++y, ++z, ++dt, ++flags) {
    if ((*flags & 1u) && !(*flags & 2u))
      consume(*x, *y, *z, *dt, bool(*flags & 4u));
  }
}
```

The [native layout test](../navtech_radar_processing/test/test_point_cloud.cpp)
also reads the source bin and row with ROS iterators.

If a requested deskew cannot run, check `/diagnostics`. A rising
`deskew_skipped_timing` means the input lacks distinct usable row times.
`deskew_pending` indicates a cloud waiting for TF. `deskew_dropped` counts
abandoned clouds. The assembler retries one cloud for up to one wall-clock
second or until its successor arrives. `clouds_generated`, `empty_clouds`
and `points_generated` count extraction before the TF step. For counted bags,
check `bag_spoke_shortfall` after the player exits and the input has gone
idle. This catches missing spokes even if a whole turn went missing.

## Tune the return density

Start with the useful distance interval (`min_range`, `max_range`, in metres).
The intensity floor and CFAR offset are in raw FFT units and depend on bit
depth. `min_peak_separation` suppresses nearby CFAR peaks on the same ray.
`max_points_per_spoke` limits the strongest remaining peaks in the cloud.
Zero removes that cap. The scan selects its nearest or strongest return
independently. Both outputs share the range gates and detection thresholds.

On the [RADIATE tiny_foggy sample](https://github.com/marcelsheeny/radiate_sdk/tree/b1d5de559784b3aa57bea99b00c13d495d79e846/data/radiate/tiny_foggy),
raising `recorded_threshold_8bit` from 24 to 48 reduced total points by 61.7%
while retaining 91.7% of the points inside annotated vehicle boxes. This is
a useful setting to try on that scene. The 8-bit default remains 24.

| Floor | Total returns | Inside vehicle boxes | Boxes with ≥3 returns |
| ---: | ---: | ---: | ---: |
| 24 | 235,584 | 1,353 | 42/42 |
| 48 | 90,166 | 1,241 | 42/42 |
| 72 | 40,923 | 961 | 40/42 |

These are 42 annotations of four vehicles across 18 frames. A point in
overlapping boxes counts once toward the total inside. Other surfaces
can yield valid returns outside the boxes. Coverage alone cannot establish
precision or recall. The check uses the SDK's [box rotation convention](https://github.com/marcelsheeny/radiate_sdk/blob/master/radiate.py#L772-L791)
and [Cartesian resolution](https://github.com/marcelsheeny/radiate_sdk/blob/master/config/config.yaml#L48-L54).
RADIATE supplies a frame stamp, so leave deskew off.

```bash
ros2 launch navtech_radar_processing playback.launch.py recording:=/path/to/radiate/tiny_foggy \
  recorded_threshold_8bit:=48
```

For the **16-bit** TAMU recording, keep the 22,000 floor and 3,000 CFAR
offset as a starting point. On 32 complete turns, reducing the per-spoke
limit from 48 to 8 removed only 3 of 25,874 points. Raising the floor to
24,000 removed 14,137 points. Check weak, distant targets before increasing
the floor for mapping.

## Repeat the checks

To isolate the cloud computation on one CPU, build in Release mode with
`BUILD_TESTING=ON`. Run the native test from the colcon workspace root.
Adjust the path if the workspace uses a custom build base.

```bash
build/navtech_radar_processing/test_point_cloud --benchmark
```

For the end-to-end checks, run from the driver checkout after sourcing the
Release build. Use a private ROS domain. The deskew check uses SciPy for
independent pose interpolation and nearest-neighbor distances.

```bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/check_radiate_cloud.py /path/to/radiate/tiny_foggy --thresholds 24 48 72
python3 tools/compare_playback.py /path/to/tamu_mcap --rotations 192 --check-exports
python3 tools/check_tamu_deskew.py /path/to/tamu_mcap
OMP_WAIT_POLICY=PASSIVE python3 tools/stress_playback.py --synthetic dense \
  --rotations 96 --hz 16 --composed --native-player --point-cloud-format extended \
  --reliable-detections --pace-playback
```

On TAMU route 1, run 2, 153,883 points and 61,675 projected scan returns
matched their input bins across 192 turns. During the turn near 869 s, the
test paired ten complete sweeps with recorded transforms. It computed each
pose with linear translation and spherical quaternion interpolation. The
largest XYZ difference over 9,369 returns was 0.0000072 m. Median distance
to the nearest return in the next sweep, evaluated in odometry coordinates,
fell from 0.256 m to 0.228 m with deskew. The provisional viewer mount,
moving objects and density affect this result. This measures numerical
agreement and local alignment. Physical accuracy needs independent calibration.

See [playback validation](playback_validation.md#point-cloud-and-throughput-checks)
for CPU measurements and delivery checks.

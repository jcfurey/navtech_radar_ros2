# Playback validation (2026-09-28)

Validated on ROS 2 Lyrical, Python 3.14.4, NumPy 2.3.5. The changes affect the
legacy adapter and sweep assembler; a live radar transport is still unimplemented.

## Automated checks

The driver and processing packages register pytest suites through
`ament_cmake_pytest` and `ament_cmake_ros`. Tests instantiate the actual nodes
and generated message classes. Publication capture serializes and deserializes
outputs to check message representation. Separate DDS tests exercise namespace
resolution, configuration durability, and the configuration/spoke/sweep path.
No radar hardware or recorded bag is required for these tests.

## Recorded-data check

The first 16,000 radar spokes in
`tamu_full_stack_route_1_run_2_2024-04-23-10-27-20_ros2_mcap` were read with
`rosbag2_py.SequentialReader`, adapted, and passed into the assembler callbacks.
Every emitted image row was compared against its original spoke using sensor
timestamp and sweep counter. Encoder counts, host stamps, image dimensions,
little-endian uint16 samples and ROS serialization were also checked.

Results:

- One distinct configuration: 400 azimuths, encoder size 5600, 6000 bins,
  approximately 0.0438 metres/bin, 4 revolutions/second.
- 40 published sweeps: one initial partial sweep of 234 rows and 39 sweeps of
  400 rows. The final 166 spokes remained buffered pending the next wrap.
- No rejected spokes or discarded sweeps in this segment.
- Every published FFT sample and checked metadata field matched its source.

This validates recorded-message conversion and assembly. It does not measure
DDS delivery of the full bag, the complete recording, or live hardware behavior.

## Assembly performance

Compared against `abf90aa`, using the same 16,000 decoded `FftSpoke` messages
and their recorded configuration. Publishers were replaced with no-op sinks to
isolate callback and image construction cost. Point-cloud generation was off.
Each timing is the median of three runs with a fresh node. A separate run with
`tracemalloc` measured peak allocations during callbacks; already decoded input
messages were outside the measurement.

| Measurement | Before | After |
| --- | ---: | ---: |
| Callback time for 16,000 spokes | 109.35 ms | 79.03 ms |
| Peak traced callback allocations | 19,629,260 bytes | 10,155,884 bytes |

On this machine, this is about 28% less callback time and 48% lower peak traced
allocation. It is not an end-to-end ROS throughput benchmark. The improvements
come from retaining read-only NumPy views of ROS uint16 buffers, directly filling
the ROS image byte array, and avoiding projection for discarded sweeps. The last
optimization is not exercised by this point-cloud-disabled benchmark.

## SDK review

The pinned IASDK commit is still `62759ba2f60bcef6e3787d889aba6b0773dde647`.
The playback packages use the SDK as a protocol reference. They build independently
of the vendor submodule.

The C++ `FFT_data::timestamp_sec()` / `timestamp_nsec()` accessors and the
recorded legacy messages use seconds and nanoseconds. The adapter should not
apply the standard NTP epoch or binary-fraction conversion merely because the
ROS field names contain `ntp`. Original wire bytes cannot be reconstructed from
these legacy messages.

Before implementing live transport, enforce packet boundaries before using the
SDK's C++ overlay API. In `Colossus_TCP_network_message.cpp`, `Message::is_valid()`
only checks `data.empty()` before reading the signature/header, and
`payload_size()` has the same empty-only guard. In
`Colossus_TCP_network_message.h`, `view_as<T>()` directly reinterprets the
buffer. These APIs should not be called on unvalidated truncated input.
`Header_and_payload::to_vector()` also uses the fixed typed header size, while
FFT packets expose `fft_data_offset()`. Future live-transport fixtures should
cover short headers, advertised versus received payload length, FFT offsets,
odd-length 16-bit payloads, and oversized frames before any overlay/allocation.

These are integration constraints found by source inspection, not a claim that
the SDK's normal TCP receiver passes truncated buffers. The SDK's bundled ROS
examples remain excluded from colcon and are not the production ROS API.

## Heading, adaptive detections and LaserScan (2026-10-01)

Built `navtech_radar_processing` and `tamu_bag_viz` on ROS 2 Lyrical. The
registered suites passed: 83 processing tests and 17 driver tests. Added cases
cover additive CFAR against explicit scalar training windows, unsigned sample
overflow, clutter transitions, peak separation, scan nearest/strongest policy,
the independent cloud point budget, duplicates and missing bearings, partial
scan angle/stamp alignment, acquisition timing, azimuth offsets, and timestamped
TF heading queries including an inverted radar mount.

The first 4,000 recorded spokes were passed through the real adapter and
assembler callbacks with CFAR, cloud and scan outputs enabled. A
`rosbag2_py.SequentialReader` also supplied recorded TF to the visualizer's
buffer. The existing placeholder mount was added as a static transform. Each
emitted FFT row was compared with the original bag sample, indexed by sensor
timestamp and sweep counter. ROS serialization, scan ranges/angles/frame,
coverage and point counts were checked.

Results:

- 10 sweeps: one initial 234-row partial sweep, then nine 400-row sweeps;
  166 spokes remained buffered. No rejected spokes or discarded sweeps.
- All emitted uint16 FFT samples and checked encoder values matched the source.
- The partial scan had 166 missing bearings; each complete scan had none.
- Complete sweeps retained 808–842 cloud points and 324–337 finite scan returns
  with the default CFAR settings. The last sweep retained 808 cloud points,
  versus 3,316 with fixed-threshold extraction and the same 48-point budget.
  This measures selection density, not accuracy against labeled targets.
- `scan_time=0.25` s. Maximum timestamp deviations from the nominal 625 µs
  angular cell period ranged from about 71 to 388 µs per sweep. Every sampled
  sweep therefore used `time_increment=0` rather than a uniform motion model.
- Map yaw was available on eight of the ten sweeps and the vehicle-forward
  transform on nine. Early sweeps precede enough recorded TF history; missing
  heading remains explicitly unavailable.

The previews [plan view](radar_heading_plan.png) and
[range–azimuth image](radar_heading_polar.png) show the final complete sweep with
timestamped TF annotations. Yaw is relative to `lester/map`; the radar mount
remains a visualization placeholder, so these are not calibrated geographic
heading or radar-to-lidar alignment results.

A headless installed launch in isolated local domain 92, with
`radar_namespace=front`, `radar_scan=true` and `radar_point_cloud=true`, delivered
five messages on each of `/front/navtech_radar/scan`,
`/front/navtech_radar/point_cloud` and `/front/navtech_radar/fft/cartesian` to
real DDS subscribers. Message dimensions, range count, period and radar frame
were checked. All launch processes exited cleanly after a single parent SIGINT.
This exercises the installed pipeline and namespace handling, but does not
validate the entire bag, detection accuracy, or the RViz GUI.

## Planar mounting correction (2026-10-01)

The cloud appeared horizontally mirrored relative to the correct radar-frame
images. The provisional LWLRF-derived roll of 3.14 rad reverses the mounting
frame's +y direction: a return at radar `(0, 10, 0)` becomes approximately
`(-0.225, -9.997, 0.016)` after that rotation and the -0.0225 rad yaw, before
translation. With roll 0, it becomes `(0.225, 9.997, 0)`, preserving left/right.

The workspace launch and robot-description defaults now use roll 0. The
[workspace patch](tamu_planar_mount.patch) preserves both edits in this driver
repository. The historical `LWLRF` source is unchanged. This corrects the
display convention; translation and yaw still require physical calibration.
That change addressed only the mount. The encoder sign was subsequently checked
against vehicle motion as described below.

Validation expands the installed robot Xacro, checks agreement with the launch
default, and verifies that +y retains positive mounting-frame y. A second
headless DDS playback check also verifies the live static TF has zero roll and
pitch while delivering the namespaced radar scan, cloud and image products.

## Native playback comparison

On November 17, 2026, both installed implementations processed the first partial
revolution and the next 32 complete revolutions of the April 2024 route 1/run 2
recording on ROS 2 Lyrical (Linux x86-64, CMake Release). The partial revolution
served as warmup. Both runs used 400 spokes × 6,000 uint16 samples per full
revolution, identical CFAR parameters, a 48-point cloud budget per spoke and
nearest-return scans.

| Measured time for 32 full revolutions | Python | C++ |
| --- | ---: | ---: |
| Adapter CPU | 4.27 s | 1.60 s |
| Assembler CPU | 6.93 s | 2.56 s |
| Combined node CPU | 11.20 s | 4.16 s |
| Elapsed including feeder, DDS, and output checks | 6.65 s | 3.41 s |

The [comparison script](../tools/compare_playback.py) preloads the bag's spokes,
publishes the recorded configuration and verifies all four outputs with a probe
before sending bounded bursts of recorded legacy FFT messages.
It waits for the sweep, mono16 image, point cloud, and scan after each wrap.
CPU measurements use the two child processes' user and system time with
subscribers active. The feeder, file I/O, image renderer and RViz are outside
the combined CPU measurement. This is a single-machine comparison for this
workload. Whole-bag playback also carries the other sensors and repeated
configuration messages.

All 33 recorded raw images matched the source samples byte-for-byte, including
rows with equal encoder counts in their arrival order. Both implementations
agreed on sweep metadata, relative sequence numbers, scan fields, and the exact
range and intensity array bytes. Cloud sizes, intensity and
z matched exactly, with xy checked at 2e-6 relative / 2e-5 m absolute tolerance.
Both adapters used the same frozen simulated clock for comparable receipt stamps.

The registered tests include a synthetic installed-executable comparison covering
an initial partial sweep, duplicate and missing bearings, full regular timing,
CFAR and fixed thresholds, nearest/strongest scan selection, azimuth offset and
cloud budget. Run the [standalone build and tests](../README.md#standalone-playback-on-ros-2-lyrical)
for the configuration used here.

A fresh clone built all four packages against the Lyrical underlay with the
optional IASDK submodule uninitialized. `rosdep check` found all dependencies
and `colcon test-result` reported zero failures. Running the installed
`playback.launch.py` on the same MCAP delivered five 400-ray scans, five
nonempty XYZI clouds and five 800 × 800 Cartesian images to a headless DDS
subscriber. All three products used the `navtech` frame.

## Native image comparison

The [image comparison script](../tools/compare_images.py) feeds the installed C++
and Python visualizers identical sweeps from the route 1/run 2 recording. On
ROS 2 Lyrical, both produced identical headers, dimensions, encodings, strides
and pixel bytes for the annotated polar and Cartesian views on 32 full revolutions.
With the default display settings, the C++ visualizer used 1.49 s of process CPU
and the Python visualizer used 2.51 s. Each process had subscribers for both
views. Measurement started after an initial partial sweep warmed the projection
cache. Bag decoding, sweep assembly, the comparison process and RViz were
outside the measurement. The replay used empty heading frame parameters.

The installed-executable tests also compare single-view subscribers, padded
big-endian samples, azimuth offsets, duplicate and missing rows, cropped range
pooling, contrast history across rewinds and configuration changes, and gamma.
A timestamped TF fixture checks the arrow and heading text against an interpolated
45-degree vehicle yaw, then seeks before the transform history and checks the
unavailable-heading display.

## Bearing and range validation

A near-stationary turn in the April 2024 TAMU route 1/run 2 recording gives an
independent check on left and right. Near 869 s, the vehicle translated 0.014 m
and yawed −20.314° between two sweep midpoints one second apart, using
interpolated `/lester/odom` poses. Stationary surroundings should therefore
move toward positive body bearings. Cross-correlation of the two installed
renderers' plan views measured a +20.700° scene shift, within one 0.9° sample.
This tests handedness on the zero-roll TAMU installation. The constant mounting
yaw and translation still require an external calibration.

With the standalone workspace sourced, run the check on the original MCAP
directory. It compares both executables' Cartesian pixels, samples the 12–45 m
annulus in counterclockwise ROS bearings, and correlates the azimuth profiles
after standardizing each range column. [Regression script](../tools/check_tamu_turn.py)

```bash
python3 tools/check_tamu_turn.py /path/to/tamu_full_stack_route_1_run_2_2024-04-23-10-27-20_ros2_mcap
```

The legacy recording supplies nominal spacing only. A separate canonical DDS
fixture uses 0.5 m nominal spacing, gain 2 and offset +1 m. Bins 2 and 4 appear
at 3 m and 5 m on both installed assemblers, and the 7 m return lies outside
the selected range. Other fixtures cover negative offsets, metric CFAR peak
separation, the calibrated image projection, empty scan rays and zero-stamp TF.
The recorded previews above use the corrected bearing with the zero-roll mount.

## Sweep continuity and motion compensation

The installed C++ and Python assemblers were tested with a forward timestamp
jump, two distinct encoder counts in one angular cell, and contradictory
encoder and angle fields. Each case produced a subsequent valid sweep after
the incomplete group was discarded. A separate fixture combines a 90° rotation
with 3 m of horizontal and 3 m of vertical translation from a nonidentity
initial pose. Delivering the final TF after the raw sweep verifies interpolation,
the sign of the correction, its z component, and publication of the complete
cloud after TF arrives.

For a recorded-data check, the standalone launch replayed the route 1/run 2
turn near 869 s with the recorded odometry TF and the TAMU workspace's
provisional static radar mount. Each return in the uncompensated cloud was
matched to its sweep-row timestamp by encoder bearing. Its independently
computed reference position was obtained by transforming it into `lester/odom`
at acquisition, then back into `lester/navtech` at the first spoke.

| Complete sweep | Returns | Median correction | Largest correction |
| --- | ---: | ---: | ---: |
| First turn fixture sweep | 1,004 | 0.831 m | 4.708 m |
| Fifth turn fixture sweep | 878 | 1.317 m | 8.663 m |

Both installed implementations agreed with those positions. The largest C++
coordinate residual was below 4 µm against the same recorded poses. This
measures numerical agreement with the TF trajectory. Absolute mapping accuracy
also depends on the radar mount, timestamps, odometry and motion of reflectors.

## Packet loss across encoder zero

In the April 2024 route 1/run 2 recording, the check keeps the first 201
spokes of one complete turn and the last 300 of the next. It deliberately
removes the intervening 299 spokes. The encoder goes from 180.836° to 90.836°
across a 187.574 ms gap and the packet counter advances by 300. The default
180° wrap detector previously combined both groups into a 501-row sweep
spanning 0.499 s. Both corrected assemblers emitted separate 201-row and
300-row sweeps, with every retained FFT row matching its original spoke.

From the driver checkout with its ROS workspace sourced, replay this case through
the installed C++ nodes and the source-checkout Python reference nodes. The check compares each sweep's row bytes,
counters, encoders and timestamps against its retained input group. It also
compares the two implementations' scan and cloud outputs.

```bash
ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tools/compare_playback.py /path/to/ros2_mcap --check-boundary-loss
```

## Paced load and export accuracy

The November 2026 run used a Release build on ROS 2 Lyrical with Cyclone DDS
and a Ryzen Threadripper 3970X. The feeder replayed pre-serialized legacy FFT
spokes from TAMU route 1/run 2 in eight-packet batches. Sensor timestamps
retained their recorded values at every replay rate. An external subscriber
received the sweep, mono16 image, both annotated BGR8 views, LaserScan and
PointCloud2. A turn counted as complete only when all six start stamps matched
and both raw payloads matched the SHA-256 of the original sorted FFT rows.
Latency runs from submission of the wrap packet to receipt of the last product.
[Stress tool](../tools/stress_playback.py)

| Offered turns/s | Baseline complete out of 48 (`a59f742`) | Tuned separate processes | Tuned composed process |
| ---: | ---: | ---: | ---: |
| 4 (native rate) | 48 | 48 | 48 |
| 8 | 48 | 48 | 48 |
| 12 | 8 | 15 | 48 |
| 16 | 3 | 3 | 5 |

At 4 Hz, baseline p95 latency was 111.9 ms and the three nodes used 9.84 s
of CPU over 48 turns. The composed pipeline measured 68.3 ms and 6.84 s.
At 16 Hz all three configurations delivered 48 messages on each topic,
but many raw images had missing rows. These single-host figures include DDS
and observer scheduling. The CPU figures exclude the feeder and observer.

A longer composed replay at 12 Hz delivered all six products for 192/192
turns (76,800 spokes). P95 latency was 71.5 ms, maximum latency was 73.4 ms,
and the container reached 82.6 MiB peak RSS. This segment exposed three
isolated backward acquisition steps of 81,564, 148,096 and 118,947 ns.
Before the timestamp fix, those same turns lost their leading rows even
though the source packet counters and encoders advanced normally. The
assembler now retains the recorded stamps and marks scan timing irregular.

From the driver checkout with the workspace sourced, run the same checks on
a private localhost ROS domain. Omit `--composed` to measure separate processes.
The synthetic inputs have the recorded 400 × 6000 geometry and 4 Hz sensor
clock. The quiet input stays below the intensity threshold. The dense input
fills the 48-point cloud budget on every spoke. Both fixtures delivered all six
products on 48/48 turns at 4 Hz. P95 latency was 77.9 ms for quiet input and
102.3 ms for dense input.

```bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/stress_playback.py /path/to/ros2_mcap --rotations 192 --hz 12 --composed
python3 tools/stress_playback.py --synthetic quiet --rotations 48 --hz 4 --composed
python3 tools/stress_playback.py --synthetic dense --rotations 48 --hz 4 --composed
python3 tools/compare_playback.py /path/to/ros2_mcap --rotations 192 --check-exports
python3 tools/compare_images.py /path/to/ros2_mcap --rotations 192
python3 tools/check_tamu_turn.py /path/to/ros2_mcap
```

The installed composed-launch test feeds four unequal cardinal targets, a
dense group of equal-strength returns, and an inverted pair of sensor stamps.
It reads the images with `cv_bridge`, projects the LaserScan with
`laser_geometry`, and decodes XYZI fields with `sensor_msgs_py`. It checks the
same physical targets in every product, including the native clockwise bearing
that appears to the right of the sensor on the plan view.
[Export regression](../navtech_radar_processing/test/test_composed_exports.py)

A follow-up Release run used the composed pipeline, Cyclone DDS, the dense
400 × 6,000 fixture and 24 measured turns. Each run offered 9,601 spokes,
including the closing wrap. Counts below exclude discovery traffic.

| Offered turns/s | Adapter published | Assembler received | Missing bearing cells | Complete turns (all six outputs) |
| ---: | ---: | ---: | ---: | ---: |
| 4 | 9,601 | 9,601 | 0 | 24/24 |
| 16 | 9,601 | 6,207 | 3,394 | 2/24 |

At 16 Hz every output topic still delivered 24 messages. The missing cells
accounted for the difference between adapter publications and assembler
callbacks. Both runs had zero rejected spokes and zero assembler buffer
overflows. Each had one intentional time reset when the feeder rewound from
the discovery probe to the measured interval. The stress tool prints these
counter differences along with the independent image hash checks.

On the 192 measured TAMU turns, the independent ROS consumer check matched
153,883 cloud returns and 61,675 projected scan returns to their source FFT
intensities and metric bins. Maximum horizontal residuals were 0.0000126 m
for cloud points on encoder bearings and 0.0000250 m for projected returns
on the LaserScan angular grid. Both annotated BGR8 views matched the Python
reference byte-for-byte on all 192 turns. The odometry turn again produced
a +20.700° scene shift for −20.314° of vehicle yaw. These residuals in metres
measure conversion arithmetic.
Physical accuracy also depends on the sensor, timing and mounting calibration.

### C++ bag player through all six outputs

The Release build used the native MCAP player, an isolated executor for each composed stage, the default eight detector workers on the test host, and the default 1,024-spoke assembler queue. Each of the 96 measured turns had 400 spokes of 6,000 16-bit bins. The dense scene filled the 48-point cloud budget on every spoke. A separate ROS consumer checked both raw FFT hashes, all six topic stamps, scan dimensions and cloud counts.

| Scheduled turns/s | Measured turns/s at all six outputs | Received spokes including closing wrap | Missing bearing cells | Complete turns |
| ---: | ---: | ---: | ---: | ---: |
| 4 | 4.00 | 38,401 | 0 | 96/96 |
| 16 | 16.07 | 38,401 | 0 | 96/96 |

Both rows used the installed playback launch on localhost with Cyclone DDS. A second 16 Hz run with the native-player stress tool measured 16.03 turns/s and 94.9 MiB peak RSS for the component container. Every raw image matched, with zero rejected spokes and zero buffer resets. The measured frequency uses the interval between receipt of the last required product of the first and last complete turns. It excludes bag staging, discovery and shutdown.

The original Python-paced benchmark on the same final build delivered all 96 turns at an offered 13.37 Hz when asked for 16 Hz. It remains useful for measuring time from an individual wrap publication to its last product. The native-player mode measures the complete C++ playback path and stages its temporary MCAP before timing.

The current native-player mode uses the bag's exact spoke count and no
closing wrap. The older measurements above used one extra spoke.

```bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
python3 tools/stress_playback.py --synthetic dense --rotations 96 --hz 16 --composed --native-player
```

## Point cloud and throughput checks

The comparison used a Release build on ROS 2 Lyrical, a Threadripper 3970X
and Cyclone DDS on localhost unless stated otherwise. The baseline is
`7256c61` on the `cpp` branch.
The [point cloud guide](point_cloud.md) covers the optional extended layout,
the vehicle annotations and the independent motion check.

### Delivery and CPU time

The native player stress test sent 96 dense turns at 16 Hz with the same
1,280-byte DDS fragment setting in both builds. A turn counted only when all
six topics arrived with the expected stamp, both raw image hashes matched,
and scan and cloud checks passed. The baseline delivered 96 messages on
every topic, but only 17 complete turns in that run. The assembler missed
3,422 bearing cells. Three consecutive runs with concurrent raw writes and
passive OpenMP waiting delivered 96/96 each with zero missing cells. Measured
rates were 16.04–16.05 Hz. Data delivery depends on the host and DDS profile.

With extended clouds, the native stress test checked 1,843,200 points across
96 turns, including encoder, row, bin intensity, range, time and flags.
A separate run through `playback.launch.py` used a legacy MCAP without a
closing wrap packet. All 38,400 spokes contributed to 96 complete turns.
A cloud-only replay of 76,800 TAMU spokes with `views:=false scan:=false`
delivered 192 clouds at 16 Hz without a sweep subscriber. The finite player
used 4× playback with 4 Hz source timestamps, including repeated copies of
the same configuration.

### Recorded point cloud checks

One accelerated TAMU trial on a busy host with Fast DDS reported the
timestamp of row 27 as the start of turn 62. The checker exited at the
first mismatch, so final counters were unavailable. The cause remains
unconfirmed. A separate C++ recorder then captured full runs with pacing.
Two Fast DDS runs, one Cyclone DDS run and Fast DDS repeats limited to one
and two CPUs all produced identical timestamps and extended point data.
Across 192 turns, all 153,883 returns matched their FFT source row,
intensity, encoder, range and time. Maximum horizontal rounding error was
0.0000069 m. All five runs reported zero missing cells or shortfall.

For the 18 RADIATE fog frames with an intensity floor of 48, the C++
recorder captured one configuration and all 7,200 canonical FFT spokes.
Replaying the resulting MCAP with pacing reproduced all 90,166 extended
points and cloud timestamps byte-for-byte.

### Middleware and playback queues

In three Fast DDS runs at 16 Hz with extended clouds and reliable detections,
the original queue sizes yielded 94, 92 and 93 complete turns out of 96.
With a history of 2,048 messages on the reliable legacy input and four
frames on the sweep and image publishers, all three repeats yielded 96/96.
Peak component container RSS was 94.1–98.8 MiB in those runs. Larger
histories can retain more memory during backpressure. Slow readers and
different DDS settings can still cause loss.

With the previous two-second delay, short recordings could finish before
Fast DDS discovered all readers. The launch default is now four seconds.
Set `start_delay` to suit the host. Start readers first and check their
counts and diagnostics after playback.

### Playback under CPU contention

In the 96-turn test with extended clouds and reliable readers, both DDS
implementations delivered all six products at 4 Hz. Both also delivered
96 complete turns at 16 Hz in isolation. When the host was busy, the
assembler fell behind at 16 Hz and lost spokes even with reliable QoS.
The native player's optional pacing limits the number of outstanding
spokes. Its feedback covers input callbacks up to the assembler. Slow
downstream readers can still miss output.

To reproduce contention, the player, pipeline and consumer shared two or
four logical CPUs. The source had 48 dense turns with 19,200 spokes. The
requested rate was 16 Hz on Cyclone DDS. Results varied with CPU scheduling.

| CPU set | Pacing | Assembler received | Complete turns | All-output rate |
| --- | --- | ---: | ---: | ---: |
| 2,3 | Off | 12,271 | 7/48 | 9.99 Hz |
| 2,3 | On | 19,200 | 48/48 | 9.62 Hz |
| 2,3,4,5 | Off | 18,400 | 32/48 | 9.87 Hz |
| 2,3,4,5 | On | 19,200 | 48/48 | 15.27 Hz |

With pacing and the full CPU set, both DDS implementations delivered
96/96 extended clouds and matching products at both 4 Hz and 16 Hz.
Each run verified 1,843,200 points with no missing bearing cells.

The tool returns a failure below 95% of the requested speed, including
when all turns arrived. It measures speed between the first and last
complete turns. Check the count separately. Choose CPUs available on
your machine and omit `--pace-playback` to compare.

```bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
OMP_WAIT_POLICY=PASSIVE taskset --cpu-list 2,3 python3 tools/stress_playback.py \
  --synthetic dense --rotations 48 --hz 16 --composed --native-player \
  --point-cloud-format extended --reliable-detections --pace-playback
```

### Paired CPU comparison

For a separate paired comparison, `tools/compare_playback.py`'s
`run_pipeline` fed the same 32 complete TAMU turns to the C++ executables
from each build. The feeder waited for the raw sweep, image, cloud and scan
at each wrap. Four runs per build alternated order. The revised build used
`OMP_WAIT_POLICY=PASSIVE`, matching the launch default. All raw data, scan
values and XYZI bytes matched. Median assembler CPU time fell from 4.205 s
to 3.320 s. Adapter CPU time was 1.840 s and 1.835 s, respectively. Median
elapsed time fell from 3.987 s to 3.109 s. This test includes serialization
and a waiting consumer.

### Isolated peak detection

The following timings cover `PeakDetector::select` alone on one pinned core
with GCC `-O3`, the default CFAR settings and both scan and cloud enabled.
Each entry is the median of six runs, each using nine timed passes after
warmup. The selected indices and counts matched the baseline. The seeded
synthetic cases use 400 rows of 6,000 bins, either below threshold or uniform
across the 16-bit range.

| Input | Baseline ms/turn | Revised ms/turn |
| --- | ---: | ---: |
| TAMU, 32 turns | 0.665 | 0.635 |
| RADIATE tiny_foggy, 18 turns | 1.613 | 0.959 |
| Synthetic quiet | 0.430 | 0.436 |
| Synthetic dense | 18.554 | 11.578 |

Dense rows benefit most from compacting local maxima and comparing integer
CFAR sums directly. Sparse and fractional-offset cases retain floating-point
comparisons. A separate sanitizer run compared 54,000 selections with the
baseline, covering scan-only, cloud-only and combined output, variable row
widths up to 65,535 bins, thresholds, offsets, separation and point limits.
All matched under AddressSanitizer and UndefinedBehaviorSanitizer.

### Native cloud-only benchmark

The [C++ test](../navtech_radar_processing/test/test_point_cloud.cpp)
checks a full-width 65,535-bin row, CFAR equality and the extended layout
using ROS field iterators. Its optional `--benchmark` measures the detector
and cloud packing separately on one worker. It omits the scan, OpenMP,
TF, transport and external consumers. Run it with a Release build and
`BUILD_TESTING=ON` as described in the [point cloud guide](point_cloud.md#repeat-the-checks).

With 400 dense rows of 6,000 16-bit bins, the detector selected 19,200
points in 12.070 ms. Packing them took 0.122 ms for XYZI and 0.179 ms
for extended fields. On the quiet fixture selection took 0.584 ms.
Each value is the median of five runs pinned to one CPU, each reporting
the median of nine passes after warmup. The extended layout doubles the
payload, so transport overhead depends on the middleware and subscribers.

## Filtered point cloud validation

The native driver publishes an unordered `sensor_msgs/msg/PointCloud2` with four scalar FLOAT32 fields at byte offsets 0, 4, 8 and 12. The ROS consumer checked height 1, field counts, point and row strides, payload length, density, frame, timestamp, intensity and planar z. The reference independently selected every expected bin from the source FFT using the configured range gates and local maxima. For CFAR it averaged the 16 training cells on each side outside the four guard cells, applied the additive threshold and minimum separation, then retained the strongest 48 peaks per spoke. The comparison checked cardinality and ordered point values, so extra and omitted detections both fail. Cartesian coordinates are calculated in double precision and rounded once into the output FLOAT32 fields. [PointCloud2 definition](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/PointCloud2.msg) · [ROS body axes and units](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)

| Input and filter | Rotations checked | Expected and received points | Maximum XY error vs source geometry |
| --- | ---: | ---: | ---: |
| RADIATE, Boreas Road Trip, MAS10 sea fog, Thames, MulRan ParkingLot, Navtech road (8-bit), threshold | 82 | 1,404,703 | 0.0000107 m |
| Same 8-bit rotations, CFAR | 82 | 1,161,827 | 0.0000107 m |
| TAMU route 1/run 2 (16-bit), CFAR | 32 | 25,874 | 0.0000049 m |

A check against RADIATE's independently supplied Cartesian PNGs also tested horizontal orientation. At the projected locations of CFAR detections, the median per-frame correlation between point intensity and the published image pixel was 0.944 across all 18 frames. Reflecting the same points left-to-right gave −0.054. These checks establish how recorded returns are filtered and projected. Assessing obstacle precision and recall requires labelled targets, and absolute position accuracy depends on sensor and mounting calibration. [RADIATE sample](https://github.com/marcelsheeny/radiate_sdk/tree/b1d5de559784b3aa57bea99b00c13d495d79e846/data/radiate/tiny_foggy)

### Native recording replay

The installed composed launch replayed all 18 RADIATE tiny-foggy polar rotations at recorded speed on localhost. A separate ROS consumer compared the source-depth rotations, timestamps and 16-bit raw images to the polar PNGs. Both annotated BGR8 views matched the reference renderer byte-for-byte across all 18 turns. The consumer independently selected all 235,584 CFAR cloud points from the recorded bins. The largest horizontal difference was 0.00000539 m. All 7,200 finite scan ranges and intensities matched their source rows and bins. Launching the authors' Cartesian directory separately reproduced the pixels and timestamps of all 18 original mono8 images. [RADIATE source sequence](https://github.com/marcelsheeny/radiate_sdk/tree/b1d5de559784b3aa57bea99b00c13d495d79e846/data/radiate/tiny_foggy)

The automated native-reader tests subscribe over DDS for each supported file profile. Fixtures cover compressed COLRAW, CPR pairing, a lost encoder wrap, shuffled Oxford Offroad tar members, and ROS 1 bag chunks with uncompressed, BZ2 and LZ4 payloads. The road-cloud test checks both byte orders. The installed-package test checks the native executable format of each driver and processing program. [Recording regression tests](../navtech_radar_driver/test/test_native_recordings.py) · [Installed-package tests](../navtech_radar_processing/test/test_installed_pipelines.py)

### Navtech road exports

- A subscriber decoded all 1,541 ROS 1 filtered clouds, totaling 91,182,883 finite planar points. Headers, field definitions and full padded point buffers matched the original ROS 1 messages. In 32 time-aligned clouds, sampled filtered intensities correlated with the original radar FFT at the measured range and ROS bearing (median Pearson correlation 0.99993). The vendor's filtered intensity scale differs from the raw FFT.
- All 1,295 clouds in the manufacturer’s ROS 2 thresholded export declared their four scalar field counts as the number of points. Their XY radii reached 1,023 bins. The paired COLRAW configuration identifies 1,024 bins, 0.0438 m/bin, unity gain and zero range offset. On the exporter's nominal bearing grid, **all 27,982,007 nonzero-range returns** matched the raw intensity at the corresponding bin and clockwise bearing. The remaining 517,245 points are at the origin, where XY gives no bearing.
- Over localhost DDS at 8× playback, a standard ROS subscriber decoded all 28,499,252 corrected points in order, with exact source intensities and timestamps. Maximum radius was 44.8074 m. The maximum horizontal residual relative to the source bin and nominal bearing was 0.0000141 m. Three recorded clouds contained a different number of points from selecting every FFT sample above 70 in the paired rotation. Playback preserves the vendor's recorded selection. [Road cloud playback](recording-playback.md#navtech-road-cloud-coordinates)

From a sourced workspace and the driver checkout, use the two original road files and the converted TAMU bag to reproduce the source checks.

```bash
python3 tools/check_road_cloud.py /path/to/RadarDataFromVehicle_ThresholdedPointCloud /path/to/road.colraw
ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tools/compare_playback.py /path/to/tamu_mcap --rotations 32 --check-exports
```

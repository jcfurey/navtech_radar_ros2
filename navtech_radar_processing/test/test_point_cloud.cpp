// SPDX-License-Identifier: Apache-2.0
// Exercise the detector and PointCloud2 layout without a ROS graph. Optional
// timings exclude middleware, TF lookups, fixture generation and validation.
#include "planar_products.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace radar;

void check(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}

void check_limits() {
  // Exercise a near-maximum prefix sum. Every odd bin is a local maximum.
  // For each, the 2048 training cells average exactly 65534.5.
  Spoke row;
  row.data.resize(UINT16_MAX);
  for (size_t i = 0; i < row.data.size(); ++i)
    row.data[i] = 65534 + i % 2;
  const RangeAxis axis{1., 0.};
  DetectionSettings settings{0., 65535., 0., 0., 65534, 1024, 4, 0, true, true};
  PeakDetector detector;
  RowDetections out;
  detector.select(row.data, axis, settings, true, true, out);
  check(out.scan_bin == 1029, "wrong nearest bin");
  check(out.cloud_bins.size() == 31739, "wrong dense CFAR count");
  for (size_t i = 0; i < out.cloud_bins.size(); ++i)
    check(out.cloud_bins[i] == 1029 + 2 * int(i), "wrong peak order");

  row.azimuth = 65534;
  row.header.stamp.sec = 1710000000;
  row.header.stamp.nanosec = 999999000;
  auto reference = row.header;
  ++reference.stamp.sec;
  reference.stamp.nanosec = 0;
  auto cloud = empty_cloud(reference, true);
  append_points(*cloud, row, out.cloud_bins, axis, 0., 65535, cloud_time_valid);
  check(cloud->width == out.cloud_bins.size() && cloud->point_step == 32 &&
            cloud->row_step == cloud->width * 32 &&
            cloud->data.size() == cloud->row_step,
        "wrong cloud layout");
  using sensor_msgs::PointCloud2ConstIterator;
  PointCloud2ConstIterator<uint16_t> bin(*cloud, "range_bin"),
      source(*cloud, "sweep_row"), encoder(*cloud, "encoder"),
      flags(*cloud, "flags");
  PointCloud2ConstIterator<float> x(*cloud, "x"), dt(*cloud, "time"),
      intensity(*cloud, "intensity"), range(*cloud, "range");
  for (int expected : out.cloud_bins) {
    check(*bin == expected && *source == 65535 && *encoder == row.azimuth &&
              *flags == 1 && *x == expected && *range == expected &&
              *intensity == 65535 && *dt == -1e-6f,
          "invalid extended point");
    ++bin;
    ++source;
    ++encoder;
    ++flags;
    ++x;
    ++dt;
    ++intensity;
    ++range;
  }
  settings.cfar_offset = 0.5;
  detector.select(row.data, axis, settings, true, true, out);
  check(out.scan_bin == -1 && out.cloud_bins.empty(),
        "accepted peak equal to CFAR floor");
}

template <class Work> double median_us(Work work) {
  using Clock = std::chrono::steady_clock;
  std::array<double, 9> times;
  work();
  for (double &sample : times) {
    auto start = Clock::now();
    work();
    sample =
        std::chrono::duration<double, std::micro>(Clock::now() - start).count();
  }
  std::sort(times.begin(), times.end());
  return times[times.size() / 2];
}

void benchmark(bool dense) {
  std::mt19937 rng(350);
  std::vector<Spoke> rows(400);
  for (size_t i = 0; i < rows.size(); ++i) {
    auto &s = rows[i];
    s.azimuth = i * 14;
    s.azimuth_angle = tau * i / rows.size();
    s.header.stamp.sec = 10;
    s.header.stamp.nanosec = i * 625000;
    s.data.resize(6000);
    for (auto &level : s.data)
      level = rng() % (dense ? 65536 : 8192);
  }
  const DetectionSettings settings{2., 200., 3000., 0.5,  22000,
                                   16, 4,    48,    true, true};
  const RangeAxis axis{0.043800000101327896, 0.};
  PeakDetector detector;
  std::vector<RowDetections> selected(rows.size());
  const auto selection = median_us([&]() {
    for (size_t i = 0; i < rows.size(); ++i)
      detector.select(rows[i].data, axis, settings, false, true, selected[i]);
  });
  const size_t points = dense ? rows.size() * 48 : 0;
  std::cout << (dense ? "dense" : "quiet") << " points=" << points
            << " select_us=" << selection;
  for (bool extended : {false, true}) {
    Cloud::UniquePtr cloud;
    const auto packing = median_us([&]() {
      cloud = empty_cloud(rows.front().header, extended);
      cloud->data.reserve(points * cloud->point_step);
      for (size_t i = 0; i < rows.size(); ++i)
        if (!selected[i].cloud_bins.empty())
          append_points(*cloud, rows[i], selected[i].cloud_bins, axis, 0., i,
                        cloud_time_valid);
    });
    check(cloud->width == points, "unexpected benchmark point count");
    std::cout << (extended ? " extended_us=" : " xyzi_us=") << packing;
  }
  std::cout << '\n';
}
} // namespace

int main(int argc, char **argv) {
  try {
    check_limits();
    if (argc == 2 && std::string(argv[1]) == "--benchmark") {
      benchmark(false);
      benchmark(true);
    } else if (argc != 1) {
      throw std::invalid_argument("usage: test_point_cloud [--benchmark]");
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

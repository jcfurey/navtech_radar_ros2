// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "planar_products.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace radar {

// Only point-bearing spokes need a transform. end is the exclusive point index.
struct SpokePoints {
  builtin_interfaces::msg::Time stamp;
  uint32_t end;
};

class CloudDeskew {
public:
  CloudDeskew(rclcpp::Node &node, std::string fixed,
              rclcpp::Publisher<Cloud>::SharedPtr publisher)
      : node_(node), fixed_(std::move(fixed)), publisher_(std::move(publisher)),
        buffer_(node.get_clock(), tf2::BUFFER_CORE_DEFAULT_CACHE_TIME,
                tf2_ros::Buffer::RequiredInterfaces(node)),
        listener_(buffer_, tf2_ros::TransformListener::RequiredInterfaces(node),
                  false),
        timer_(node.create_wall_timer(std::chrono::milliseconds(50),
                                      [this] { retry(); })) {}

  void clear() {
    if (pending_)
      ++dropped_;
    pending_.reset();
  }

  uint64_t dropped() const { return dropped_; }
  bool pending() const { return pending_.has_value(); }

  void submit(Cloud::UniquePtr cloud, std::vector<SpokePoints> spans) {
    retry(true);
    if (cloud->header.frame_id == fixed_ ||
        nanoseconds(cloud->header.stamp) <= 0 ||
        std::any_of(spans.begin(), spans.end(),
                    [](const auto &s) { return nanoseconds(s.stamp) <= 0; })) {
      ++dropped_;
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                           "Skipping deskewed cloud: need positive acquisition "
                           "times and a distinct fixed frame");
      return;
    }
    pending_.emplace(Pending{std::move(cloud), std::move(spans),
                             Clock::now() + std::chrono::seconds(1)});
    retry();
  }

private:
  using Clock = std::chrono::steady_clock;
  struct Pending {
    Cloud::UniquePtr cloud;
    std::vector<SpokePoints> spans;
    Clock::time_point deadline;
  };

  void retry(bool superseded = false) {
    if (!pending_)
      return;
    auto &cloud = *pending_->cloud;
    const auto &spans = pending_->spans;
    const auto reference = rclcpp::Time(cloud.header.stamp);
    const auto &frame = cloud.header.frame_id;
    poses_.resize(spans.size());
    try {
      // The target half of the two-time transform is common to the entire
      // sweep. Resolve it once per attempt, without requiring TF for an empty
      // cloud. Do not modify any points until every source pose is available.
      tf2::Transform reference_from_fixed;
      if (!spans.empty())
        tf2::fromMsg(
            buffer_.lookupTransform(frame, fixed_, reference).transform,
            reference_from_fixed);
      // Look up the tail first: it is usually the sample still waiting for TF.
      for (size_t i = spans.size(); i-- > 0;) {
        const auto source = rclcpp::Time(spans[i].stamp);
        if (source == reference) {
          poses_[i].setIdentity();
        } else {
          tf2::Transform fixed_from_spoke;
          tf2::fromMsg(buffer_.lookupTransform(fixed_, frame, source).transform,
                       fixed_from_spoke);
          poses_[i] = reference_from_fixed * fixed_from_spoke;
        }
      }
    } catch (const tf2::TransformException &error) {
      if (superseded || Clock::now() >= pending_->deadline) {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                             "Dropping cloud without deskew TF: %s",
                             error.what());
        clear();
      }
      return;
    }
    uint32_t point = 0;
    for (size_t i = 0; i < spans.size(); ++i) {
      for (; point < spans[i].end; ++point) {
        auto *data = cloud.data.data() + size_t(point) * cloud.point_step;
        std::array<float, 3> xyz;
        std::memcpy(xyz.data(), data, sizeof(xyz));
        const auto p = poses_[i] * tf2::Vector3(xyz[0], xyz[1], xyz[2]);
        xyz = {float(p.x()), float(p.y()), float(p.z())};
        std::memcpy(data, xyz.data(), sizeof(xyz));
      }
    }
    publisher_->publish(std::move(pending_->cloud));
    pending_.reset();
  }

  rclcpp::Node &node_;
  std::string fixed_;
  rclcpp::Publisher<Cloud>::SharedPtr publisher_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::optional<Pending> pending_;
  std::vector<tf2::Transform> poses_;
  uint64_t dropped_{};
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace radar

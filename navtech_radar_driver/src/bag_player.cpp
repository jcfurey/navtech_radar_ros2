// SPDX-License-Identifier: Apache-2.0
#include "rosbag2_transport/player.hpp"
#include "std_msgs/msg/u_int64.hpp"
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

namespace {
// A reliable DDS write can complete before the assembler gets CPU time.
// Keep the player within half of the default 1024-spoke subscription queue.
class PlaybackWindow {
public:
  void confirm(uint64_t count) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (count <= received_ || count > sent_)
      return;
    received_ = count;
    ready_.notify_one();
  }

  void before_spoke() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (disabled_)
      return;
    if (sent_ - received_ >= limit &&
        !ready_.wait_for(lock, std::chrono::seconds(2), [this] {
          return sent_ - received_ < limit || !rclcpp::ok();
        })) {
      // A missing reader or a run of malformed legacy inputs must not
      // deadlock the player. Shortfalls remain visible in diagnostics.
      std::cerr << "bag_player: no assembler progress for 2 seconds, "
                   "continuing without pacing\n";
      disabled_ = true;
    }
    ++sent_;
  }

private:
  static constexpr uint64_t limit = 512;
  std::mutex mutex_;
  std::condition_variable ready_;
  uint64_t sent_{}, received_{};
  bool disabled_{};
};
} // namespace

// Use rosbag2's native transport and release its publishers at EOF, including
// the upstream publisher watched by the road cloud adapter.
int main(int argc, char **argv) {
  try {
    auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
    if (args.size() < 2)
      throw std::invalid_argument("missing bag directory");
    rosbag2_storage::StorageOptions storage;
    storage.uri = args[1];
    rosbag2_transport::PlayOptions play;
    play.clock_publish_frequency = 100;
    play.delay = rclcpp::Duration(2, 0);
    std::string spoke_topic;
    bool paced = false;
    for (size_t i = 2; i < args.size(); ++i) {
      if (args[i] == "--rate" && i + 1 < args.size()) {
        const auto &rate = args[++i];
        size_t end;
        play.rate = std::stof(rate, &end);
        if (end != rate.size() || !std::isfinite(play.rate) || play.rate <= 0)
          throw std::invalid_argument("invalid rate");
      } else if (args[i] == "--delay" && i + 1 < args.size()) {
        const auto &value = args[++i];
        size_t end;
        const double seconds = std::stod(value, &end);
        if (end != value.size() || !std::isfinite(seconds) || seconds < 0 ||
            seconds > std::numeric_limits<int32_t>::max())
          throw std::invalid_argument("invalid playback delay");
        play.delay = rclcpp::Duration::from_seconds(seconds);
      } else if (args[i] == "--pace-by-assembler") {
        paced = true;
      } else if (args[i] == "--legacy") {
        spoke_topic = "/Navtech/FFTData";
        // Retain just over five 400-spoke turns for reliable retransmission.
        for (auto topic : {"/Navtech/Configuration_Topic", "/Navtech/FFTData"})
          play.topic_qos_profile_overrides.emplace(
              topic, rclcpp::QoS(2048).reliable());
      } else if (args[i] == "--canonical" && i + 2 < args.size()) {
        play.topic_qos_profile_overrides.emplace(
            args[++i], rclcpp::QoS(32).transient_local());
        spoke_topic = args[++i];
        play.topic_qos_profile_overrides.emplace(spoke_topic,
                                                 rclcpp::QoS(512).reliable());
      } else if (args[i] == "--wait-for-all-acked")
        play.wait_acked_timeout = 2000;
      else if (args[i] == "--topics") {
        play.topics_to_filter.assign(args.begin() + i + 1, args.end());
        break;
      } else
        throw std::invalid_argument("unknown bag playback option " + args[i]);
    }
    auto player = std::make_shared<rosbag2_transport::Player>(storage, play);
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr progress;
    if (paced) {
      if (spoke_topic.empty())
        throw std::invalid_argument("pacing needs --legacy or --canonical");
      auto window = std::make_shared<PlaybackWindow>();
      progress = player->create_subscription<std_msgs::msg::UInt64>(
          "navtech_radar/_playback_progress", 1,
          [window](const std_msgs::msg::UInt64 &msg) {
            window->confirm(msg.data);
          });
      player->add_on_play_message_pre_callback(
          [window, spoke_topic](const auto &msg) {
            if (msg->topic_name == spoke_topic)
              window->before_spoke();
          });
    }
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(player);
    if (!player->play())
      throw std::runtime_error("cannot start bag playback");
    while (rclcpp::ok() &&
           !player->wait_for_playback_to_finish(std::chrono::milliseconds(10)))
      exec.spin_some();
    player->stop();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "bag_player: " << e.what() << '\n';
    if (rclcpp::ok())
      rclcpp::shutdown();
    return 1;
  }
}

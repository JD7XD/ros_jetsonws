// sonar_bridge_node.cpp
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <thread>

#include "message_bridge/msg/sonar_echo.hpp"
#include "message_bridge/msg/sonar_packet.hpp"
#include "message_bridge/sonar_aggregator.hpp"
#include "message_bridge/sonar_client.hpp"
#include "message_bridge/sonar_packet.hpp"
#include "message_bridge/switch_command.hpp"

using namespace std::chrono_literals;
using message_bridge::AggregatedScan;
class SonarBridgeNode : public rclcpp::Node {
 public:
  SonarBridgeNode()
      : Node("sonar_bridge"),
        client_(
            declare_parameter<std::string>("sonar_ip", "192.168.81.78"),
            static_cast<uint16_t>(declare_parameter<int>("sonar_port", 4040))) {
    // configurable parameters
    n_points_ = static_cast<uint8_t>(
        declare_parameter<int>("data_points", 8));  // 8 or 16
    packets_ = static_cast<uint8_t>(declare_parameter<int>("packets", 8));
    frequency_ = static_cast<uint8_t>(declare_parameter<int>("frequency", 86));
    absorption_ =
        static_cast<uint8_t>(declare_parameter<int>("absorption", 10));
    range_ = static_cast<uint8_t>(declare_parameter<int>("range", 5));
    start_gain_ =
        static_cast<uint8_t>(declare_parameter<int>("start_gain", 10));
    pulse_length10us_ =
        static_cast<uint8_t>(declare_parameter<int>("pulse_length10us", 12));
    packet_interval_ms_ = declare_parameter<int>("packet_interval_ms", 120);
    scan_timeout_ms_ = declare_parameter<int>("scan_timeout_ms", 2000);
    auto_start_ = declare_parameter<bool>("auto_start", true);
    start_delay_sec_ = declare_parameter<int>("start_delay_sec", 0);
    publish_packet_topic_ =
        declare_parameter<std::string>("publish_packet_topic", "sonar/packet");
    publish_echo_topic_ =
        declare_parameter<std::string>("publish_echo_topic", "sonar/echo");
    save_raw_ = declare_parameter<bool>("save_raw", true);
    save_dir_ = declare_parameter<std::string>("save_dir", "progressive");

    // publishers
    packet_pub_ = create_publisher<message_bridge::msg::SonarPacket>(
        publish_packet_topic_, 10);
    echo_pub_ = create_publisher<message_bridge::msg::SonarEcho>(
        publish_echo_topic_, 10);

    // control subscriber to enable/disable streaming
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "sonar/enable", 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
          set_enabled(msg->data);
        });

    enabled_.store(false);

    // ensure directory exists if saving enabled
    if (save_raw_) {
      try {
        namespace fs = std::filesystem;
        fs::create_directories(save_dir_);
        RCLCPP_INFO(get_logger(), "Raw packet saving enabled. Directory: %s",
                    save_dir_.c_str());
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Failed to create save_dir '%s' : %s",
                     save_dir_.c_str(), e.what());
        save_raw_ = false;  // disable to avoid runtime errors
      }
    }

    // if auto_start requested, schedule start
    if (auto_start_) {
      if (start_delay_sec_ <= 0) {
        start_streaming();
      } else {
        RCLCPP_INFO(get_logger(), "Auto-starting in %d seconds",
                    start_delay_sec_);
        // create a wrapper so we can capture the timer from inside the lambda
        // safely
        auto timer_holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();
        *timer_holder = this->create_wall_timer(
            std::chrono::seconds(start_delay_sec_), [this, timer_holder]() {
              start_streaming();
              if (timer_holder && *timer_holder &&
                  (*timer_holder)->is_ready()) {
                (*timer_holder)->cancel();
              }
            });
      }
    }
  }

  ~SonarBridgeNode() { stop_streaming(); }

  void set_enabled(bool en) {
    if (en)
      start_streaming();
    else
      stop_streaming();
  }

  void start_streaming() {
    bool expected = false;
    if (!enabled_.compare_exchange_strong(expected, true)) {
      RCLCPP_INFO(get_logger(), "Streaming already active");
      return;
    }

    // start background thread to manage TCP and scan loop
    worker_thread_ = std::thread(&SonarBridgeNode::worker_loop, this);
  }

  void stop_streaming() {
    bool expected = true;
    if (!enabled_.compare_exchange_strong(expected, false)) {
      return;
    }
    // join the worker thread
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

 private:
  void worker_loop() {
    RCLCPP_INFO(get_logger(), "Worker thread: connecting to sonar...");

    while (enabled_.load() && rclcpp::ok()) {
      if (!client_.connect_to_device(3000)) {
        RCLCPP_ERROR(get_logger(), "Failed to connect to sonar: %s",
                     client_.last_error().c_str());
        std::this_thread::sleep_for(1s);  // wait before retrying
        continue;                         // retry connection
      }
      RCLCPP_INFO(get_logger(), "Connected to sonar.");

      // high-level scan loop: for each scan, request packets 0..packets_-1 and
      // wait/collect replies
      bool need_reconnect = false;
      while (enabled_.load() && rclcpp::ok()) {
        AggregatedScan agg;
        agg.data_points = n_points_;
        agg.frequency = frequency_;
        agg.range = range_;

        // send sequence
        std::map<uint8_t, std::vector<uint8_t>> full_packet_buffers;
        for (uint8_t pkt = 0; pkt < packets_; ++pkt) {
          if (!enabled_.load()) break;

          // build and send command
          message_bridge::SwitchCommand cmd;
          cmd.head_id = 0x10;
          cmd.range = range_;
          cmd.set_nadir_offset_deg(0.0f);  // default
          cmd.start_gain = start_gain_;
          cmd.absorption = absorption_;
          cmd.agc_threshold = 120;
          cmd.packet_number = pkt;
          cmd.pulse_length10us = pulse_length10us_;
          cmd.data_points = n_points_;
          cmd.data_bits = 8;
          cmd.prh_command = 0x00;
          cmd.run_mode = 0x00;
          cmd.switch_delay_2ms = 0;
          cmd.frequency = frequency_;

          if (!client_.send_switch_command(cmd)) {
            RCLCPP_ERROR(get_logger(), "Failed to send switch command: %s",
                         client_.last_error().c_str());
            client_.disconnect();
            RCLCPP_INFO(get_logger(),
                        "Disconnected due to send failure, retrying...");
            std::this_thread::sleep_for(1s);
            need_reconnect = true;
            break;  // break inner loop to reconnect
          }

          // receive one packet
          std::vector<uint8_t> buf;
          if (!client_.receive_packet(buf, 2000)) {
            RCLCPP_WARN(get_logger(), "Timeout or receive error: %s",
                        client_.last_error().c_str());
            break;
          }
          // Save raw packet buffer for saving full scan later
          full_packet_buffers[pkt] = buf;
          // save_raw_packet_buffer(buf, scan_id, pkt);

          // parse it into SonarPacket struct
          try {
            message_bridge::SonarPacket parsed;
            parsed.parse_from_buffer(buf.data(), buf.size());

            // publish ROS message for this packet
            auto out = message_bridge::msg::SonarPacket();
            out.header.stamp = this->now();
            out.signature = parsed.signature;
            out.head_id = parsed.head_id;
            out.serial_status = parsed.serial_status;
            out.packet_number = parsed.packet_number;
            out.firmware_version = parsed.firmware_version;
            out.range = parsed.range;
            out.data_bytes = parsed.data_bytes;
            out.external_trigger_status = parsed.external_trigger_status;
            out.pitch_deg = parsed.pitch_deg;
            out.roll_deg = parsed.roll_deg;
            out.heading_deg = parsed.heading_deg;
            out.timer_ticks = parsed.timer_ticks;
            out.run_mode = parsed.run_mode;
            out.gain = parsed.gain;
            out.agc_range = parsed.agc_range;
            out.agc_max = parsed.agc_max;
            out.reserved = parsed.reserved;
            out.echo_data = parsed.echo_data;
            packet_pub_->publish(out);

            // add to aggregator
            agg.packets_by_no[parsed.packet_number] = parsed;
            if (agg.head_id == 0) agg.head_id = parsed.head_id;
            if (agg.range == 0) agg.range = parsed.range;

          } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "Packet parse error: %s", e.what());
          }

          // spacing between packet requests (some sonar heads need a pause)
          std::this_thread::sleep_for(
              std::chrono::milliseconds(packet_interval_ms_));
          if (need_reconnect) break;
        }  // for pkt

        if (need_reconnect) {
          break;  // break outer scan loop to reconnect
        }
        // after requesting all packets, wait a short time for late arrivals but
        // no longer than scan_timeout_ms_
        auto scan_start = std::chrono::steady_clock::now();
        while (!agg.is_complete(packets_)) {
          if (!enabled_.load()) break;
          if (std::chrono::steady_clock::now() - scan_start >
              std::chrono::milliseconds(scan_timeout_ms_))
            break;
          // attempt to receive any outstanding packets with a short timeout
          std::vector<uint8_t> buf;
          if (!client_.receive_packet(buf, 300)) break;
          try {
            message_bridge::SonarPacket parsed;
            parsed.parse_from_buffer(buf.data(), buf.size());
            // avoid duplicates
            agg.packets_by_no.emplace(parsed.packet_number, parsed);
          } catch (...) { /* ignore */
          }
        }

        // assemble and publish full echo if complete
        if (agg.is_complete(packets_)) {
          // Concatenate all full raw packet buffers in packet order
          std::vector<uint8_t> full_scan_bytes;
          for (uint8_t i = 0; i < packets_; ++i) {
            const auto& packet_buf = full_packet_buffers[i];
            full_scan_bytes.insert(full_scan_bytes.end(), packet_buf.begin(),
                                   packet_buf.end());
          }

          save_assembled_echo(full_scan_bytes, scan_id);
          auto assembled = agg.assembled_echo();
          message_bridge::msg::SonarEcho msg;
          msg.header.stamp = this->now();
          msg.head_id = agg.head_id;
          msg.range = agg.range;
          msg.data_points = agg.data_points;
          msg.frequency = agg.frequency;
          msg.total_bytes = static_cast<uint32_t>(assembled.size());
          msg.nadir_offset_deg = agg.nadir_offset_deg;
          msg.echo_data = assembled;
          echo_pub_->publish(msg);
          RCLCPP_INFO(get_logger(), "Published assembled scan %u (bytes=%zu)",
                      scan_id, assembled.size());
        } else {
          RCLCPP_WARN(get_logger(), "Incomplete scan %u: got %zu/%zu packets",
                      scan_id, agg.packets_by_no.size(),
                      static_cast<size_t>(packets_));
        }

        ++scan_id;

        // if still enabled, small wait before next scan
        if (enabled_.load()) std::this_thread::sleep_for(100ms);
      }  // while enabled

      // Connection lost or disabled, close and retry
      client_.disconnect();
      RCLCPP_INFO(get_logger(), "Connection lost or stopped, retrying...");
      std::this_thread::sleep_for(1s);
    }
    RCLCPP_INFO(get_logger(), "Worker thread exiting");
  }

  // helper: get current system time in milliseconds
  static uint64_t now_ms() {
    using namespace std::chrono;
    return (uint64_t)duration_cast<milliseconds>(
               system_clock::now().time_since_epoch())
        .count();
  }

  // Save raw packet buffer to disk (exact bytes as received)
  void save_raw_packet_buffer(const std::vector<uint8_t>& buf, uint32_t scan_id,
                              uint8_t pkt_no) {
    if (!save_raw_) return;
    try {
      namespace fs = std::filesystem;
      fs::create_directories(save_dir_);  // create if missing

      std::ostringstream ss;
      ss << save_dir_ << "/scan_" << scan_id << "_pkt_"
         << static_cast<int>(pkt_no) << "_" << now_ms() << ".bin";
      std::string fname = ss.str();

      std::ofstream out(fname, std::ios::binary);
      if (!out) {
        RCLCPP_WARN(get_logger(), "Failed to open file for writing: %s",
                    fname.c_str());
        return;
      }
      out.write(reinterpret_cast<const char*>(buf.data()),
                static_cast<std::streamsize>(buf.size()));
      out.close();
      RCLCPP_DEBUG(get_logger(), "Saved raw packet to %s (%zu bytes)",
                   fname.c_str(), buf.size());
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Exception while saving packet: %s", e.what());
    }
  }

  // Save assembled echo to disk if desired (optional)
  void save_assembled_echo(const std::vector<uint8_t>& assembled,
                           uint32_t scan_id) {
    if (!save_raw_) return;  // reuse same flag (or make a separate param)
    try {
      namespace fs = std::filesystem;
      fs::create_directories(save_dir_);

      std::ostringstream ss;
      ss << save_dir_ << "/scan_" << scan_id << "_assembled_" << now_ms()
         << ".bin";
      std::string fname = ss.str();

      std::ofstream out(fname, std::ios::binary);
      if (!out) {
        RCLCPP_WARN(get_logger(),
                    "Failed to open assembled file for writing: %s",
                    fname.c_str());
        return;
      }
      out.write(reinterpret_cast<const char*>(assembled.data()),
                static_cast<std::streamsize>(assembled.size()));
      out.close();
      RCLCPP_INFO(get_logger(), "Saved assembled scan to %s (%zu bytes)",
                  fname.c_str(), assembled.size());
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Exception while saving assembled scan: %s",
                  e.what());
    }
  }

  // parameters
  uint8_t n_points_{8};
  uint8_t packets_{8};
  uint8_t frequency_{86};
  uint8_t absorption_{10};
  uint8_t range_{20};
  uint8_t start_gain_{10};
  uint8_t pulse_length10us_{12};
  int packet_interval_ms_{120};
  int scan_timeout_ms_{2000};
  bool auto_start_{true};
  int start_delay_sec_{0};
  uint32_t scan_id = 0;

  // Save-to-disk parameters
  bool save_raw_{false};
  std::string save_dir_{"progressive"};

  std::string publish_packet_topic_;
  std::string publish_echo_topic_;

  // network client
  message_bridge::SonarClient client_;

  // ROS
  rclcpp::Publisher<message_bridge::msg::SonarPacket>::SharedPtr packet_pub_;
  rclcpp::Publisher<message_bridge::msg::SonarEcho>::SharedPtr echo_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;

  // worker thread control
  std::thread worker_thread_;
  std::atomic<bool> enabled_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SonarBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

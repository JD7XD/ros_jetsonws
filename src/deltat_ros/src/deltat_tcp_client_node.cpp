// src/deltat_ros/src/deltat_client_node.cpp
#include <chrono>
#include <cmath>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <vector>

#include "deltat_ros/deltat_83p.hpp"
#include "deltat_ros/deltat_ec.hpp"
#include "deltat_ros/msg/delta_t83_b.hpp"
#include "deltat_ros/msg/delta_t83_p.hpp"
#include "deltat_ros/net_tcp.hpp"
#include "deltat_ros/parser_83b.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "marine_acoustic_msgs/msg/projected_sonar_image.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class DeltaTClientNode : public rclcpp::Node {
 public:
  DeltaTClientNode() : rclcpp::Node("deltat_client") {
    // Params
    listen_ip_ = declare_parameter<std::string>("listen_ip",
                                                "192.168.81.110");  // local bind iface
    listen_port_ = declare_parameter<int>("listen_port", 4040);  // UDP port
    source_ip_ = declare_parameter<std::string>(
        "source_filter_ip", "192.168.81.111");  // only accept from this IP
    frame_id_ = declare_parameter<std::string>("frame_id", "sonar_frame");

    // Bring up UDP rx-only
    try {
      sock_.bind_any(listen_ip_, static_cast<uint16_t>(listen_port_));
      RCLCPP_INFO(get_logger(), "UDP listening on %s:%d (source filter: %s)",
                  listen_ip_.c_str(), listen_port_, source_ip_.c_str());
    } catch (const std::exception& e) {
      RCLCPP_FATAL(get_logger(), "UDP bind failed: %s", e.what());
      throw;
    }

    // Publishers
    pub83b_ = create_publisher<deltat_ros::msg::DeltaT83B>("sonar_83b", 10);
    proj_pub_ =
        create_publisher<marine_acoustic_msgs::msg::ProjectedSonarImage>(
            "sonar/projected_image", 10);
    pub_pointcloud_83b_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "sonar/pointcloud_83b", 10);

    // Timer: poll UDP
    rx_timer_ =
        create_wall_timer(10ms, std::bind(&DeltaTClientNode::poll_udp, this));

    last_rx_time_ = now();
  }

 private:
  void poll_udp() {
    std::vector<uint8_t> buf;
    std::string src_ip;
    uint16_t src_port = 0;

    const auto n = sock_.recv_from(buf, &src_ip, &src_port, 10);
    if (n <= 0) return;

    // Filter by source IP if provided
    if (!source_ip_.empty() && src_ip != source_ip_) {
      RCLCPP_DEBUG(get_logger(), "Ignoring packet from %s:%u (expecting %s)",
                   src_ip.c_str(), src_port, source_ip_.c_str());
      return;
    }

    last_rx_time_ = now();

    if (buf.size() >= 3 && buf[0] == '8' && buf[1] == '3' && buf[2] == 'B') {
      handle_83b(buf);
    }
  }

  void handle_83b(const std::vector<uint8_t>& buf) {
    try {
      auto p = deltat::Parser83B::parse(std::string_view(
          reinterpret_cast<const char*>(buf.data()), buf.size()));

      // Publish raw 83B
      deltat_ros::msg::DeltaT83B m;
      m.header.stamp = now();
      m.header.frame_id = frame_id_;
      m.num_beams = p.num_beams;
      m.num_bins = p.num_bins;
      m.sector_deg = p.sector_deg;
      m.start_angle_deg = p.start_angle_deg;
      m.angle_increment_deg = p.angle_increment_deg;
      m.frequency_khz = p.frequency_khz;
      m.sound_velocity_mps = p.sound_velocity_mps;
      m.range_resolution_m = p.dr_m;
      m.range_major_layout = p.range_major_layout;
      m.amplitudes = p.amplitudes;

      pub83b_->publish(m);

      // Derived publications
      publish_projected_from_83b(p);
      publish_cloud_from_83b(p);

    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "83B parse: %s",
                           e.what());
    }
  }

  void publish_projected_from_83b(const deltat::P83B& p) {
    using marine_acoustic_msgs::msg::ProjectedSonarImage;
    static constexpr float kPi = 3.14159265358979323846f;

    ProjectedSonarImage out{};
    out.header.stamp = now();
    out.header.frame_id = frame_id_;

    out.ping_info.frequency = p.frequency_khz * 1000.f;
    out.ping_info.sound_speed = p.sound_velocity_mps;

    out.ranges.resize(p.num_bins);
    for (uint16_t i = 0; i < p.num_bins; ++i) out.ranges[i] = float(i) * p.dr_m;

    out.beam_directions.resize(p.num_beams);
    for (uint16_t b = 0; b < p.num_beams; ++b) {
      const float bearing_deg =
          p.start_angle_deg + p.angle_increment_deg * float(b);
      const float rad = bearing_deg * kPi / 180.f;
      geometry_msgs::msg::Vector3 v;
      v.x = std::cos(rad);
      v.y = std::sin(rad);
      v.z = 0.0;
      out.beam_directions[b] = v;
    }

    out.image.is_bigendian = false;
    out.image.dtype = marine_acoustic_msgs::msg::SonarImageData::DTYPE_UINT8;
    out.image.beam_count = p.num_beams;
    out.image.data = p.amplitudes;

    proj_pub_->publish(std::move(out));
  }

  void publish_cloud_from_83b(const deltat::P83B& p) {
    using sensor_msgs::PointCloud2Iterator;
    using sensor_msgs::PointCloud2Modifier;
    using sensor_msgs::msg::PointCloud2;
    static constexpr float kPi = 3.14159265358979323846f;

    PointCloud2 cloud;
    cloud.header.stamp = now();
    cloud.header.frame_id = frame_id_;
    cloud.is_bigendian = false;
    cloud.is_dense = false;

    const uint32_t num_beams = p.num_beams;
    const uint32_t num_bins = p.num_bins;
    const size_t N = static_cast<size_t>(num_beams) * num_bins;

    if (p.amplitudes.size() < N) {
      RCLCPP_WARN(get_logger(),
                  "[83B->PC2] amplitudes.size()=%zu < expected=%zu (beams=%u "
                  "bins=%u), skipping",
                  p.amplitudes.size(), N, num_beams, num_bins);
      return;
    }

    PointCloud2Modifier mod(cloud);
    mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                             "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z",
                             1, sensor_msgs::msg::PointField::FLOAT32,
                             "intensity", 1,
                             sensor_msgs::msg::PointField::FLOAT32);
    mod.resize(N);

    PointCloud2Iterator<float> it_x(cloud, "x");
    PointCloud2Iterator<float> it_y(cloud, "y");
    PointCloud2Iterator<float> it_z(cloud, "z");
    PointCloud2Iterator<float> it_i(cloud, "intensity");

    const float dr = p.dr_m;

    for (uint32_t b = 0; b < num_beams; ++b) {
      const float bearing_deg =
          p.start_angle_deg + p.angle_increment_deg * static_cast<float>(b);
      const float rad = bearing_deg * kPi / 180.f;
      const float c = std::cos(rad);
      const float s = std::sin(rad);

      for (uint32_t r = 0; r < num_bins; ++r) {
        const size_t src_idx = static_cast<size_t>(r) * num_beams + b;
        const float R = r * dr;
        *it_x = R * c;
        ++it_x;
        *it_y = R * s;
        ++it_y;
        *it_z = 0.f;
        ++it_z;
        *it_i = static_cast<float>(p.amplitudes[src_idx]);
        ++it_i;
      }
    }

    pub_pointcloud_83b_->publish(cloud);
  }

  // members
  deltat::net::UdpSocket sock_;
  std::string listen_ip_, source_ip_, frame_id_;
  int listen_port_{4040};

  rclcpp::Publisher<deltat_ros::msg::DeltaT83B>::SharedPtr pub83b_;
  rclcpp::Publisher<marine_acoustic_msgs::msg::ProjectedSonarImage>::SharedPtr
      proj_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pub_pointcloud_83b_;
  rclcpp::TimerBase::SharedPtr rx_timer_;
  rclcpp::Time last_rx_time_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DeltaTClientNode>());
  rclcpp::shutdown();
  return 0;
}

// #include <chrono>
// #include <cmath>
// #include <sensor_msgs/msg/point_cloud2.hpp>
// #include <sensor_msgs/point_cloud2_iterator.hpp>
// #include <string>
// #include <vector>

// #include "deltat_ros/deltat_83p.hpp"
// #include "deltat_ros/deltat_ec.hpp"
// #include "deltat_ros/msg/delta_t83_b.hpp"
// #include "deltat_ros/msg/delta_t83_p.hpp"
// #include "deltat_ros/net_tcp.hpp"
// #include "deltat_ros/parser_83b.hpp"
// #include "geometry_msgs/msg/vector3.hpp"
// #include "marine_acoustic_msgs/msg/projected_sonar_image.hpp"
// #include "rclcpp/rclcpp.hpp"

// using namespace std::chrono_literals;

// class DeltaTClientNode : public rclcpp::Node {
//  public:
//   DeltaTClientNode() : rclcpp::Node("deltat_client") {
//     // Params
//     mode_ = declare_parameter<std::string>("mode", "83B");  // "83P" or "83B"
//     listen_ip_ = declare_parameter<std::string>(
//         "listen_ip", "0.0.0.0");  // local bind for TCP
//     listen_port_ = declare_parameter<int>("listen_port", 0);  // unused for
//     TCP
//     // Default remote set to spec-like network; override via params
//     remote_ip_ = declare_parameter<std::string>("remote_ip", "192.168.81.4");
//     remote_port_ = declare_parameter<int>("remote_port", 4040);
//     frame_id_ = declare_parameter<std::string>("frame_id", "sonar_frame");

//     // EC presets
//     sv_ = declare_parameter<double>("sound_velocity_mps", 1500.0);
//     std::string range_s = declare_parameter<std::string>("range_code",
//     "40m"); rc_ = str_to_range(range_s);

//     // Publishers
//     pub83p_ = create_publisher<deltat_ros::msg::DeltaT83P>("sonar_83p", 10);
//     pub83b_ = create_publisher<deltat_ros::msg::DeltaT83B>("sonar_83b", 10);
//     proj_pub_ =
//         create_publisher<marine_acoustic_msgs::msg::ProjectedSonarImage>(
//             "sonar/projected_image", 10);
//     pub_pointcloud_83p_ = create_publisher<sensor_msgs::msg::PointCloud2>(
//         "sonar/pointcloud_83p", 10);
//     pub_pointcloud_83b_ = create_publisher<sensor_msgs::msg::PointCloud2>(
//         "sonar/pointcloud_83b", 10);

//     // Timers: RX poll and periodic EC (only when connected)
//     rx_timer_ =
//         create_wall_timer(10ms, std::bind(&DeltaTClientNode::poll_tcp,
//         this));
//     ec_timer_ = create_wall_timer(
//         2000ms, std::bind(&DeltaTClientNode::maybe_send_ec, this));

//     // Reconnect timer: try every 1s until connected
//     reconnect_timer_ = create_wall_timer(
//         1000ms, std::bind(&DeltaTClientNode::ensure_connected, this));

//     // Initial attempt
//     ensure_connected();

//     last_rx_time_ = now();

//     RCLCPP_INFO(
//         get_logger(), "DeltaTClient TCP remote %s:%d mode=%s (local bind
//         %s)", remote_ip_.c_str(), remote_port_, mode_.c_str(),
//         listen_ip_.c_str());
//   }

//  private:
//   // --- helpers to read BE values from a raw buffer (for framing only) ---
//   static inline uint16_t be16(const uint8_t* p) {
//     return (uint16_t(p[0]) << 8) | p[1];
//   }
//   static inline uint32_t be24(const uint8_t* p) {
//     return (uint32_t(p[0]) << 16) | (uint32_t(p[1]) << 8) | p[2];
//   }

//   static deltat::ec::RangeCode str_to_range(const std::string& s) {
//     if (s == "5m") return deltat::ec::RangeCode::R5m;
//     if (s == "10m") return deltat::ec::RangeCode::R10m;
//     if (s == "20m") return deltat::ec::RangeCode::R20m;
//     if (s == "30m") return deltat::ec::RangeCode::R30m;
//     if (s == "40m") return deltat::ec::RangeCode::R40m;
//     if (s == "50m") return deltat::ec::RangeCode::R50m;
//     if (s == "60m") return deltat::ec::RangeCode::R60m;
//     if (s == "80m") return deltat::ec::RangeCode::R80m;
//     if (s == "100m") return deltat::ec::RangeCode::R100m;
//     if (s == "150m") return deltat::ec::RangeCode::R150m;
//     if (s == "200m") return deltat::ec::RangeCode::R200m;
//     if (s == "250m") return deltat::ec::RangeCode::R250m;
//     return deltat::ec::RangeCode::R300m;
//   }

//   void ensure_connected() {
//     if (connected_) return;
//     try {
//       sock_.connect_remote(remote_ip_, static_cast<uint16_t>(remote_port_),
//                            listen_ip_);
//       connected_ = true;
//       RCLCPP_INFO(get_logger(), "TCP connected to %s:%d", remote_ip_.c_str(),
//                   remote_port_);

//       // Send one EC immediately to request a ping
//       send_ec_preset(mode_, rc_, static_cast<float>(sv_));
//     } catch (const std::exception& e) {
//       connected_ = false;
//       RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
//                            "TCP connect failed to %s:%d: %s (will retry)",
//                            remote_ip_.c_str(), remote_port_, e.what());
//     }
//   }

//   void maybe_send_ec() {
//     if (!connected_) return;
//     send_ec_preset(mode_, rc_, static_cast<float>(sv_));
//   }

//   void send_ec_preset(const std::string& mode, deltat::ec::RangeCode rc,
//                       float sv) {
//     if (!connected_) return;

//     deltat::ec::EC ec;
//     if (mode == "83P") {
//       ec = deltat::ec::EC::preset_83P(rc, sv, deltat::ec::SectorSize::DEG120,
//                                       deltat::ec::NumBeamsSel::B120,
//                                       deltat::ec::ProfileFilter::MaximumReturn);
//     } else {
//       ec = deltat::ec::EC::preset_83B(rc, sv);
//     }
//     const auto& pkt = ec.build();
//     try {
//       sock_.send_all(pkt.data(), pkt.size());
//     } catch (const std::exception& e) {
//       RCLCPP_WARN(get_logger(), "EC send failed: %s", e.what());
//       // On persistent send errors, force reconnect
//       sock_.close();
//       connected_ = false;
//     }
//   }

//   // TCP polling + stream framing for 83P/83B
//   void poll_tcp() {
//     if (!connected_) return;

//     std::vector<uint8_t> tmp;
//     const auto n = sock_.recv_some(tmp, 10);
//     if (n < 0) {
//       RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
//                             "TCP peer closed or error; reconnecting");
//       sock_.close();
//       connected_ = false;
//       return;
//     }
//     if (n == 0) return;  // timeout, nothing to do

//     // Append into stream buffer
//     rx_buf_.insert(rx_buf_.end(), tmp.begin(), tmp.end());
//     last_rx_time_ = now();

//     // Extract frames from rx_buf_
//     extract_and_dispatch_frames();
//   }

//   // Try to find next "83P"/"83B" in the stream buffer
//   size_t find_next_magic() const {
//     const size_t N = rx_buf_.size();
//     if (N < 3) return N;
//     for (size_t i = 0; i + 2 < N; ++i) {
//       if (rx_buf_[i] == '8' && rx_buf_[i + 1] == '3' &&
//           (rx_buf_[i + 2] == 'P' || rx_buf_[i + 2] == 'B')) {
//         return i;
//       }
//     }
//     return N;
//   }

//   // Determine full frame length from header in rx_buf_[pos..]
//   size_t frame_length_at(size_t pos) const {
//     const size_t N = rx_buf_.size();
//     if (pos + 256 > N) return 0;  // need full 256-byte header

//     const uint8_t* h = rx_buf_.data() + pos;
//     if (h[0] != '8' || h[1] != '3' || (h[2] != 'P' && h[2] != 'B')) return 0;

//     if (h[2] == 'P') {
//       const uint16_t total_N = be16(&h[4]);
//       const uint16_t num_beams = be16(&h[70]);
//       const bool intens = (h[117] == 1);
//       const uint32_t expected =
//           256u + (intens ? 4u : 2u) * static_cast<uint32_t>(num_beams);
//       uint32_t len = total_N;
//       if (len < 256 || len > 65535) len = expected;
//       return static_cast<size_t>(len);
//     } else {
//       const uint32_t total_N = be24(&h[4]);
//       const uint16_t num_beams = be16(&h[70]);
//       const uint16_t num_bins = be16(&h[72]);
//       const uint32_t expected =
//           256u + static_cast<uint32_t>(num_beams) * num_bins;
//       uint32_t len = total_N;
//       if (len < 256 || len > 50'000'000) len = expected;
//       return static_cast<size_t>(len);
//     }
//   }

//   void extract_and_dispatch_frames() {
//     while (true) {
//       size_t pos = find_next_magic();
//       if (pos == rx_buf_.size()) {
//         if (rx_buf_.size() > 2) {
//           rx_buf_.erase(rx_buf_.begin(), rx_buf_.end() - 2);
//         }
//         return;
//       }

//       if (pos > 0) {
//         RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
//                              "Dropped %zu stray bytes before magic", pos);
//         rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + pos);
//       }

//       const size_t need_len = frame_length_at(0);
//       if (need_len == 0) {
//         return;  // need more header bytes
//       }

//       if (rx_buf_.size() < need_len) {
//         return;  // incomplete frame
//       }

//       std::vector<uint8_t> frame(rx_buf_.begin(), rx_buf_.begin() +
//       need_len); rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + need_len);

//       if (frame.size() >= 3 && frame[0] == '8' && frame[1] == '3' &&
//           frame[2] == 'P') {
//         handle_83p(frame);
//       } else if (frame.size() >= 3 && frame[0] == '8' && frame[1] == '3' &&
//                  frame[2] == 'B') {
//         handle_83b(frame);
//       } else {
//         RCLCPP_WARN(get_logger(), "Unknown frame type skipped");
//       }
//     }
//   }

//   void handle_83p(const std::vector<uint8_t>& buf) {
//     RCLCPP_INFO(get_logger(), "Parsing 83P packet");
//     try {
//       auto p = deltat::Parser83P::parse(std::string_view(
//           reinterpret_cast<const char*>(buf.data()), buf.size()));

//       deltat_ros::msg::DeltaT83P msg;
//       msg.header.stamp = now();
//       msg.header.frame_id = frame_id_;
//       msg.num_beams = p.num_beams;
//       msg.sector_deg = p.sector_deg;
//       msg.start_angle_deg = p.start_angle_deg;
//       msg.angle_increment_deg = p.angle_increment_deg;
//       msg.acoustic_range_m = p.acoustic_range_m;
//       msg.frequency_khz = p.frequency_khz;
//       msg.sound_velocity_mps = p.sound_velocity_mps;
//       msg.range_resolution_mm = static_cast<uint16_t>(p.range_resolution_mm);
//       msg.sample_rate_mode = p.sample_rate_mode;
//       msg.intensities_included = p.intensities_included;
//       msg.range_samples.assign(p.range_samples.begin(),
//       p.range_samples.end()); if (p.intensities_included) {
//         msg.intensities.assign(p.intensities.begin(), p.intensities.end());
//       } else {
//         msg.intensities.clear();
//       }

//       pub83p_->publish(std::move(msg));
//       publish_pointcloud_from_83p(p);

//     } catch (const std::exception& e) {
//       RCLCPP_ERROR(get_logger(), "[handle_83p] 83P parse failed: %s",
//       e.what()); RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "83P
//       parse: %s",
//                            e.what());
//     }
//   }

//   void handle_83b(const std::vector<uint8_t>& buf) {
//     RCLCPP_INFO(get_logger(), "Parsing 83B packet");
//     try {
//       auto p = deltat::Parser83B::parse(std::string_view(
//           reinterpret_cast<const char*>(buf.data()), buf.size()));

//       deltat_ros::msg::DeltaT83B m;
//       m.header.stamp = now();
//       m.header.frame_id = frame_id_;
//       m.num_beams = p.num_beams;
//       m.num_bins = p.num_bins;
//       m.sector_deg = p.sector_deg;
//       m.start_angle_deg = p.start_angle_deg;
//       m.angle_increment_deg = p.angle_increment_deg;
//       m.frequency_khz = p.frequency_khz;
//       m.sound_velocity_mps = p.sound_velocity_mps;
//       m.range_resolution_m = p.dr_m;
//       m.range_major_layout = p.range_major_layout;
//       m.amplitudes = p.amplitudes;

//       pub83b_->publish(m);
//       publish_projected_from_83b(p);
//       publish_cloud_from_83b(p);

//     } catch (const std::exception& e) {
//       RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "83B parse: %s",
//                            e.what());
//     }
//   }

//   void publish_projected_from_83b(const deltat::P83B& p) {
//     using marine_acoustic_msgs::msg::ProjectedSonarImage;
//     static constexpr float kPi = 3.14159265358979323846f;

//     ProjectedSonarImage out{};
//     out.header.stamp = now();
//     out.header.frame_id = frame_id_;

//     out.ping_info.frequency = p.frequency_khz * 1000.f;
//     out.ping_info.sound_speed = p.sound_velocity_mps;

//     out.ranges.resize(p.num_bins);
//     for (uint16_t i = 0; i < p.num_bins; ++i) out.ranges[i] = float(i) *
//     p.dr_m;

//     out.beam_directions.resize(p.num_beams);
//     for (uint16_t b = 0; b < p.num_beams; ++b) {
//       const float bearing_deg =
//           p.start_angle_deg + p.angle_increment_deg * float(b);
//       const float rad = bearing_deg * kPi / 180.f;
//       geometry_msgs::msg::Vector3 v;
//       v.x = std::cos(rad);
//       v.y = std::sin(rad);
//       v.z = 0.0;
//       out.beam_directions[b] = v;
//     }

//     out.image.is_bigendian = false;
//     out.image.dtype = marine_acoustic_msgs::msg::SonarImageData::DTYPE_UINT8;
//     out.image.beam_count = p.num_beams;
//     out.image.data = p.amplitudes;

//     proj_pub_->publish(std::move(out));
//   }

//   void publish_pointcloud_from_83p(const deltat::P83P& p) {
//     using sensor_msgs::PointCloud2Iterator;
//     using sensor_msgs::PointCloud2Modifier;
//     using sensor_msgs::msg::PointCloud2;
//     static constexpr float kPi = 3.14159265358979323846f;

//     PointCloud2 cloud;
//     cloud.header.stamp = now();
//     cloud.header.frame_id = frame_id_;
//     cloud.height = 1;
//     cloud.width = p.num_beams;
//     cloud.is_dense = false;

//     PointCloud2Modifier modifier(cloud);
//     modifier.setPointCloud2Fields(
//         4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
//         sensor_msgs::msg::PointField::FLOAT32, "z", 1,
//         sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
//         sensor_msgs::msg::PointField::FLOAT32);
//     modifier.resize(p.num_beams);

//     PointCloud2Iterator<float> iter_x(cloud, "x");
//     PointCloud2Iterator<float> iter_y(cloud, "y");
//     PointCloud2Iterator<float> iter_z(cloud, "z");
//     PointCloud2Iterator<float> iter_intensity(cloud, "intensity");

//     const float dr =
//         (p.range_resolution_mm / 1000.0f) * (p.sound_velocity_mps / 1500.0f);

//     for (size_t b = 0; b < p.num_beams;
//          ++b, ++iter_x, ++iter_y, ++iter_z, ++iter_intensity) {
//       float r_m = p.range_samples[b] * dr;
//       float bearing_deg = p.start_angle_deg + b * p.angle_increment_deg;
//       float rad = bearing_deg * kPi / 180.0f;

//       *iter_x = r_m * std::cos(rad);
//       *iter_y = r_m * std::sin(rad);
//       *iter_z = 0.0f;

//       if (p.intensities_included && b < p.intensities.size()) {
//         *iter_intensity = static_cast<float>(p.intensities[b]);
//       } else {
//         *iter_intensity = 0.0f;
//       }
//     }

//     cloud.point_step = sizeof(float) * 4;
//     cloud.row_step = cloud.point_step * cloud.width;

//     pub_pointcloud_83p_->publish(cloud);
//   }

//   void publish_cloud_from_83b(const deltat::P83B& p) {
//     using sensor_msgs::PointCloud2Iterator;
//     using sensor_msgs::PointCloud2Modifier;
//     using sensor_msgs::msg::PointCloud2;
//     static constexpr float kPi = 3.14159265358979323846f;

//     PointCloud2 cloud;
//     cloud.header.stamp = now();
//     cloud.header.frame_id = frame_id_;
//     cloud.is_bigendian = false;
//     cloud.is_dense = false;

//     const uint32_t num_beams = p.num_beams;
//     const uint32_t num_bins = p.num_bins;
//     const size_t N = static_cast<size_t>(num_beams) * num_bins;

//     if (p.amplitudes.size() < N) {
//       RCLCPP_WARN(get_logger(),
//                   "[83B->PC2] amplitudes.size()=%zu < expected=%zu (beams=%u
//                   " "bins=%u), skipping", p.amplitudes.size(), N, num_beams,
//                   num_bins);
//       return;
//     }

//     PointCloud2Modifier mod(cloud);
//     mod.setPointCloud2Fields(4, "x", 1,
//     sensor_msgs::msg::PointField::FLOAT32,
//                              "y", 1, sensor_msgs::msg::PointField::FLOAT32,
//                              "z", 1, sensor_msgs::msg::PointField::FLOAT32,
//                              "intensity", 1,
//                              sensor_msgs::msg::PointField::FLOAT32);
//     mod.resize(N);

//     PointCloud2Iterator<float> it_x(cloud, "x");
//     PointCloud2Iterator<float> it_y(cloud, "y");
//     PointCloud2Iterator<float> it_z(cloud, "z");
//     PointCloud2Iterator<float> it_i(cloud, "intensity");

//     const bool range_major = p.range_major_layout;
//     const float dr = p.dr_m;

//     for (uint32_t b = 0; b < num_beams; ++b) {
//       const float bearing_deg =
//           p.start_angle_deg + p.angle_increment_deg * static_cast<float>(b);
//       const float rad = bearing_deg * kPi / 180.f;
//       const float c = std::cos(rad);
//       const float s = std::sin(rad);

//       for (uint32_t r = 0; r < num_bins; ++r) {
//         const size_t src_idx = range_major
//                                    ? static_cast<size_t>(r) * num_beams + b
//                                    : static_cast<size_t>(b) * num_bins + r;

//         const float R = r * dr;
//         *it_x = R * c;
//         ++it_x;
//         *it_y = R * s;
//         ++it_y;
//         *it_z = 0.f;
//         ++it_z;
//         *it_i = static_cast<float>(p.amplitudes[src_idx]);
//         ++it_i;
//       }
//     }

//     pub_pointcloud_83b_->publish(cloud);
//   }

//   // members
//   deltat::net::TcpClient sock_;
//   bool connected_{false};
//   std::vector<uint8_t> rx_buf_;

//   std::string mode_, listen_ip_, remote_ip_, frame_id_;
//   int listen_port_{0}, remote_port_{4040};

//   double sv_{1500.0};
//   deltat::ec::RangeCode rc_{deltat::ec::RangeCode::R40m};

//   rclcpp::Publisher<deltat_ros::msg::DeltaT83P>::SharedPtr pub83p_;
//   rclcpp::Publisher<deltat_ros::msg::DeltaT83B>::SharedPtr pub83b_;
//   rclcpp::Publisher<marine_acoustic_msgs::msg::ProjectedSonarImage>::SharedPtr
//       proj_pub_;
//   rclcpp::TimerBase::SharedPtr rx_timer_, ec_timer_, reconnect_timer_;
//   rclcpp::Time last_rx_time_;

//   rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
//       pub_pointcloud_83p_;
//   rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
//       pub_pointcloud_83b_;
// };

// int main(int argc, char** argv) {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<DeltaTClientNode>());
//   rclcpp::shutdown();
//   return 0;
// }

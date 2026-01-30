#include <chrono>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <vector>

#include "deltat_ros/deltat_83p.hpp"
#include "deltat_ros/deltat_ec.hpp"
#include "deltat_ros/msg/delta_t83_b.hpp"
#include "deltat_ros/msg/delta_t83_p.hpp"
#include "deltat_ros/net_udp.hpp"
#include "deltat_ros/parser_83b.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "marine_acoustic_msgs/msg/projected_sonar_image.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class DeltaTClientNode : public rclcpp::Node {
 public:
  DeltaTClientNode() : rclcpp::Node("deltat_client") {
    // Params
    mode_ = declare_parameter<std::string>("mode", "83B");  // "83P" or "83B"
    listen_ip_ = declare_parameter<std::string>("listen_ip", "0.0.0.0");
    listen_port_ = declare_parameter<int>("listen_port", 4040);
    remote_ip_ = declare_parameter<std::string>(
        "remote_ip", "192.168.81.4");  // DeltaT.exe output target
    remote_port_ = declare_parameter<int>("remote_port",
                                          4040);  // same as DeltaT output port
    frame_id_ = declare_parameter<std::string>("frame_id", "sonar_frame");
    simulation_ = declare_parameter<bool>("simulation", false);

    // add bag file mode and file path getting from param
    bag_file_mode_ = declare_parameter<bool>("bag_file_mode", false);
    bag_file_path_ = declare_parameter<std::string>("bag_file_path", "/home/mglocadmin/MicroG_ECA9/niot_ws/processedTVG.83b");

    // EC presets
    double sv = declare_parameter<double>("sound_velocity_mps", 1500.0);
    std::string range_s =
        declare_parameter<std::string>("range_code", "40m");  // "40m","60m",...
    deltat::ec::RangeCode rc = str_to_range(range_s);

    // Publishers
    pub83p_ = create_publisher<deltat_ros::msg::DeltaT83P>("sonar_83p", 10);
    pub83b_ = create_publisher<deltat_ros::msg::DeltaT83B>("sonar_83b", 10);
    proj_pub_ =
        create_publisher<marine_acoustic_msgs::msg::ProjectedSonarImage>(
            "sonar/projected_image", 10);
    pub_pointcloud_83p_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "sonar/pointcloud_83p", 10);
    pub_pointcloud_83b_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "sonar/pointcloud_83b", 10);

    // Simulation
    if (!simulation_) {
      // Bring up UDP
      sock_.bind_any("0.0.0.0", static_cast<uint16_t>(listen_port_));
      sock_.set_remote(remote_ip_, static_cast<uint16_t>(remote_port_));

      // Send EC once at startup
      send_ec_preset(mode_, rc, static_cast<float>(sv));

      // Timers
      rx_timer_ =
          create_wall_timer(10ms, std::bind(&DeltaTClientNode::poll_udp, this));
      // Optional keep-alive EC every 2s
      ec_timer_ = create_wall_timer(
          2000ms, [this, rc, sv]() { send_ec_preset(mode_, rc, float(sv)); });

      RCLCPP_INFO(get_logger(),
                  "DeltaTClient listening %s:%d, remote %s:%d mode=%s",
                  listen_ip_.c_str(), listen_port_, remote_ip_.c_str(),
                  remote_port_, mode_.c_str());
    } else {
      sub83b_sim_ = create_subscription<deltat_ros::msg::DeltaT83B>(
          "sonar_83b", 10,
          [this](const deltat_ros::msg::DeltaT83B::SharedPtr msg) {
            RCLCPP_INFO(get_logger(),
                        "Simulation mode: received DeltaT83B message");
            // Convert to deltat::P83B structure so we can reuse
            // publish_projected_from_83b()
            deltat::P83B p;
            p.num_beams = msg->num_beams;
            p.num_bins = msg->num_bins;
            p.sector_deg = msg->sector_deg;
            p.start_angle_deg = msg->start_angle_deg;
            p.angle_increment_deg = msg->angle_increment_deg;
            p.frequency_khz = msg->frequency_khz;
            p.sound_velocity_mps = msg->sound_velocity_mps;
            p.dr_m = msg->range_resolution_m;
            p.range_major_layout = msg->range_major_layout;
            p.amplitudes = msg->amplitudes;

            publish_projected_from_83b(p);
          });
      RCLCPP_INFO(get_logger(),
                  "Simulation mode enabled: subscribing to sonar_83b");
    }
  }

 private:
  static deltat::ec::RangeCode str_to_range(const std::string& s) {
    if (s == "5m") return deltat::ec::RangeCode::R5m;
    if (s == "10m") return deltat::ec::RangeCode::R10m;
    if (s == "20m") return deltat::ec::RangeCode::R20m;
    if (s == "30m") return deltat::ec::RangeCode::R30m;
    if (s == "40m") return deltat::ec::RangeCode::R40m;
    if (s == "50m") return deltat::ec::RangeCode::R50m;
    if (s == "60m") return deltat::ec::RangeCode::R60m;
    if (s == "80m") return deltat::ec::RangeCode::R80m;
    if (s == "100m") return deltat::ec::RangeCode::R100m;
    if (s == "150m") return deltat::ec::RangeCode::R150m;
    if (s == "200m") return deltat::ec::RangeCode::R200m;
    if (s == "250m") return deltat::ec::RangeCode::R250m;
    return deltat::ec::RangeCode::R300m;
  }

  void send_ec_preset(const std::string& mode, deltat::ec::RangeCode rc,
                      float sv) {
    if (bag_file_mode_) {
      const std::string filename = bag_file_path_;
      std::ifstream file(filename, std::ios::binary);
      if (!file) {
        std::cerr << "Failed to open bag file: " << filename << "\n";
        return;
      }

      deltat83b::PingData ping;
      int pingCount = 0;

      while (deltat83b::readNextPing(file, ping)) {
        ++pingCount;
        std::cout << "Ping #" << pingCount << " size=" << ping.buf.size()
                  << " bytes\n";
        handle_83b(ping.buf);  // your processing here

        std::cout << "[INFO] Total valid pings read: " << pingCount << "\n";
      }
    }

    deltat::ec::EC ec;
    if (mode == "83P") {
      ec = deltat::ec::EC::preset_83P(rc, sv, deltat::ec::SectorSize::DEG120,
                                      deltat::ec::NumBeamsSel::B120,
                                      deltat::ec::ProfileFilter::MaximumReturn);
    } else {
      ec = deltat::ec::EC::preset_83B(rc, sv);
    }
    const auto& pkt = ec.build();
    try {
      sock_.send(pkt.data(), pkt.size());
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "EC send failed: %s", e.what());
    }
  }

  void poll_udp() {
    RCLCPP_INFO(get_logger(), "Polling UDP socket %s:%d", listen_ip_.c_str(),
                listen_port_);
    std::vector<uint8_t> buf;
    const auto n = sock_.recv(buf, 100);
    // in poll_udp
    if (n <= 0) return;
    //  {
    //   if ((now() - last_rx_time_).seconds() > 5.0) {
    //     RCLCPP_WARN(get_logger(),
    //                 "No UDP packets received for 5s (check cable/device)");
    //   }
    //   return;
    // }
    last_rx_time_ = now();
    RCLCPP_DEBUG(get_logger(), "Received UDP packet of %zu bytes", buf.size());

    if (buf.size() < 3) return;
    if (buf[0] == '8' && buf[1] == '3' && buf[2] == 'P') {
      handle_83p(buf);
      std::cout << "Ping read, size: " << buf.size();
    }
    //             << " bytes\n";
    else if (buf[0] == '8' && buf[1] == '3' && buf[2] == 'B')
      handle_83b(buf);
  }

  void handle_83p(const std::vector<uint8_t>& buf) {
    RCLCPP_INFO(get_logger(), "Parsing 83P packet");
    try {
      auto p = deltat::Parser83P::parse(std::string_view(
          reinterpret_cast<const char*>(buf.data()), buf.size()));

      deltat_ros::msg::DeltaT83P msg;
      msg.header.stamp = now();
      msg.header.frame_id = frame_id_;
      msg.num_beams = p.num_beams;
      msg.sector_deg = p.sector_deg;
      msg.start_angle_deg = p.start_angle_deg;
      msg.angle_increment_deg = p.angle_increment_deg;
      msg.acoustic_range_m = p.acoustic_range_m;
      msg.frequency_khz = p.frequency_khz;
      msg.sound_velocity_mps = p.sound_velocity_mps;
      msg.range_resolution_mm = static_cast<uint16_t>(p.range_resolution_mm);
      msg.sample_rate_mode = p.sample_rate_mode;
      msg.intensities_included = p.intensities_included;
      msg.range_samples.assign(p.range_samples.begin(), p.range_samples.end());
      if (p.intensities_included) {
        msg.intensities.assign(p.intensities.begin(), p.intensities.end());
      } else {
        msg.intensities.clear();  // make sure the field exists but is empty
      }
      RCLCPP_INFO(get_logger(),
                  "num_beams=%u, intensities_included=%d, intensities.size=%zu",
                  p.num_beams, p.intensities_included, p.intensities.size());

      pub83p_->publish(std::move(msg));
      publish_pointcloud_from_83p(p);

    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "[handle_83p] 83P parse failed: %s", e.what());
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "83P parse: %s",
                           e.what());
    }
  }

  void handle_83b(const std::vector<uint8_t>& buf) {
    RCLCPP_INFO(get_logger(), "Parsing 83B packet");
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
      RCLCPP_INFO(get_logger(),
                  "Published 83B msg (beams=%u, bins=%u start_angle_deg=%.2f, "
                  "angle_increment_deg=%.2f)",
                  p.num_beams, p.num_bins, p.start_angle_deg,
                  p.angle_increment_deg);

      pub83b_->publish(m);

      // Also publish ProjectedSonarImage immediately (range-major → trivial)
      publish_projected_from_83b(p);
      publish_cloud_from_83b(p);
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "83B parse: %s",
                           e.what());
    }
  }

  void publish_projected_from_83b(const deltat::P83B& p) {
    using marine_acoustic_msgs::msg::ProjectedSonarImage;
    ProjectedSonarImage out{};
    out.header.stamp = now();
    out.header.frame_id = frame_id_;

    // Ping info
    out.ping_info.frequency = p.frequency_khz * 1000.f;
    out.ping_info.sound_speed = p.sound_velocity_mps;
    out.ping_info.tx_beamwidths.clear();
    out.ping_info.rx_beamwidths.clear();

    // Ranges
    out.ranges.resize(p.num_bins);
    for (uint16_t i = 0; i < p.num_bins; ++i) out.ranges[i] = float(i) * p.dr_m;

    // Beam directions
    out.beam_directions.resize(p.num_beams);
    for (uint16_t b = 0; b < p.num_beams; ++b) {
      const float bearing_deg =
          p.start_angle_deg + p.angle_increment_deg * float(b);
      const float rad = bearing_deg * float(M_PI) / 180.f;
      geometry_msgs::msg::Vector3 v;
      v.x = std::cos(rad);
      v.y = std::sin(rad);
      v.z = 0.0;
      out.beam_directions[b] = v;
    }

    // Fill image payload — we’ll publish UINT8, range-major → adapter can
    // handle
    out.image.is_bigendian = false;
    out.image.dtype = marine_acoustic_msgs::msg::SonarImageData::DTYPE_UINT8;
    out.image.beam_count = p.num_beams;
    out.image.data =
        p.amplitudes;  // already range-major: index = r*num_beams + b

    proj_pub_->publish(std::move(out));
    RCLCPP_INFO(get_logger(), "Published 83B msg (beams=%u, bins=%u)",
                p.num_beams, p.num_bins);
  }

  void publish_pointcloud_from_83p(const deltat::P83P& p) {
    using sensor_msgs::PointCloud2Iterator;
    using sensor_msgs::PointCloud2Modifier;
    using sensor_msgs::msg::PointCloud2;

    PointCloud2 cloud;
    cloud.header.stamp = now();
    cloud.header.frame_id = frame_id_;
    cloud.height = 1;           // single row
    cloud.width = p.num_beams;  // one point per beam
    cloud.is_dense = false;

    // --- Explicitly define fields: x, y, z, intensity ---
    PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
        4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
        sensor_msgs::msg::PointField::FLOAT32, "z", 1,
        sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
        sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(p.num_beams);

    PointCloud2Iterator<float> iter_x(cloud, "x");
    PointCloud2Iterator<float> iter_y(cloud, "y");
    PointCloud2Iterator<float> iter_z(cloud, "z");
    PointCloud2Iterator<float> iter_intensity(cloud, "intensity");

    // Range resolution factor (meters per bin)
    const float dr =
        (p.range_resolution_mm / 1000.0f) * (p.sound_velocity_mps / 1500.0f);

    for (size_t b = 0; b < p.num_beams;
         ++b, ++iter_x, ++iter_y, ++iter_z, ++iter_intensity) {
      // Range in meters
      float r_m = p.range_samples[b] * dr;

      // Bearing angle for this beam
      float bearing_deg = p.start_angle_deg + b * p.angle_increment_deg;
      float rad = bearing_deg * static_cast<float>(M_PI) / 180.0f;

      // Cartesian conversion (2D sonar plane)
      *iter_x = r_m * cos(rad);
      *iter_y = r_m * sin(rad);
      *iter_z = 0.0f;

      // Intensity: real if available, else zero
      if (p.intensities_included && b < p.intensities.size()) {
        *iter_intensity = static_cast<float>(p.intensities[b]);
      } else {
        *iter_intensity = 0.0f;
      }
    }

    // --- Debug: list fields before publishing ---
    for (const auto& f : cloud.fields) {
      RCLCPP_INFO(get_logger(), "Field: %s (offset=%d, datatype=%d, count=%d)",
                  f.name.c_str(), f.offset, f.datatype, f.count);
    }

    // Make sure step sizes are consistent
    cloud.point_step = sizeof(float) * 4;  // x,y,z,intensity
    cloud.row_step = cloud.point_step * cloud.width;

    pub_pointcloud_83p_->publish(cloud);
  }

  // Function: 83B -> PointCloud2
  void publish_cloud_from_83b(const deltat::P83B& p) {
    using sensor_msgs::PointCloud2Iterator;
    using sensor_msgs::PointCloud2Modifier;
    using sensor_msgs::msg::PointCloud2;

    PointCloud2 cloud;
    cloud.header.stamp = now();
    cloud.header.frame_id = frame_id_;
    cloud.is_bigendian = false;
    cloud.is_dense = false;

    const uint32_t num_beams = p.num_beams;
    const uint32_t num_bins = p.num_bins;
    const size_t N = static_cast<size_t>(num_beams) * num_bins;

    // Safety: ensure input buffer matches expected size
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
    mod.resize(N);  // height=1, width=N

    PointCloud2Iterator<float> it_x(cloud, "x");
    PointCloud2Iterator<float> it_y(cloud, "y");
    PointCloud2Iterator<float> it_z(cloud, "z");
    PointCloud2Iterator<float> it_i(cloud, "intensity");

    const bool range_major = p.range_major_layout;  // true => [range][beam]
    const float dr = p.dr_m;

    for (uint32_t b = 0; b < num_beams; ++b) {
      const float bearing_deg =
          p.start_angle_deg + p.angle_increment_deg * static_cast<float>(b);
      const float rad = bearing_deg * static_cast<float>(M_PI) / 180.f;
      const float c = std::cos(rad);
      const float s = std::sin(rad);

      for (uint32_t r = 0; r < num_bins; ++r) {
        const size_t src_idx = range_major
                                   ? static_cast<size_t>(r) * num_beams + b
                                   : static_cast<size_t>(b) * num_bins + r;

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
  std::string mode_, listen_ip_, remote_ip_, frame_id_;
  int listen_port_{4040}, remote_port_{4040};

  rclcpp::Publisher<deltat_ros::msg::DeltaT83P>::SharedPtr pub83p_;
  rclcpp::Publisher<deltat_ros::msg::DeltaT83B>::SharedPtr pub83b_;
  rclcpp::Publisher<marine_acoustic_msgs::msg::ProjectedSonarImage>::SharedPtr
      proj_pub_;
  rclcpp::TimerBase::SharedPtr rx_timer_, ec_timer_;
  rclcpp::Time last_rx_time_{0, 0, get_clock()->get_clock_type()};

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pub_pointcloud_83p_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pub_pointcloud_83b_;

  // For simulation mode
  rclcpp::Subscription<deltat_ros::msg::DeltaT83B>::SharedPtr sub83b_sim_;
  bool simulation_{false};

  // For bag file mode
  bool bag_file_mode_{false};
  std::string bag_file_path_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DeltaTClientNode>());
  rclcpp::shutdown();
  return 0;
}

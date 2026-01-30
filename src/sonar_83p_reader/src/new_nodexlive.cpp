#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/point.hpp"

#include <QtWidgets/QApplication>
#include <QtWidgets/QWidget>
#include <QtWidgets/QVBoxLayout>
#include <QtWidgets/QLabel>
#include <QtWidgets/QTableWidget>
#include <QtWidgets/QHeaderView>

#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

#include <vector>
#include <numeric>
#include <cmath>
#include <map>
#include <string>
#include <algorithm>
#include <thread>

class SonarWindow : public QWidget {
public:
    QLabel *rangeLabel;
    QLabel *freqLabel;
    QTableWidget *table;

    SonarWindow() {
        auto *layout = new QVBoxLayout();
        rangeLabel = new QLabel("Acoustic range: --");
        freqLabel = new QLabel("Acoustic frequency: --");
        table = new QTableWidget();
        table->setColumnCount(3);
        table->setHorizontalHeaderLabels({"Object", "Bearing (deg)", "Range (m)"});
        table->horizontalHeader()->setStretchLastSection(true);

        layout->addWidget(rangeLabel);
        layout->addWidget(freqLabel);
        layout->addWidget(table);
        setLayout(layout);
        setWindowTitle("Sonar Info");
        resize(450, 330);
    }

    void updateInfo(int acoustic_range, int freq,
                    const std::vector<std::tuple<int,double,double>> &objects) {
        rangeLabel->setText(QString("Acoustic range: %1 m").arg(acoustic_range));
        freqLabel->setText(QString("Acoustic frequency: %1 kHz").arg(freq));

        table->setRowCount(static_cast<int>(objects.size()));
        for (size_t i = 0; i < objects.size(); i++) {
            int id; double bearing_deg; double range_m;
            std::tie(id, bearing_deg, range_m) = objects[i];
            table->setItem(static_cast<int>(i), 0, new QTableWidgetItem(QString("Target %1").arg(id)));
            table->setItem(static_cast<int>(i), 1, new QTableWidgetItem(QString::number(bearing_deg, 'f', 2)));
            table->setItem(static_cast<int>(i), 2, new QTableWidgetItem(QString::number(range_m, 'f', 2)));
        }
    }
};

struct TrackStats {
    double angle_sum{0.0};
    double range_sum{0.0};
    int hits{0};
    rclcpp::Time first_seen;
    rclcpp::Time last_seen;
};

class Sonar83PNode : public rclcpp::Node {
public:
    Sonar83PNode(SonarWindow *window, const std::string &ip, int port)
    : Node("sonar_83p_node"), sock_fd(-1), window_(window) {
        publisher_scan_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/e83output", 10);
        publisher_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/sonar_markers", 10);

        sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_fd < 0) {
            RCLCPP_FATAL(this->get_logger(), "Failed to create socket");
            rclcpp::shutdown();
            return;
        }
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        addr.sin_addr.s_addr = INADDR_ANY;
        if (bind(sock_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            RCLCPP_FATAL(this->get_logger(), "Failed to bind socket");
            rclcpp::shutdown();
            return;
        }
        (void)ip; // IP not needed for local UDP receive

        // Fast loop: read + publish LaserScan + accumulate stability
        timer_rx_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&Sonar83PNode::receive_and_publish, this)
        );

        // Slow loop: every 4s publish only Top-5 stable obstacles & update the Qt table
        timer_publish_ = this->create_wall_timer(
            std::chrono::seconds(3),
            std::bind(&Sonar83PNode::publish_stable_and_update_window, this)
        );
    }

    ~Sonar83PNode() override {
        if (sock_fd >= 0) close(sock_fd);
    }

private:
    // Key for stability bins (angle ~2° bins, range ~0.5m bins)
    static std::string make_key(double angle_rad, double range_m) {
        double angle_deg = angle_rad * 180.0 / M_PI;
        int angle_bin = static_cast<int>(std::round(angle_deg / 2.0));
        int range_bin = static_cast<int>(std::round(range_m / 0.5));
        return std::to_string(angle_bin) + "_" + std::to_string(range_bin);
    }

    void receive_and_publish() {
        char buffer[4096];
        sockaddr_in sender_addr{};
        socklen_t sender_len = sizeof(sender_addr);
        ssize_t len = recvfrom(sock_fd, buffer, sizeof(buffer), MSG_DONTWAIT, (struct sockaddr *)&sender_addr, &sender_len);
        if (len <= 0 || len < 256) return;

        char *header = buffer;
        int num_beams = (static_cast<unsigned char>(header[70]) << 8) | static_cast<unsigned char>(header[71]);
        int acoustic_range = (static_cast<unsigned char>(header[79]) << 8) | static_cast<unsigned char>(header[80]);
        int acoustic_freq  = (static_cast<unsigned char>(header[81]) << 8) | static_cast<unsigned char>(header[82]);
        double range_resolution = ((static_cast<unsigned char>(header[85]) << 8) | static_cast<unsigned char>(header[86])) / 1000.0;
        if (256 + num_beams * 2 > len) return;

        // Store last header info for the 4s UI/marker update
        last_acoustic_range_ = acoustic_range;
        last_acoustic_freq_  = acoustic_freq;

        // Parse beams
        std::vector<float> beams(num_beams);
        for (int i = 0; i < num_beams; i++) {
            int high = static_cast<unsigned char>(buffer[256 + i * 2]);
            int low  = static_cast<unsigned char>(buffer[256 + i * 2 + 1]);
            int raw_range = (high << 8) | low;
            beams[i] = static_cast<float>(raw_range * range_resolution);
        }

        // Publish LaserScan immediately
        auto scan_msg = sensor_msgs::msg::LaserScan();
        scan_msg.header.stamp = now();
        scan_msg.header.frame_id = "sonar_link";
        scan_msg.angle_min = -M_PI / 3.0;
        scan_msg.angle_max =  M_PI / 3.0;
        scan_msg.angle_increment = (scan_msg.angle_max - scan_msg.angle_min) / std::max(1, num_beams - 1);
        scan_msg.time_increment = 0.0;
        scan_msg.scan_time = 0.1;
        scan_msg.range_min = 0.1f;
        scan_msg.range_max = static_cast<float>(std::max(1, acoustic_range));
        scan_msg.ranges = beams;
        publisher_scan_->publish(scan_msg);

        // Accumulate detections into stability bins
        for (int i = 0; i < num_beams; i++) {
            double r = beams[i];
            if (r <= scan_msg.range_min || r >= scan_msg.range_max || !std::isfinite(r)) continue;

            double angle = scan_msg.angle_min + i * scan_msg.angle_increment;
            std::string key = make_key(angle, r);

            auto now_t = this->now();
            auto &tr = tracks_[key];
            if (tr.hits == 0) {
                tr.first_seen = now_t;
            }
            tr.angle_sum += angle;
            tr.range_sum += r;
            tr.hits += 1;
            tr.last_seen = now_t;
        }

        // Publish FOV lines each cycle so RViz always shows the sector
        publish_fov_lines(acoustic_range);
    }

    void publish_fov_lines(int acoustic_range) {
        visualization_msgs::msg::MarkerArray marker_array;

        visualization_msgs::msg::Marker fov_left;
        fov_left.header.frame_id = "sonar_link";
        fov_left.header.stamp = now();
        fov_left.ns = "fov_lines";
        fov_left.id = 0;
        fov_left.type = visualization_msgs::msg::Marker::LINE_STRIP;
        fov_left.action = visualization_msgs::msg::Marker::ADD;
        fov_left.scale.x = 0.05;
        fov_left.color.a = 1.0;
        fov_left.color.r = 0.0;
        fov_left.color.g = 1.0;
        fov_left.color.b = 0.0;

        geometry_msgs::msg::Point origin; origin.x = origin.y = origin.z = 0.0;

        geometry_msgs::msg::Point left_edge;
        left_edge.x = acoustic_range * std::cos(-60.0 * M_PI / 180.0);
        left_edge.y = acoustic_range * std::sin(-60.0 * M_PI / 180.0);
        left_edge.z = 0.0;

        fov_left.points.push_back(origin);
        fov_left.points.push_back(left_edge);

        visualization_msgs::msg::Marker fov_right = fov_left;
        fov_right.id = 1;
        fov_right.points.clear();

        geometry_msgs::msg::Point right_edge;
        right_edge.x = acoustic_range * std::cos(60.0 * M_PI / 180.0);
        right_edge.y = acoustic_range * std::sin(60.0 * M_PI / 180.0);
        right_edge.z = 0.0;

        fov_right.points.push_back(origin);
        fov_right.points.push_back(right_edge);

        marker_array.markers.push_back(fov_left);
        marker_array.markers.push_back(fov_right);

        publisher_markers_->publish(marker_array);
    }

    void publish_stable_and_update_window() {
        // Build a vector of stable tracks (we'll rank by hits)
        std::vector<std::tuple<double,double,int>> stable; // angle_avg, range_avg, hits
        auto now_t = this->now();

        // Optional: drop stale tracks (no updates in 10s)
        for (auto it = tracks_.begin(); it != tracks_.end(); ) {
            const auto &tr = it->second;
            if ((now_t - tr.last_seen).seconds() > 10.0) {
                it = tracks_.erase(it);
            } else {
                ++it;
            }
        }

        for (const auto &kv : tracks_) {
            const auto &tr = kv.second;
            if (tr.hits <= 0) continue;
            double angle_avg = tr.angle_sum / static_cast<double>(tr.hits);
            double range_avg = tr.range_sum / static_cast<double>(tr.hits);
            stable.emplace_back(angle_avg, range_avg, tr.hits);
        }

        // Sort by stability (hits desc)
        std::sort(stable.begin(), stable.end(),
                  [](const auto &a, const auto &b){ return std::get<2>(a) > std::get<2>(b); });

        if (stable.size() > 5) stable.resize(5);

        // Publish top-5 spheres
        visualization_msgs::msg::MarkerArray markers;
        int id = 100; // sphere IDs separate from FOV lines (0/1)
        int target_idx = 1;

        std::vector<std::tuple<int,double,double>> table_rows; // (Target#, bearing_deg, range_m)

        for (const auto &s : stable) {
            double ang = std::get<0>(s);
            double rng = std::get<1>(s);
            // Fill table row (bearing in degrees)
            double bearing_deg = -1* ang * 180.0 / M_PI;
            table_rows.emplace_back(target_idx, bearing_deg, rng);

            visualization_msgs::msg::Marker m;
            m.header.frame_id = "sonar_link";
            m.header.stamp = now();
            m.ns = "obstacles";
            m.id = id++;
            m.type = visualization_msgs::msg::Marker::SPHERE;
            m.action = visualization_msgs::msg::Marker::ADD;
            m.pose.position.x = rng * std::cos(ang);
            m.pose.position.y = rng * std::sin(ang);
            m.pose.position.z = 0.0;
            m.scale.x = 0.3; m.scale.y = 0.3; m.scale.z = 0.3;
            m.color.a = 0.9;
            m.color.r = 1.0; m.color.g = 0.2; m.color.b = 0.2;
            markers.markers.push_back(m);

            target_idx++;
        }

        if (!markers.markers.empty()) {
            publisher_markers_->publish(markers);
        }

        // Update the Qt table with top-5 (every 4s)
        window_->updateInfo(last_acoustic_range_, last_acoustic_freq_, table_rows);
    }

    SonarWindow *window_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_scan_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_markers_;
    rclcpp::TimerBase::SharedPtr timer_rx_;
    rclcpp::TimerBase::SharedPtr timer_publish_;
    int sock_fd;

    // Stability tracking
    std::map<std::string, TrackStats> tracks_;
    int last_acoustic_range_{100};
    int last_acoustic_freq_{0};
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    int qt_argc = 0;
    QApplication app(qt_argc, nullptr);
    SonarWindow window;
    window.show();
    auto node = std::make_shared<Sonar83PNode>(&window, "192.168.81.78", 4040);
    std::thread ros_thread([&]() { rclcpp::spin(node); });
    int ret = app.exec();
    rclcpp::shutdown();
    ros_thread.join();
    return ret;
}


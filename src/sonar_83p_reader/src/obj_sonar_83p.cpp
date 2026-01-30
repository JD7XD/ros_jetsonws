#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <message_bridge/msg/sonar_obstacle.hpp>
#include <message_bridge/msg/sonar_obstacles.hpp>
#include <vector>
#include <cmath>
#include <algorithm>

class SonarObstacleDetector : public rclcpp::Node
{
public:
    SonarObstacleDetector() : Node("sonar_obstacle_detector")
    {
        sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/sonar_scan", 10,
            std::bind(&SonarObstacleDetector::scan_cb, this, std::placeholders::_1));

        pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "/sonar_obstacles", 10);

        track_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/sonar_obstacle_tracks", 10);

        obstacle_pub_ = create_publisher<message_bridge::msg::SonarObstacles>(
            "/sonar_obstacles_array", 10);

        timer_ = create_wall_timer(
            std::chrono::milliseconds(200),
            std::bind(&SonarObstacleDetector::timer_cb, this));
    }

private:
    struct Obstacle
    {
        geometry_msgs::msg::Point pos;
        geometry_msgs::msg::Point prev_pos;
        double radius;
        double confidence;
        double intensity;
        bool has_prev = false;
    };

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr track_pub_;
    rclcpp::Publisher<message_bridge::msg::SonarObstacles>::SharedPtr obstacle_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::vector<Obstacle> persistent_;
    sensor_msgs::msg::LaserScan last_scan_;
    std_msgs::msg::Header last_header_;
    bool scan_received_ = false;

    void scan_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        last_scan_ = *msg;
        last_header_ = msg->header;
        scan_received_ = true;

        std::vector<Obstacle> detected;
        geometry_msgs::msg::Point acc{};
        int count = 0;
        double intensity_acc = 0.0;

        for (size_t i = 0; i < msg->ranges.size(); ++i)
        {
            float r = msg->ranges[i];
            float inten = msg->intensities[i];

            if (r < msg->range_min || r > msg->range_max || inten < 20.0)
            {
                flush_cluster(detected, acc, count, intensity_acc);
                continue;
            }

            double theta = msg->angle_min + i * msg->angle_increment;
            acc.x += r * std::cos(theta);
            acc.y += r * std::sin(theta);
            intensity_acc += inten;
            count++;
        }

        flush_cluster(detected, acc, count, intensity_acc);
        temporal_filter(detected);
        publish_markers(msg->header);
        publish_tracks(msg->header);
    }

    void timer_cb()
    {
        if (!scan_received_)
            return;

        publish_obstacle_array(last_header_, last_scan_);
    }

    void flush_cluster(std::vector<Obstacle> &obs,
                       geometry_msgs::msg::Point &acc,
                       int &count,
                       double &intensity_acc)
    {
        if (count < 4)
        {
            acc = geometry_msgs::msg::Point{};
            count = 0;
            intensity_acc = 0.0;
            return;
        }

        Obstacle o;
        o.pos.x = acc.x / count;
        o.pos.y = acc.y / count;
        o.radius = std::clamp(0.06 + 0.03 * count, 0.08, 1.0);
        o.intensity = intensity_acc / count;
        o.confidence = std::min(1.0, o.intensity / 100.0);
        obs.push_back(o);

        acc = geometry_msgs::msg::Point{};
        count = 0;
        intensity_acc = 0.0;
    }

    void temporal_filter(const std::vector<Obstacle> &current)
    {
        const double pos_alpha = 0.25;
        const double rad_alpha = 0.1;

        for (auto &p : persistent_)
            p.confidence *= 0.85;

        for (const auto &c : current)
        {
            bool matched = false;

            for (auto &p : persistent_)
            {
                double d = std::hypot(c.pos.x - p.pos.x, c.pos.y - p.pos.y);
                if (d < 0.6)
                {
                    p.prev_pos = p.pos;
                    p.has_prev = true;

                    double w = std::clamp(c.confidence, 0.3, 1.0);
                    p.pos.x = (1.0 - pos_alpha * w) * p.pos.x + pos_alpha * w * c.pos.x;
                    p.pos.y = (1.0 - pos_alpha * w) * p.pos.y + pos_alpha * w * c.pos.y;
                    p.radius = (1.0 - rad_alpha) * p.radius + rad_alpha * c.radius;
                    p.intensity = c.intensity;
                    p.confidence = std::min(1.0, p.confidence + c.confidence);
                    matched = true;
                    break;
                }
            }

            if (!matched)
                persistent_.push_back(c);
        }

        persistent_.erase(
            std::remove_if(persistent_.begin(), persistent_.end(),
                           [](const Obstacle &o)
                           {
                               return o.confidence < 0.45;
                           }),
            persistent_.end());
    }

    void publish_markers(const std_msgs::msg::Header &header)
    {
        visualization_msgs::msg::MarkerArray arr;
        int id = 0;

        for (const auto &o : persistent_)
        {
            visualization_msgs::msg::Marker m;
            m.header = header;
            m.ns = "sonar_obstacles";
            m.id = id++;
            m.type = visualization_msgs::msg::Marker::SPHERE;
            m.action = visualization_msgs::msg::Marker::ADD;
            m.pose.position = o.pos;
            m.scale.x = o.radius * 2.0;
            m.scale.y = o.radius * 2.0;
            m.scale.z = 0.35;
            m.color.r = 1.0f;
            m.color.g = 0.0f;
            m.color.b = 1.0f;
            m.color.a = std::min(1.0, o.confidence + 0.2);
            arr.markers.push_back(m);
        }

        pub_->publish(arr);
    }

    void publish_tracks(const std_msgs::msg::Header &header)
    {
        std_msgs::msg::Float32MultiArray msg;

        for (const auto &o : persistent_)
        {
            if (o.confidence < 0.6)
                continue;

            msg.data.push_back(std::hypot(o.pos.x, o.pos.y));
            msg.data.push_back(std::atan2(o.pos.y, o.pos.x));
        }

        track_pub_->publish(msg);
    }

    void publish_obstacle_array(const std_msgs::msg::Header &header,
                                const sensor_msgs::msg::LaserScan &scan)
    {
        message_bridge::msg::SonarObstacles out;
        out.header = header;
        out.range_max_m = scan.range_max;
        out.fov_rad = scan.angle_max - scan.angle_min;
        out.beam_count = scan.ranges.size();
        out.range_bins = 500;
        out.data_points_mode = 0;

        uint32_t id = 0;
        const double dt = 0.2;

        for (const auto &o : persistent_)
        {
            message_bridge::msg::SonarObstacle s;
            s.id = id++;

            float range = std::hypot(o.pos.x, o.pos.y);
            float bearing = std::atan2(o.pos.y, o.pos.x);

            s.range_m = range;
            s.bearing_rad = bearing;
            s.x_m = o.pos.x;
            s.y_m = o.pos.y;
            s.range_extent_m = o.radius;
            s.bearing_extent_rad = std::atan2(o.radius, range);
            s.peak_intensity = o.intensity;
            s.confidence = o.confidence;
            s.heading_rad = bearing;

            if (o.has_prev)
            {
                s.velocity_mps = std::hypot(
                    o.pos.x - o.prev_pos.x,
                    o.pos.y - o.prev_pos.y) / dt;

                if (s.velocity_mps * dt > s.range_m * s.bearing_extent_rad)
                    continue;
            }
            else
                s.velocity_mps = 0.0f;

            out.obstacles.push_back(s);
        }

        obstacle_pub_->publish(out);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SonarObstacleDetector>());
    rclcpp::shutdown();
    return 0;
}

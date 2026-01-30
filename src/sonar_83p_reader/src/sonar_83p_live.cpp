#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <deltat_ros/msg/delta_t83_p.hpp>
#include <cmath>
#include <vector>
#include <string>

class Sonar83PPlayer : public rclcpp::Node
{
public:
    Sonar83PPlayer() : Node("sonar_83p_player")
    {
        scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("sonar_scan", 10);
        line_pub_ = create_publisher<visualization_msgs::msg::Marker>("sonar_lines", 10);
        static_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("sonar_static_markers", 10);

        sub_ = create_subscription<deltat_ros::msg::DeltaT83P>(
            "/sonar_83p", 10,
            std::bind(&Sonar83PPlayer::on_msg, this, std::placeholders::_1));
    }

private:
    void on_msg(const deltat_ros::msg::DeltaT83P::SharedPtr msg)
    {
        uint16_t num_beams = msg->num_beams;
        if (num_beams == 0)
            return;

        sensor_msgs::msg::LaserScan scan;
        scan.header = msg->header;
        scan.header.frame_id = "sonar_frame";

        double sector_rad = msg->sector_deg * M_PI / 180.0;
        double start_rad = msg->start_angle_deg * M_PI / 180.0;
        double inc_rad = msg->angle_increment_deg * M_PI / 180.0;

        scan.angle_min = start_rad;
        scan.angle_increment = inc_rad;
        scan.angle_max = start_rad + inc_rad * (num_beams - 1);

        scan.range_min = 0.2;
        scan.range_max = msg->acoustic_range_m;

        scan.ranges.resize(num_beams);
        scan.intensities.resize(num_beams);

        float sv = msg->sound_velocity_mps > 0.0f ? msg->sound_velocity_mps : 1500.0f;
        float scale = (msg->range_resolution_mm / 1000.0f) * (sv / 1500.0f);

        for (uint16_t i = 0; i < num_beams; i++)
        {
            float r = msg->range_samples[i] * scale;
            if (r <= 0.0f)
                r = scan.range_max;
            scan.ranges[i] = r;
            scan.intensities[i] = msg->intensities_included && i < msg->intensities.size()
                                      ? static_cast<float>(msg->intensities[i])
                                      : 0.0f;
        }

        scan_pub_->publish(scan);

        visualization_msgs::msg::Marker lines;
        lines.header = scan.header;
        lines.ns = "sonar_connectivity";
        lines.id = 0;
        lines.type = visualization_msgs::msg::Marker::LINE_LIST;
        lines.action = visualization_msgs::msg::Marker::ADD;
        lines.scale.x = 0.02f;
        lines.color.r = 0.0f;
        lines.color.g = 1.0f;
        lines.color.b = 0.6f;
        lines.color.a = 1.0f;

        double dtheta = sector_rad / num_beams;

        for (uint16_t i = 0; i + 1 < num_beams; i++)
        {
            float r1 = scan.ranges[i];
            float r2 = scan.ranges[i + 1];
            float r_avg = 0.5f * (r1 + r2);
            if (r_avg * dtheta > 0.1f)
                continue;

            double a1 = scan.angle_min + i * scan.angle_increment;
            double a2 = scan.angle_min + (i + 1) * scan.angle_increment;

            geometry_msgs::msg::Point p1, p2;
            p1.x = r1 * std::cos(a1);
            p1.y = r1 * std::sin(a1);
            p1.z = 0.0;
            p2.x = r2 * std::cos(a2);
            p2.y = r2 * std::sin(a2);
            p2.z = 0.0;

            lines.points.push_back(p1);
            lines.points.push_back(p2);
        }

        line_pub_->publish(lines);
        publish_static_markers(scan.header.stamp, msg->sector_deg, scan.range_max);
    }

    void publish_static_markers(const rclcpp::Time &stamp, float sector_deg, float max_r)
    {
        visualization_msgs::msg::MarkerArray array;

        visualization_msgs::msg::Marker fov;
        fov.header.frame_id = "sonar_frame";
        fov.header.stamp = stamp;
        fov.ns = "fov";
        fov.id = 0;
        fov.type = visualization_msgs::msg::Marker::LINE_LIST;
        fov.action = visualization_msgs::msg::Marker::ADD;
        fov.scale.x = 0.08f;
        fov.color.r = 1.0f;
        fov.color.g = 1.0f;
        fov.color.b = 1.0f;
        fov.color.a = 1.0f;

        geometry_msgs::msg::Point o;
        o.x = 0.0;
        o.y = 0.0;
        o.z = 0.05;

        double half = sector_deg * 0.5 * M_PI / 180.0;

        geometry_msgs::msg::Point l, r;
        l.x = max_r * std::cos(-half);
        l.y = max_r * std::sin(-half);
        l.z = 0.05;
        r.x = max_r * std::cos(half);
        r.y = max_r * std::sin(half);
        r.z = 0.05;

        fov.points = {o, l, o, r};
        array.markers.push_back(fov);

        std::vector<double> radii = {5.0, 10.0, 15.0, 20.0, 25.0, max_r};
        int id = 1;

        for (double rr : radii)
        {
            visualization_msgs::msg::Marker ring;
            ring.header = fov.header;
            ring.ns = "range_rings";
            ring.id = id++;
            ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
            ring.action = visualization_msgs::msg::Marker::ADD;
            ring.scale.x = 0.03f;
            ring.color = fov.color;

            for (int i = 0; i <= static_cast<int>(sector_deg); i++)
            {
                double a = (-sector_deg * 0.5 + i) * M_PI / 180.0;
                geometry_msgs::msg::Point p;
                p.x = rr * std::cos(a);
                p.y = rr * std::sin(a);
                p.z = 0.05;
                ring.points.push_back(p);
            }

            array.markers.push_back(ring);

            visualization_msgs::msg::Marker label;
            label.header = fov.header;
            label.ns = "range_labels";
            label.id = id++;
            label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            label.action = visualization_msgs::msg::Marker::ADD;
            label.scale.z = 0.7f;
            label.color = fov.color;
            label.pose.position.x = rr;
            label.pose.position.y = 0.0;
            label.pose.position.z = 0.15;
            label.text = std::to_string(static_cast<int>(rr)) + " m";

            array.markers.push_back(label);
        }

        static_marker_pub_->publish(array);
    }

    rclcpp::Subscription<deltat_ros::msg::DeltaT83P>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr line_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr static_marker_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Sonar83PPlayer>());
    rclcpp::shutdown();
    return 0;
}


#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <chrono>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>

using namespace std::chrono_literals;

class Sonar83PPlayer : public rclcpp::Node
{
public:
    Sonar83PPlayer(const std::string &path)
        : Node("sonar_83p_player"), file_path_(path)
    {
        pub_ = create_publisher<sensor_msgs::msg::LaserScan>("sonar_scan", 10);
        line_pub_ = create_publisher<visualization_msgs::msg::Marker>("sonar_lines", 10);
        static_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("sonar_static_markers", 10);

        file_.open(file_path_, std::ios::binary);
        if (!file_.is_open())
        {
            RCLCPP_FATAL(get_logger(), "Cannot open .83p file");
            rclcpp::shutdown();
        }

        timer_ = create_wall_timer(100ms, std::bind(&Sonar83PPlayer::process_ping, this));
    }

private:
    uint16_t sector_size = 120;
    uint16_t range_max = 50;
    void process_ping()
    {
        if (!file_.good())
        {
            RCLCPP_INFO(get_logger(), "End of sonar log");
            rclcpp::shutdown();
            return;
        }

        std::vector<uint8_t> header(256);
        file_.read(reinterpret_cast<char *>(header.data()), 256);
        if (file_.gcount() != 256)
        {
            rclcpp::shutdown();
            return;
        }
        range_max = (header[79] << 8) | header[80];
        sector_size = (header[74] << 8) | header[75];
        uint16_t num_beams = (header[70] << 8) | header[71];
        bool intensity_enabled = header[117] == 1;
        uint16_t range_resolution_mm = (header[85] << 8) | header[86];
        if (range_resolution_mm == 0)
            range_resolution_mm = 1;

        std::vector<uint16_t> range_raw(num_beams);
        for (uint16_t i = 0; i < num_beams; i++)
        {
            uint8_t hi, lo;
            file_.read(reinterpret_cast<char *>(&hi), 1);
            file_.read(reinterpret_cast<char *>(&lo), 1);
            range_raw[i] = (hi << 8) | lo;
        }

        std::vector<uint16_t> intensity_raw(num_beams, 0);
        if (intensity_enabled)
        {
            for (uint16_t i = 0; i < num_beams; i++)
            {
                uint8_t hi, lo;
                file_.read(reinterpret_cast<char *>(&hi), 1);
                file_.read(reinterpret_cast<char *>(&lo), 1);
                intensity_raw[i] = (hi << 8) | lo;
            }
        }

        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = now();
        scan.header.frame_id = "sonar_frame";

        scan.angle_min = -M_PI / 3.0;
        scan.angle_max = M_PI / 3.0;
        scan.angle_increment = (scan.angle_max - scan.angle_min) / (num_beams - 1);

        scan.range_min = 0.2;
        scan.range_max = range_max; // range not to be hardcoded - change later

        scan.ranges.resize(num_beams);
        scan.intensities.resize(num_beams);

        for (uint16_t i = 0; i < num_beams; i++)
        {
            float r = (range_raw[i] * range_resolution_mm) / 1000.0f;
            if (r <= 0.0f)
                r = scan.range_max;
            scan.ranges[i] = r;
            scan.intensities[i] = static_cast<float>(intensity_raw[i]);
        }

        pub_->publish(scan);

        visualization_msgs::msg::Marker lines;
        lines.header = scan.header;
        lines.ns = "sonar_connectivity";
        lines.id = 0;
        lines.type = visualization_msgs::msg::Marker::LINE_LIST;
        lines.action = visualization_msgs::msg::Marker::ADD;
        lines.scale.x = 0.02;
        lines.color.r = 0.0f;
        lines.color.g = 1.0f;
        lines.color.b = 0.6f;
        lines.color.a = 1.0f;

        double dtheta = (sector_size * M_PI / 180.0) / num_beams;

        for (uint16_t i = 0; i + 1 < num_beams; i++)
        {
            float r1 = scan.ranges[i];
            float r2 = scan.ranges[i + 1];
            float r_avg = 0.5f * (r1 + r2);

            if (r_avg * dtheta > 0.1f)
                continue;

            double theta1 = scan.angle_min + i * scan.angle_increment;
            double theta2 = scan.angle_min + (i + 1) * scan.angle_increment;

            geometry_msgs::msg::Point p1, p2;
            p1.x = r1 * std::cos(theta1);
            p1.y = r1 * std::sin(theta1);
            p1.z = 0.0;

            p2.x = r2 * std::cos(theta2);
            p2.y = r2 * std::sin(theta2);
            p2.z = 0.0;

            lines.points.push_back(p1);
            lines.points.push_back(p2);
        }

        line_pub_->publish(lines);
        publish_static_markers(scan.header.stamp);
    }

    void publish_static_markers(const rclcpp::Time &stamp)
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

        double max_r = 50.0;

        geometry_msgs::msg::Point left, right;
        left.x = max_r * std::cos(-M_PI / 3.0);
        left.y = max_r * std::sin(-M_PI / 3.0);
        left.z = 0.05;

        right.x = max_r * std::cos(M_PI / 3.0);
        right.y = max_r * std::sin(M_PI / 3.0);
        right.z = 0.05;

        fov.points = {o, left, o, right};
        array.markers.push_back(fov);

        std::vector<double> radii = {5.0, 10.0, 15.0, 20.0, 25.0, 50.0};
        int id = 1;

        for (double r : radii)
        {
            visualization_msgs::msg::Marker ring;
            ring.header = fov.header;
            ring.ns = "range_rings";
            ring.id = id++;
            ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
            ring.action = visualization_msgs::msg::Marker::ADD;
            ring.scale.x = 0.03;
            ring.color = fov.color;

            for (int i = 0; i <= sector_size; i++)
            {
                double a = (-sector_size/2 + i) * M_PI / 180.0;
                geometry_msgs::msg::Point p;
                p.x = r * std::cos(a);
                p.y = r * std::sin(a);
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
            label.scale.z = 0.7;
            label.color = fov.color;
            label.pose.position.x = r;
            label.pose.position.y = 0.0;
            label.pose.position.z = 0.15;
            label.text = std::to_string(static_cast<int>(r)) + " m";

            array.markers.push_back(label);
        }

        static_marker_pub_->publish(array);
    }

    std::string file_path_;
    std::ifstream file_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr line_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr static_marker_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    if (argc < 2)
    {
        std::cerr << "Usage: ros2 run <pkg> <node> <file.83p>\n";
        return 1;
    }
    rclcpp::spin(std::make_shared<Sonar83PPlayer>(argv[1]));
    rclcpp::shutdown();
    return 0;
}

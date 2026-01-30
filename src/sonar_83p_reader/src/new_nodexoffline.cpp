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

#include <vector>
#include <cmath>
#include <map>
#include <string>
#include <algorithm>
#include <thread>
#include <fstream>

class SonarWindow : public QWidget
{
public:
    QLabel *rangeLabel;
    QLabel *freqLabel;
    QTableWidget *table;

    SonarWindow()
    {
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
        resize(460, 340);
    }

    void updateInfo(int acoustic_range, int freq,
                    const std::vector<std::tuple<int, double, double>> &objects)
    {
        rangeLabel->setText(QString("Acoustic range: %1 m").arg(acoustic_range));
        freqLabel->setText(QString("Acoustic frequency: %1 kHz").arg(freq));
        table->setRowCount(static_cast<int>(objects.size()));
        for (size_t i = 0; i < objects.size(); i++)
        {
            int id;
            double bearing;
            double range;
            std::tie(id, bearing, range) = objects[i];
            table->setItem(i, 0, new QTableWidgetItem(QString("Target %1").arg(id)));
            table->setItem(i, 1, new QTableWidgetItem(QString::number(bearing, 'f', 2)));
            table->setItem(i, 2, new QTableWidgetItem(QString::number(range, 'f', 2)));
        }
    }
};

struct TrackStats
{
    double angle_sum{0.0};
    double range_sum{0.0};
    int hits{0};
    rclcpp::Time last_seen;
};

class Sonar83PNode : public rclcpp::Node
{
public:
    Sonar83PNode(SonarWindow *window, const std::string &path)
        : Node("sonar_83p_node"), window_(window)
    {
        publisher_scan_ = create_publisher<sensor_msgs::msg::LaserScan>("/e83output", 10);
        publisher_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("/sonar_markers", 10);
        file_.open(path, std::ios::binary);

        playback_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&Sonar83PNode::step, this));

        ui_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&Sonar83PNode::publish_stable_and_update_window, this));
    }

private:
    static std::string make_key(double a, double r)
    {
        int ab = static_cast<int>(std::round(a * 180.0 / M_PI / 2.0));
        int rb = static_cast<int>(std::round(r / 0.5));
        return std::to_string(ab) + "_" + std::to_string(rb);
    }

    void step()
    {
        if (!file_.is_open())
            return;

        if (file_.eof())
        {
            file_.clear();
            file_.seekg(0, std::ios::beg);
            return;
        }

        char buffer[4096];
        file_.read(buffer, sizeof(buffer));
        auto len = file_.gcount();
        if (len < 256)
            return;

        int beams = (static_cast<unsigned char>(buffer[70]) << 8) | static_cast<unsigned char>(buffer[71]);
        int acoustic_range = (static_cast<unsigned char>(buffer[79]) << 8) | static_cast<unsigned char>(buffer[80]);
        int acoustic_freq = (static_cast<unsigned char>(buffer[81]) << 8) | static_cast<unsigned char>(buffer[82]);
        double res = ((static_cast<unsigned char>(buffer[85]) << 8) | static_cast<unsigned char>(buffer[86])) / 1000.0;
        if (256 + beams * 2 > len)
            return;

        last_acoustic_range_ = acoustic_range;
        last_acoustic_freq_ = acoustic_freq;

        std::vector<float> ranges(beams);
        for (int i = 0; i < beams; i++)
        {
            int hi = static_cast<unsigned char>(buffer[256 + i * 2]);
            int lo = static_cast<unsigned char>(buffer[256 + i * 2 + 1]);
            ranges[i] = (hi << 8 | lo) * res;
        }

        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = now();
        scan.header.frame_id = "sonar_link";
        scan.angle_min = -M_PI / 3.0;
        scan.angle_max = M_PI / 3.0;
        scan.angle_increment = (scan.angle_max - scan.angle_min) / std::max(1, beams - 1);
        scan.range_min = 0.1;
        scan.range_max = acoustic_range;
        scan.ranges = ranges;
        publisher_scan_->publish(scan);

        for (int i = 0; i < beams; i++)
        {
            double r = ranges[i];
            if (!std::isfinite(r) || r <= scan.range_min || r >= scan.range_max)
                continue;
            double a = scan.angle_min + i * scan.angle_increment;
            auto &t = tracks_[make_key(a, r)];
            t.angle_sum += a;
            t.range_sum += r;
            t.hits++;
            t.last_seen = now();
        }

        publish_fov(acoustic_range);
    }

    void publish_fov(int range)
    {
        visualization_msgs::msg::MarkerArray arr;
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "sonar_link";
        m.header.stamp = now();
        m.ns = "fov";
        m.type = visualization_msgs::msg::Marker::LINE_STRIP;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.scale.x = 0.05;
        m.color.a = 1.0;
        m.color.g = 1.0;
        m.lifetime = rclcpp::Duration::from_seconds(0.0);

        geometry_msgs::msg::Point o;
        geometry_msgs::msg::Point p;
        o.x = o.y = o.z = 0.0;

        m.id = 0;
        p.x = range * std::cos(-M_PI / 3);
        p.y = range * std::sin(-M_PI / 3);
        m.points = {o, p};
        arr.markers.push_back(m);

        m.id = 1;
        p.x = range * std::cos(M_PI / 3);
        p.y = range * std::sin(M_PI / 3);
        m.points = {o, p};
        arr.markers.push_back(m);

        publisher_markers_->publish(arr);
    }

    void publish_stable_and_update_window()
    {
        std::vector<std::tuple<double, double, int>> stable;
        auto now_t = now();

        for (auto it = tracks_.begin(); it != tracks_.end();)
        {
            if ((now_t - it->second.last_seen).seconds() > 10.0)
                it = tracks_.erase(it);
            else
                ++it;
        }

        for (auto &kv : tracks_)
            stable.emplace_back(kv.second.angle_sum / kv.second.hits,
                                kv.second.range_sum / kv.second.hits,
                                kv.second.hits);

        std::sort(stable.begin(), stable.end(),
                  [](auto &a, auto &b)
                  { return std::get<2>(a) > std::get<2>(b); });

        if (stable.size() > 5)
            stable.resize(5);

        visualization_msgs::msg::MarkerArray arr;
        std::vector<std::tuple<int, double, double>> rows;

        int id = 100;
        int idx = 1;
        for (auto &s : stable)
        {
            double a = std::get<0>(s);
            double r = std::get<1>(s);
            rows.emplace_back(idx++, -a * 180.0 / M_PI, r);

            visualization_msgs::msg::Marker m;
            m.header.frame_id = "sonar_link";
            m.header.stamp = now();
            m.ns = "targets";
            m.id = id++;
            m.type = visualization_msgs::msg::Marker::SPHERE;
            m.action = visualization_msgs::msg::Marker::ADD;
            m.pose.position.x = r * std::cos(a);
            m.pose.position.y = r * std::sin(a);
            m.scale.x = m.scale.y = m.scale.z = 0.3;
            m.color.a = 0.9;
            m.color.r = 1.0;
            m.color.g = 0.2;
            m.color.b = 0.2;
            m.lifetime = rclcpp::Duration::from_seconds(0.0);
            arr.markers.push_back(m);
        }

        publisher_markers_->publish(arr);
        window_->updateInfo(last_acoustic_range_, last_acoustic_freq_, rows);
    }

    SonarWindow *window_;
    std::ifstream file_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_scan_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_markers_;
    rclcpp::TimerBase::SharedPtr playback_timer_;
    rclcpp::TimerBase::SharedPtr ui_timer_;
    std::map<std::string, TrackStats> tracks_;
    int last_acoustic_range_{100};
    int last_acoustic_freq_{0};
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    int qt_argc = 0;
    QApplication app(qt_argc, nullptr);

    SonarWindow window;
    window.show();

    std::string path = argc > 1 ? argv[1] : "";
    auto node = std::make_shared<Sonar83PNode>(&window, path);

    std::thread ros_thread([&]() { rclcpp::spin(node); });
    int ret = app.exec();
    rclcpp::shutdown();
    ros_thread.join();
    return ret;
}

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <functional>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

using namespace std::chrono_literals;

class KittiCloudPlayer final : public rclcpp::Node
{
public:
  KittiCloudPlayer()
  : Node("kitti_cloud_player")
  {
    const auto lidar_dir = declare_parameter<std::string>("lidar_dir", "");
    const auto times_file = declare_parameter<std::string>("times_file", "");
    const auto topic = declare_parameter<std::string>("topic", "/kitti/points");
    frame_id_ = declare_parameter<std::string>("frame_id", "velodyne");
    start_index_ = declare_parameter<int>("start_index", 0);
    end_index_ = declare_parameter<int>("end_index", -1);
    const double playback_rate = declare_parameter<double>("playback_rate", 1.0);

    if (lidar_dir.empty() || times_file.empty() || playback_rate <= 0.0) {
      throw std::runtime_error("Set lidar_dir, times_file, and positive playback_rate parameters");
    }

    std::ifstream times(times_file);
    if (!times) {
      throw std::runtime_error("Cannot open times_file: " + times_file);
    }
    std::string line;
    while (std::getline(times, line)) {
      std::istringstream input(line);
      double seconds = 0.0;
      if (input >> seconds) {
        stamps_.push_back(seconds);
      }
    }
    if (stamps_.empty()) {
      throw std::runtime_error("No valid timestamps found in: " + times_file);
    }

    start_index_ = std::max(0, start_index_);
    if (end_index_ < 0) {
      end_index_ = static_cast<int>(stamps_.size()) - 1;
    }
    end_index_ = std::min(end_index_, static_cast<int>(stamps_.size()) - 1);
    if (start_index_ > end_index_) {
      throw std::runtime_error("start_index must be <= end_index and within times_file");
    }

    lidar_dir_ = lidar_dir;
    index_ = start_index_;
    const auto interval = std::chrono::duration<double>(0.1 / playback_rate);
    timer_period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(interval);
    if (timer_period_.count() <= 0) {
      throw std::runtime_error("playback_rate is too high");
    }

    // SC-PGO subscribes with the default reliable QoS, while KISS-ICP uses a
    // best-effort sensor-data subscription. A reliable publisher is compatible
    // with both subscribers, so both nodes receive every KITTI frame.
    const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(10))
      .reliable()
      .durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic, cloud_qos);
    timer_ = create_wall_timer(timer_period_, std::bind(&KittiCloudPlayer::publish_next, this));
    RCLCPP_INFO(get_logger(), "Publishing KITTI frames %d..%d to %s at %.2fx rate",
      start_index_, end_index_, topic.c_str(), playback_rate);
  }

private:
  void publish_next()
  {
    if (index_ > end_index_) {
      timer_->cancel();
      RCLCPP_INFO(get_logger(), "Finished KITTI sequence");
      return;
    }

    char filename[32];
    std::snprintf(filename, sizeof(filename), "%06d.bin", index_);
    const std::string path = lidar_dir_ + "/" + filename;
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input) {
      RCLCPP_ERROR(get_logger(), "Cannot open point cloud: %s", path.c_str());
      timer_->cancel();
      return;
    }
    const auto bytes = input.tellg();
    if (bytes < 0 || bytes % static_cast<std::streamoff>(4 * sizeof(float)) != 0) {
      RCLCPP_ERROR(get_logger(), "Invalid KITTI XYZI binary size: %s", path.c_str());
      timer_->cancel();
      return;
    }
    const auto point_count = static_cast<std::size_t>(bytes / (4 * sizeof(float)));

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = frame_id_;
    const double stamp = stamps_.at(static_cast<std::size_t>(index_));
    auto stamp_ns = static_cast<std::int64_t>(std::llround(stamp * 1e9));
    cloud.header.stamp.sec = static_cast<std::int32_t>(stamp_ns / 1000000000LL);
    cloud.header.stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000LL);
    cloud.height = 1;
    cloud.width = static_cast<std::uint32_t>(point_count);
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = 4 * sizeof(float);
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.fields.resize(4);
    const char * names[] = {"x", "y", "z", "intensity"};
    for (std::size_t i = 0; i < cloud.fields.size(); ++i) {
      cloud.fields[i].name = names[i];
      cloud.fields[i].offset = static_cast<std::uint32_t>(i * sizeof(float));
      cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      cloud.fields[i].count = 1;
    }
    cloud.data.resize(static_cast<std::size_t>(cloud.row_step));
    input.seekg(0);
    input.read(reinterpret_cast<char *>(cloud.data.data()), bytes);
    if (!input) {
      RCLCPP_ERROR(get_logger(), "Failed reading point cloud: %s", path.c_str());
      timer_->cancel();
      return;
    }

    publisher_->publish(cloud);
    if ((index_ - start_index_) % 500 == 0) {
      RCLCPP_INFO(get_logger(), "Published frame %d/%d (%zu points)", index_, end_index_, point_count);
    }
    ++index_;
  }

  std::string lidar_dir_;
  std::string frame_id_;
  std::vector<double> stamps_;
  int start_index_{0};
  int end_index_{-1};
  int index_{0};
  std::chrono::nanoseconds timer_period_{100ms};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<KittiCloudPlayer>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("kitti_cloud_player"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

/*
 *  YDLIDAR SYSTEM
 *  YDLIDAR ROS Node Client
 *
 *  Copyright 2015 - 2018 EAI TEAM
 *  http://www.ydlidar.com
 *
 */

#include <cmath>
#include <cstdio>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#define RAD2DEG(x) ((x) * 180. / M_PI)

class YDLidarClient : public rclcpp::Node {
public:
  YDLidarClient() : Node("ydlidar_client") {
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/car/scan",
      rclcpp::QoS(1000),
      std::bind(&YDLidarClient::scanCallback, this, std::placeholders::_1));
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    const int count = static_cast<int>(scan->scan_time / scan->time_increment);
    std::printf(
      "[YDLIDAR INFO]: I heard a laser scan %s[%d]:\n",
      scan->header.frame_id.c_str(),
      count);
    std::printf(
      "[YDLIDAR INFO]: angle_range : [%f, %f]\n",
      RAD2DEG(scan->angle_min),
      RAD2DEG(scan->angle_max));

    for (int i = 0; i < count && i < static_cast<int>(scan->ranges.size()); ++i) {
      const float degree = RAD2DEG(scan->angle_min + scan->angle_increment * i);
      if (degree > -5.0f && degree < 5.0f) {
        std::printf(
          "[YDLIDAR INFO]: angle-distance : [%f, %f, %i]\n",
          degree,
          scan->ranges[i],
          i);
      }
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<YDLidarClient>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

/*
 *  YDLIDAR SYSTEM
 *  YDLIDAR ROS Node Client
 *
 *  Copyright 2015 - 2018 EAI TEAM
 *  http://www.ydlidar.com
 *
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "ydlidar_driver.h"

#define DELAY_SECONDS 2
#define DEG2RAD(x) ((x) * M_PI / 180.)

using namespace ydlidar;

#define ROSVerision "1.3.1"

class YDLidarNode : public rclcpp::Node {
public:
  YDLidarNode()
  : Node("ydlidar_node"),
    flag_(true),
    nodes_count_(720),
    each_angle_(0.5f),
    type_(0),
    print_(0),
    initialized_(false) {
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/car/scan", rclcpp::QoS(1000));
    declareAndReadParameters();
  }

  ~YDLidarNode() override {
    shutdownDriver();
  }

  int run() {
    initialized_ = initializeDriver();
    if (!initialized_) {
      shutdownDriver();
      return -1;
    }

    RCLCPP_INFO(get_logger(), "Now YDLIDAR is scanning ......");
    flag_ = false;

    rclcpp::Rate rate(30.0);
    int max_nodes_count = nodes_count_;
    each_angle_ = 360.0f / static_cast<float>(nodes_count_);

    while (rclcpp::ok()) {
      try {
        std::vector<node_info> nodes(nodes_count_);
        size_t count = nodes.size();

        rclcpp::Time start_scan_time = now();
        result_t op_result = YDlidarDriver::singleton()->grabScanData(nodes.data(), count);
        rclcpp::Time end_scan_time = now();
        double scan_duration = (end_scan_time - start_scan_time).seconds();

        if (op_result == RESULT_OK) {
          op_result = YDlidarDriver::singleton()->ascendScanData(nodes.data(), count);

          if (op_result == RESULT_OK) {
            if (angle_fixed_) {
              if (!resolution_fixed_) {
                max_nodes_count = static_cast<int>(count);
              } else {
                max_nodes_count = nodes_count_;
              }

              each_angle_ = 360.0f / static_cast<float>(max_nodes_count);
              std::vector<node_info> all_nodes(max_nodes_count);
              std::memset(all_nodes.data(), 0, all_nodes.size() * sizeof(node_info));

              uint64_t end_time = nodes[0].stamp;
              uint64_t start_time = nodes[0].stamp;

              for (size_t i = 0; i < count; ++i) {
                if (nodes[i].distance_q2 != 0) {
                  float angle =
                    static_cast<float>(
                    (nodes[i].angle_q6_checkbit >> LIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) / 64.0f);
                  if (reversion_) {
                    angle += 180.0f;
                    if (angle >= 360.0f) {
                      angle -= 360.0f;
                    }
                    nodes[i].angle_q6_checkbit =
                      (static_cast<uint16_t>(angle * 64.0f))
                      << LIDAR_RESP_MEASUREMENT_ANGLE_SHIFT;
                  }

                  const int inter = static_cast<int>(angle / each_angle_);
                  const float angle_pre = angle - inter * each_angle_;
                  const float angle_next = (inter + 1) * each_angle_ - angle;
                  if (angle_pre < angle_next) {
                    if (inter < max_nodes_count) {
                      all_nodes[inter] = nodes[i];
                    }
                  } else {
                    if (inter < max_nodes_count - 1) {
                      all_nodes[inter + 1] = nodes[i];
                    }
                  }
                }

                if (nodes[i].stamp < start_time) {
                  start_time = nodes[i].stamp;
                }
                if (nodes[i].stamp > end_time) {
                  end_time = nodes[i].stamp;
                }
              }

              start_scan_time = rclcpp::Time(start_time);
              end_scan_time = rclcpp::Time(end_time);
              scan_duration = (end_scan_time - start_scan_time).seconds();

              publishScan(
                all_nodes.data(),
                static_cast<size_t>(max_nodes_count),
                start_scan_time,
                scan_duration,
                angle_min_,
                angle_max_);
            } else {
              int start_node = 0;
              int end_node = 0;
              int i = 0;
              while (i < static_cast<int>(count) && nodes[i++].distance_q2 == 0) {
              }
              start_node = i - 1;

              i = static_cast<int>(count) - 1;
              while (i >= 0 && nodes[i--].distance_q2 == 0) {
              }
              end_node = i + 1;

              float dynamic_angle_min =
                static_cast<float>(
                (nodes[start_node].angle_q6_checkbit >> LIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) /
                64.0f);
              float dynamic_angle_max =
                static_cast<float>(
                (nodes[end_node].angle_q6_checkbit >> LIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) / 64.0f);

              publishScan(
                nodes.data() + start_node,
                static_cast<size_t>(end_node - start_node + 1),
                start_scan_time,
                scan_duration,
                dynamic_angle_min,
                dynamic_angle_max);
            }
          }
        }

        rclcpp::spin_some(shared_from_this());
        rate.sleep();
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "Unhandled Exception: %s", e.what());
        break;
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "Unhandled Exception: Unknown");
        break;
      }
    }

    shutdownDriver();
    return 0;
  }

private:
  void declareAndReadParameters() {
    port_ = declare_parameter<std::string>("port", "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0");
    baudrate_ = declare_parameter<int>("baudrate", 128000);
    frame_id_ = declare_parameter<std::string>("frame_id", "laser_link");
    angle_fixed_ = declare_parameter<bool>("angle_fixed", true);
    resolution_fixed_ = declare_parameter<bool>("resolution_fixed", true);
    heartbeat_ = declare_parameter<bool>("heartbeat", false);
    low_exposure_ = declare_parameter<bool>("low_exposure", false);
    angle_max_ = declare_parameter<double>("angle_max", 180.0);
    angle_min_ = declare_parameter<double>("angle_min", -180.0);
    samp_rate_ = declare_parameter<int>("samp_rate", 4);
    max_range_ = declare_parameter<double>("range_max", 16.0);
    min_range_ = declare_parameter<double>("range_min", 0.08);
    frequency_ = declare_parameter<double>("frequency", 7.0);
    range_error_ = declare_parameter<double>("range_error", 0.0);
    range_at_error_ = declare_parameter<double>("range_at_error", 4.0);
    baseline_ = declare_parameter<double>("baseline", 0.035);
    ignore_array_string_ = declare_parameter<std::string>("ignore_array", "");
    ignore_array_ = split(ignore_array_string_, ',');
    reversion_ = false;
  }

  std::vector<double> split(const std::string & s, char delim) const {
    std::vector<double> elems;
    std::stringstream ss(s);
    std::string number;
    while (std::getline(ss, number, delim)) {
      if (!number.empty()) {
        elems.push_back(std::atof(number.c_str()));
      }
    }
    return elems;
  }

  void publishScan(
    node_info * nodes,
    size_t node_count,
    const rclcpp::Time & start,
    double scan_time,
    float angle_min,
    float angle_max) {
    sensor_msgs::msg::LaserScan scan_msg;

    const int counts = static_cast<int>(node_count * ((angle_max - angle_min) / 360.0f));
    const int angle_start = static_cast<int>(180 + angle_min);
    const int node_start = static_cast<int>(node_count * (angle_start / 360.0f));

    if (counts <= 0) {
      return;
    }

    scan_msg.ranges.resize(counts);
    scan_msg.intensities.resize(counts);

    const double baseline2 = baseline_ * baseline_;

    for (size_t i = 0; i < node_count; ++i) {
      float range = static_cast<float>(nodes[i].distance_q2) / 4.0f / 1000.0f;
      const float dR = static_cast<float>((baseline2 + (range * range)) * correction_factor_);
      range += dR;
      const float intensity = static_cast<float>(nodes[i].sync_quality >> 2);

      int index = 0;
      if (i < node_count / 2) {
        index = static_cast<int>(node_count / 2 - 1 - i);
      } else {
        index = static_cast<int>(node_count - 1 - (i - node_count / 2));
      }

      if ((range > max_range_) || (range < min_range_)) {
        range = 0.0f;
      }

      const int pos = index - node_start;
      if (0 <= pos && pos < counts) {
        if (!ignore_array_.empty()) {
          const float angle =
            angle_min + pos * (angle_max - angle_min) / static_cast<double>(counts);
          for (size_t j = 0; j + 1 < ignore_array_.size(); j += 2) {
            if ((ignore_array_[j] < angle) && (angle <= ignore_array_[j + 1])) {
              range = 0.0f;
              break;
            }
          }
        }

        scan_msg.ranges[pos] = range;
        scan_msg.intensities[pos] = intensity;
      }
    }

    std::rotate(
      scan_msg.ranges.begin(),
      scan_msg.ranges.begin() + scan_msg.ranges.size() / 2,
      scan_msg.ranges.end());
    std::rotate(
      scan_msg.intensities.begin(),
      scan_msg.intensities.begin() + scan_msg.intensities.size() / 2,
      scan_msg.intensities.end());

    scan_msg.header.stamp = start;
    scan_msg.header.frame_id = frame_id_;
    scan_msg.angle_min = DEG2RAD(angle_min);
    scan_msg.angle_max = DEG2RAD(angle_max);
    scan_msg.angle_increment = (scan_msg.angle_max - scan_msg.angle_min) / static_cast<double>(counts);
    scan_msg.scan_time = scan_time;
    scan_msg.time_increment = scan_time / static_cast<double>(counts);
    scan_msg.range_min = min_range_;
    scan_msg.range_max = max_range_;

    scan_pub_->publish(scan_msg);
  }

  bool getDeviceInfo(int & samp_rate, double requested_frequency, int baudrate) {
    if (!YDlidarDriver::singleton()) {
      return false;
    }

    device_info devinfo;
    if (YDlidarDriver::singleton()->getDeviceInfo(devinfo) != RESULT_OK) {
      if (print_ == 3) {
        RCLCPP_ERROR(get_logger(), "YDLIDAR get DeviceInfo Error");
      }
      return false;
    }

    sampling_rate rate {};
    scan_frequency scan_frequency {};
    int resolved_samp_rate = 4;
    std::string model;
    float freq = 7.0f;
    int hz = 0;
    type_ = devinfo.model;
    switch (devinfo.model) {
      case 1:
        model = "F4";
        resolved_samp_rate = 4;
        freq = 7.0f;
        break;
      case 4:
        model = "S4";
        if (baudrate == 153600) {
          model = "S4Pro";
        }
        resolved_samp_rate = 4;
        freq = 7.0f;
        break;
      case 5:
        model = "G4";
        YDlidarDriver::singleton()->getSamplingRate(rate);
        switch (samp_rate) {
          case 4:
            resolved_samp_rate = 0;
            break;
          case 8:
            resolved_samp_rate = 1;
            break;
          case 9:
            resolved_samp_rate = 2;
            break;
          default:
            resolved_samp_rate = rate.rate;
            break;
        }
        while (resolved_samp_rate != rate.rate) {
          YDlidarDriver::singleton()->setSamplingRate(rate);
        }
        switch (rate.rate) {
          case 0:
            resolved_samp_rate = 4;
            break;
          case 1:
            nodes_count_ = 1440;
            each_angle_ = 0.25f;
            resolved_samp_rate = 8;
            break;
          case 2:
            nodes_count_ = 1440;
            each_angle_ = 0.25f;
            resolved_samp_rate = 9;
            break;
        }

        if (YDlidarDriver::singleton()->getScanFrequency(scan_frequency) != RESULT_OK) {
          RCLCPP_ERROR(get_logger(), "YDLIDAR get frequency Error");
          return false;
        }
        freq = scan_frequency.frequency / 100.0f;
        hz = static_cast<int>(requested_frequency - freq);
        if (hz > 0) {
          while (hz != 0) {
            YDlidarDriver::singleton()->setScanFrequencyAdd(scan_frequency);
            hz--;
          }
        } else {
          while (hz != 0) {
            YDlidarDriver::singleton()->setScanFrequencyDis(scan_frequency);
            hz++;
          }
        }
        freq = scan_frequency.frequency / 100.0f;
        break;
      case 6:
        model = "X4";
        resolved_samp_rate = 5;
        freq = 7.0f;
        break;
      case 8:
        model = "F4Pro";
        YDlidarDriver::singleton()->getSamplingRate(rate);
        switch (samp_rate) {
          case 4:
            resolved_samp_rate = 0;
            break;
          case 6:
            resolved_samp_rate = 1;
            break;
          default:
            resolved_samp_rate = rate.rate;
            break;
        }
        while (resolved_samp_rate != rate.rate) {
          YDlidarDriver::singleton()->setSamplingRate(rate);
        }
        switch (rate.rate) {
          case 0:
            resolved_samp_rate = 4;
            break;
          case 1:
            nodes_count_ = 1440;
            each_angle_ = 0.25f;
            resolved_samp_rate = 6;
            break;
        }

        if (YDlidarDriver::singleton()->getScanFrequency(scan_frequency) != RESULT_OK) {
          RCLCPP_ERROR(get_logger(), "YDLIDAR get frequency Error");
          return false;
        }
        freq = scan_frequency.frequency / 100.0f;
        hz = static_cast<int>(requested_frequency - freq);
        if (hz > 0) {
          while (hz != 0) {
            YDlidarDriver::singleton()->setScanFrequencyAdd(scan_frequency);
            hz--;
          }
        } else {
          while (hz != 0) {
            YDlidarDriver::singleton()->setScanFrequencyDis(scan_frequency);
            hz++;
          }
        }
        freq = scan_frequency.frequency / 100.0f;
        break;
      case 9:
        model = "G4C";
        resolved_samp_rate = 4;
        freq = 7.0f;
        break;
      default:
        model = "Unknown";
        break;
    }

    samp_rate = resolved_samp_rate;
    const uint16_t maxv = static_cast<uint16_t>(devinfo.firmware_version >> 8);
    const uint16_t midv = static_cast<uint16_t>(devinfo.firmware_version & 0xff) / 10;
    const uint16_t minv = static_cast<uint16_t>(devinfo.firmware_version & 0xff) % 10;

    std::printf(
      "[YDLIDAR INFO] Connection established in %s:\n"
      "Firmware version: %u.%u.%u\n"
      "Hardware version: %u\n"
      "Model: %s\n"
      "Serial: ",
      port_.c_str(),
      maxv,
      midv,
      minv,
      static_cast<uint16_t>(devinfo.hardware_version),
      model.c_str());

    for (int i = 0; i < 16; ++i) {
      std::printf("%01X", devinfo.serialnum[i] & 0xff);
    }
    std::printf("\n");
    std::printf("[YDLIDAR INFO] Current Sampling Rate : %dK\n", resolved_samp_rate);
    std::printf("[YDLIDAR INFO] Current Scan Frequency : %fHz\n", freq);

    return true;
  }

  bool getDeviceHealth() {
    if (!YDlidarDriver::singleton()) {
      return false;
    }

    device_health healthinfo {};
    const result_t op_result = YDlidarDriver::singleton()->getHealth(healthinfo);
    if (op_result == RESULT_OK) {
      std::printf(
        "[YDLIDAR INFO] YDLIDAR running correctly! The health status: %s\n",
        healthinfo.status == 0 ? "well" : "bad");

      if (healthinfo.status == 2) {
        if (print_ == 3) {
          RCLCPP_ERROR(
            get_logger(),
            "Error, YDLIDAR internal error detected. Please reboot the device to retry.");
        }
        return false;
      }
      return true;
    }

    if (print_ == 3) {
      RCLCPP_ERROR(get_logger(), "Error, cannot retrieve YDLIDAR health code: %x", op_result);
    }
    return false;
  }

  bool initializeDriver() {
    correction_factor_ =
      -range_error_ / ((baseline_ * baseline_) + (range_at_error_ * range_at_error_));

    if (ignore_array_.size() % 2 != 0) {
      RCLCPP_ERROR(get_logger(), "ignore array is odd need be even");
    }

    for (double ignore_angle : ignore_array_) {
      if (ignore_angle < -180.0 || ignore_angle > 180.0) {
        RCLCPP_ERROR(get_logger(), "ignore array should be between -180 and 180");
      }
    }

    if (frequency_ < 5.0) {
      frequency_ = 7.0;
    }
    if (frequency_ > 12.0) {
      frequency_ = 12.0;
    }
    if (angle_max_ < angle_min_) {
      std::swap(angle_max_, angle_min_);
    }

    std::map<int, bool> checkmodel;
    checkmodel.insert(std::make_pair(115200, false));
    checkmodel.insert(std::make_pair(128000, false));
    checkmodel.insert(std::make_pair(153600, false));
    checkmodel.insert(std::make_pair(230400, false));

    std::printf("[YDLIDAR INFO] Current ROS Driver Version: %s\n", ROSVerision);

    YDlidarDriver::initDriver();
    if (!YDlidarDriver::singleton()) {
      RCLCPP_ERROR(get_logger(), "YDLIDAR Create Driver fail, exit");
      return false;
    }

    std::printf(
      "[YDLIDAR INFO] Current SDK Version: %s\n",
      YDlidarDriver::singleton()->getSDKVersion().c_str());

    while (rclcpp::ok()) {
      result_t op_result = YDlidarDriver::singleton()->connect(port_.c_str(), static_cast<uint32_t>(baudrate_));
      if (op_result != RESULT_OK) {
        int seconds = 0;
        while (seconds <= DELAY_SECONDS && flag_) {
          std::this_thread::sleep_for(std::chrono::seconds(2));
          seconds += 2;
          YDlidarDriver::singleton()->disconnect();
          op_result = YDlidarDriver::singleton()->connect(port_.c_str(), static_cast<uint32_t>(baudrate_));
          std::printf(
            "[YDLIDAR INFO] Try to connect the port %s again  after %d s .\n",
            port_.c_str(),
            seconds);
          if (op_result == RESULT_OK) {
            break;
          }
        }

        if (seconds > DELAY_SECONDS) {
          RCLCPP_ERROR(
            get_logger(),
            "YDLIDAR Cannot bind to the specified serial port %s",
            port_.c_str());
          return false;
        }
      }

      const bool ret = getDeviceHealth();
      if (!getDeviceInfo(samp_rate_, frequency_, baudrate_) && !ret) {
        checkmodel[baudrate_] = true;
        bool switched = false;
        for (const auto & entry : checkmodel) {
          if (entry.second) {
            continue;
          }
          print_++;
          YDlidarDriver::singleton()->disconnect();
          YDlidarDriver::done();
          YDlidarDriver::initDriver();
          if (!YDlidarDriver::singleton()) {
            RCLCPP_ERROR(get_logger(), "YDLIDAR Create Driver fail, exit");
            return false;
          }
          baudrate_ = entry.first;
          switched = true;
          break;
        }

        if (switched) {
          continue;
        }

        RCLCPP_ERROR(get_logger(), "[YDLIDAR ERROR] Unsupported lidar");
        return false;
      }
      break;
    }

    std::printf(
      "[YDLIDAR INFO] Connected to YDLIDAR on port %s at %d \n",
      port_.c_str(),
      baudrate_);
    print_ = 0;

    bool intensities = false;
    if (type_ == 4 && baudrate_ == 153600) {
      intensities = true;
    }

    YDlidarDriver::singleton()->setIntensities(intensities);
    if (intensities) {
      scan_exposure exposure {};
      int cnt = 0;
      while ((YDlidarDriver::singleton()->setLowExposure(exposure) == RESULT_OK) && (cnt < 3)) {
        if (exposure.exposure != low_exposure_) {
          RCLCPP_INFO(get_logger(), "set EXPOSURE MODEL SUCCESS!!!");
          break;
        }
        cnt++;
      }
      if (cnt >= 3) {
        RCLCPP_ERROR(get_logger(), "set LOW EXPOSURE MODEL FALIED!!!");
      }
    }

    if (type_ == 5 || type_ == 8 || type_ == 9) {
      scan_heart_beat beat {};
      if (type_ != 8) {
        reversion_ = true;
      }

      result_t ans = YDlidarDriver::singleton()->setScanHeartbeat(beat);
      if (heartbeat_) {
        if (beat.enable && ans == RESULT_OK) {
          ans = YDlidarDriver::singleton()->setScanHeartbeat(beat);
        }
        if (!beat.enable && ans == RESULT_OK) {
          YDlidarDriver::singleton()->setHeartBeat(true);
        }
      } else {
        if (!beat.enable && ans == RESULT_OK) {
          ans = YDlidarDriver::singleton()->setScanHeartbeat(beat);
        }
        if (beat.enable && ans == RESULT_OK) {
          YDlidarDriver::singleton()->setHeartBeat(false);
        }
      }

      if (frequency_ < 7.0 && samp_rate_ > 6) {
        nodes_count_ = 1600;
      } else if (frequency_ < 6.0 && samp_rate_ == 9) {
        nodes_count_ = 1800;
      }
    }

    result_t ans = YDlidarDriver::singleton()->startScan();
    if (ans != RESULT_OK) {
      ans = YDlidarDriver::singleton()->startScan();
      if (ans != RESULT_OK) {
        RCLCPP_ERROR(get_logger(), "start YDLIDAR is failed! Exit!! ......");
        return false;
      }
    }

    return true;
  }

  void shutdownDriver() {
    if (YDlidarDriver::singleton()) {
      YDlidarDriver::singleton()->disconnect();
      YDlidarDriver::done();
      if (initialized_) {
        RCLCPP_INFO(get_logger(), "Now YDLIDAR is stopping .......");
      }
      initialized_ = false;
    }
  }

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;

  bool flag_;
  int nodes_count_;
  float each_angle_;
  int type_;
  int print_;
  bool initialized_;

  std::string port_;
  int baudrate_;
  std::string frame_id_;
  bool angle_fixed_;
  bool low_exposure_;
  bool reversion_;
  bool resolution_fixed_;
  bool heartbeat_;
  double angle_max_;
  double angle_min_;
  int samp_rate_;
  std::vector<double> ignore_array_;
  std::string ignore_array_string_;
  double max_range_;
  double min_range_;
  double frequency_;
  double range_error_;
  double range_at_error_;
  double baseline_;
  double correction_factor_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<YDLidarNode>();
  const int rc = node->run();
  rclcpp::shutdown();
  return rc;
}

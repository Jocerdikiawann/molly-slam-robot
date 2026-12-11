#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2_ros/transform_broadcaster.hpp>

#include "robot_hardware/odometry.hpp"
#include "robot_hardware/serial_transport.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

class Esp32BridgeNode : public rclcpp::Node {
public:
  Esp32BridgeNode() : Node("esp32_bridge_node"), odometry_(0.03, 0.20) {

    // params
    this->declare_parameter<std::string>("port", "/dev/ttyUSB0");

    this->declare_parameter<int>("baudrate", 115200);

    this->declare_parameter<double>("wheel_radius", 0.03);

    this->declare_parameter<double>("wheel_base", 0.20);

    const auto port = this->get_parameter("port").as_string();

    const auto baudrate = this->get_parameter("baudrate").as_int();

    const auto radius = this->get_parameter("wheel_radius").as_double();

    const auto base = this->get_parameter("wheel_base").as_double();

    // reconstruct odometry using configured geometry
    odometry_ = DifferentialOdometry(radius, base);

    // ROS publishers
    imu_pub_ =
        this->create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw", 20);

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 20);

    // ROS subscriber
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&Esp32BridgeNode::cmdVelCallback, this,
                  std::placeholders::_1));

    // TF broadcaster
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Serial
    if (!serial_.openPort(port, baudrate)) {
      RCLCPP_ERROR(get_logger(), "Cannot open serial port: %s", port.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Connected to ESP32: %s @ %d", port.c_str(),
                  baudrate);
    }

    // Serial polling
    timer_ =
        this->create_wall_timer(std::chrono::milliseconds(10),
                                std::bind(&Esp32BridgeNode::readSerial, this));
  }

private:
  // expected format:
  // DATA,ax,ay,az,gx,gy,gz,left_rpm,right_rpm
  bool parseData(const std::string &line, std::array<double, 8> &values) {
    std::stringstream stream(line);

    std::string field;
    std::vector<std::string> fields;

    while (std::getline(stream, field, ',')) {
      fields.push_back(field);
    }

    if (fields.size() != 9 || fields[0] != "DATA") {
      return false;
    }

    for (std::size_t i = 0; i < values.size(); ++i) {
      char *end = nullptr;

      const char *begin = fields[i + 1].c_str();

      const double value = std::strtod(begin, &end);

      if (end == begin || *end != '\0' || !std::isfinite(value)) {
        return false;
      }

      values[i] = value;
    }

    return true;
  }

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!serial_.isOpen()) {
      return;
    }

    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
      RCLCPP_WARN(get_logger(), "Ignoring non-finite cmd_vel");
      return;
    }

    char command[96];

    const int length = std::snprintf(command, sizeof(command), "CMD,%.5f,%.5f",
                                     msg->linear.x, msg->angular.z);

    if (length <= 0 || static_cast<std::size_t>(length) >= sizeof(command)) {
      return;
    }

    if (!serial_.writeLine(command)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Failed to write command to ESP32");
    }
  }

  void readSerial() {
    const auto lines = serial_.readLines();

    for (const auto &line : lines) {
      processLine(line);
    }
  }

  void processLine(const std::string &line) {
    std::array<double, 8> data{};

    if (!parseData(line, data)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                           "Serial RX (not valid DATA): [%s]", line.c_str());
      return;
    }

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                         "Valid ESP32 DATA received");

    if (!parseData(line, data)) {
      // ignore DBG, startup messages and malformed data
      return;
    }

    const double ax = data[0];
    const double ay = data[1];
    const double az = data[2];

    const double gx = data[3];
    const double gy = data[4];
    const double gz = data[5];

    const double left_rpm = data[6];
    const double right_rpm = data[7];

    const auto stamp = this->now();

    // 1. publish IMU independently from odometry timing
    sensor_msgs::msg::Imu imu_msg;

    imu_msg.header.stamp = stamp;
    imu_msg.header.frame_id = "imu_link";

    imu_msg.linear_acceleration.x = ax;
    imu_msg.linear_acceleration.y = ay;
    imu_msg.linear_acceleration.z = az;

    imu_msg.angular_velocity.x = gx;
    imu_msg.angular_velocity.y = gy;
    imu_msg.angular_velocity.z = gz;

    // orientation is not estimated by the ESP32 firmware
    imu_msg.orientation_covariance[0] = -1.0;

    // initial placeholder covariance
    // replace with measured sensor noise later
    imu_msg.linear_acceleration_covariance[0] = 0.04;
    imu_msg.linear_acceleration_covariance[4] = 0.04;
    imu_msg.linear_acceleration_covariance[8] = 0.04;

    imu_msg.angular_velocity_covariance[0] = 0.02;
    imu_msg.angular_velocity_covariance[4] = 0.02;
    imu_msg.angular_velocity_covariance[8] = 0.02;

    imu_pub_->publish(imu_msg);

    // 2. calculate odometry dt
    if (!has_previous_sample_) {
      last_data_time_ = stamp;
      has_previous_sample_ = true;

      publishOdometry(stamp);
      return;
    }

    const double dt = (stamp - last_data_time_).seconds();

    last_data_time_ = stamp;

    // 3. integrate wheel odometry
    if (!odometry_.update(left_rpm, right_rpm, dt)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Skipping invalid odometry interval: dt=%.4f", dt);
      return;
    }

    publishOdometry(stamp);
  }

  void publishOdometry(const rclcpp::Time &stamp) {
    const auto &state = odometry_.state();

    // odometry message
    nav_msgs::msg::Odometry odom_msg;

    odom_msg.header.stamp = stamp;
    odom_msg.header.frame_id = "odom";
    odom_msg.child_frame_id = "base_link";

    odom_msg.pose.pose.position.x = state.x;
    odom_msg.pose.pose.position.y = state.y;
    odom_msg.pose.pose.position.z = 0.0;

    odom_msg.pose.pose.orientation.z = std::sin(state.heading / 2.0);

    odom_msg.pose.pose.orientation.w = std::cos(state.heading / 2.0);

    odom_msg.twist.twist.linear.x = state.linear_velocity;

    odom_msg.twist.twist.angular.z = state.angular_velocity;

    // initial covariance estimates, not calibrated yet
    // TODO: Update soon
    odom_msg.pose.covariance[0] = 0.02;
    odom_msg.pose.covariance[7] = 0.02;
    odom_msg.pose.covariance[14] = 1e6;
    odom_msg.pose.covariance[21] = 1e6;
    odom_msg.pose.covariance[28] = 1e6;
    odom_msg.pose.covariance[35] = 0.05;

    odom_msg.twist.covariance[0] = 0.02;
    odom_msg.twist.covariance[7] = 0.02;
    odom_msg.twist.covariance[14] = 1e6;
    odom_msg.twist.covariance[21] = 1e6;
    odom_msg.twist.covariance[28] = 1e6;
    odom_msg.twist.covariance[35] = 0.05;

    odom_pub_->publish(odom_msg);

    // TF: odom -> base_link
    geometry_msgs::msg::TransformStamped transform;

    transform.header.stamp = stamp;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";

    transform.transform.translation.x = state.x;
    transform.transform.translation.y = state.y;
    transform.transform.translation.z = 0.0;

    transform.transform.rotation.z = std::sin(state.heading / 2.0);

    transform.transform.rotation.w = std::cos(state.heading / 2.0);

    tf_broadcaster_->sendTransform(transform);
  }

  SerialTransport serial_;
  DifferentialOdometry odometry_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;

  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Time last_data_time_{0, 0, RCL_ROS_TIME};
  bool has_previous_sample_ = false;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  rclcpp::spin(std::make_shared<Esp32BridgeNode>());

  rclcpp::shutdown();

  return 0;
}

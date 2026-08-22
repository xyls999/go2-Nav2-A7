#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>
#include <unordered_map>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{
double stamp_seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + 1.0e-9 * stamp.nanosec;
}

struct Point3
{
  float x;
  float y;
  float z;
};

struct TimedCloud
{
  double stamp;
  std::vector<Point3> odom_points;
};

Point3 inverse_rotate(
  float x, float y, float z, const geometry_msgs::msg::Quaternion & q_msg)
{
  // Rotate with conjugate(q), mapping raw odom coordinates into base_link.
  const double norm = std::sqrt(
    q_msg.x * q_msg.x + q_msg.y * q_msg.y +
    q_msg.z * q_msg.z + q_msg.w * q_msg.w);
  const double qx = -q_msg.x / norm;
  const double qy = -q_msg.y / norm;
  const double qz = -q_msg.z / norm;
  const double qw = q_msg.w / norm;
  const double tx = 2.0 * (qy * z - qz * y);
  const double ty = 2.0 * (qz * x - qx * z);
  const double tz = 2.0 * (qx * y - qy * x);
  return Point3{
    static_cast<float>(x + qw * tx + qy * tz - qz * ty),
    static_cast<float>(y + qw * ty + qz * tx - qx * tz),
    static_cast<float>(z + qw * tz + qx * ty - qy * tx)};
}
}  // namespace

class DeskewedCloudProcessor : public rclcpp::Node
{
public:
  DeskewedCloudProcessor()
  : Node("cloud_accumulations")
  {
    auto output_qos = rclcpp::SensorDataQoS();
    output_qos.reliable();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud", output_qos);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/utlidar/robot_odom", rclcpp::SensorDataQoS(),
      std::bind(&DeskewedCloudProcessor::odom_callback, this, std::placeholders::_1));
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/utlidar/cloud_deskewed", rclcpp::SensorDataQoS(),
      std::bind(&DeskewedCloudProcessor::cloud_callback, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(),
      "Using motion-compensated /utlidar/cloud_deskewed with time-matched raw LIO pose");
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    odom_history_.push_back(*msg);
    while (odom_history_.size() > 100) odom_history_.pop_front();
  }

  bool closest_odom(
    const builtin_interfaces::msg::Time & stamp, nav_msgs::msg::Odometry & result,
    double & time_error)
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (odom_history_.empty()) return false;
    const double cloud_time = stamp_seconds(stamp);
    time_error = std::numeric_limits<double>::max();
    for (const auto & odom : odom_history_) {
      const double error = std::abs(stamp_seconds(odom.header.stamp) - cloud_time);
      if (error < time_error) {
        time_error = error;
        result = odom;
      }
    }
    return true;
  }

  Point3 to_lidar(
    float x, float y, float z, const geometry_msgs::msg::Pose & pose) const
  {
    Point3 base = inverse_rotate(
      x - static_cast<float>(pose.position.x),
      y - static_cast<float>(pose.position.y),
      z - static_cast<float>(pose.position.z), pose.orientation);
    // Physical fixed transform base_link -> utlidar_lidar.
    base.x -= 0.22f;
    base.z -= 0.43f;
    return base;
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    nav_msgs::msg::Odometry odom;
    double time_error = 0.0;
    if (!closest_odom(msg->header.stamp, odom, time_error)) return;
    if (time_error > 0.12) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Skipping deskewed cloud: nearest LIO pose is %.3f s away", time_error);
      return;
    }

    size_t x_offset = 0, y_offset = 0, z_offset = 0;
    bool has_x = false, has_y = false, has_z = false;
    for (const auto & field : msg->fields) {
      if (field.name == "x") {x_offset = field.offset; has_x = true;}
      if (field.name == "y") {y_offset = field.offset; has_y = true;}
      if (field.name == "z") {z_offset = field.offset; has_z = true;}
    }
    if (!has_x || !has_y || !has_z) return;

    // Estimate the dominant floor plane in the motion-compensated lidar frame.
    constexpr float min_z = -1.20f;
    constexpr float bin_step = 0.025f;
    constexpr size_t bins = 48;
    std::array<size_t, bins> histogram{};
    for (size_t i = 0; i < msg->width * msg->height; ++i) {
      const size_t base = i * msg->point_step;
      float x, y, z;
      std::memcpy(&x, &msg->data[base + x_offset], sizeof(float));
      std::memcpy(&y, &msg->data[base + y_offset], sizeof(float));
      std::memcpy(&z, &msg->data[base + z_offset], sizeof(float));
      const Point3 p = to_lidar(x, y, z, odom.pose.pose);
      const float range = std::hypot(p.x, p.y);
      if (std::isfinite(p.z) && range >= 0.10f && range <= 3.0f &&
          p.z >= min_z && p.z < min_z + bin_step * bins) {
        histogram[static_cast<size_t>((p.z - min_z) / bin_step)]++;
      }
    }
    const auto floor_it = std::max_element(histogram.begin(), histogram.end());
    const size_t floor_bin = static_cast<size_t>(floor_it - histogram.begin());
    if (*floor_it >= 10) {
      const float measured = min_z + (static_cast<float>(floor_bin) + 0.5f) * bin_step;
      if (!has_floor_) {
        floor_z_ = measured;
        has_floor_ = true;
      } else {
        floor_z_ = 0.85f * floor_z_ + 0.15f * measured;
      }
    }
    if (!has_floor_) return;

    TimedCloud current_cloud;
    current_cloud.stamp = stamp_seconds(msg->header.stamp);
    current_cloud.odom_points.reserve(msg->width * msg->height);
    for (size_t i = 0; i < msg->width * msg->height; ++i) {
      const size_t source = i * msg->point_step;
      float x, y, z;
      std::memcpy(&x, &msg->data[source + x_offset], sizeof(float));
      std::memcpy(&y, &msg->data[source + y_offset], sizeof(float));
      std::memcpy(&z, &msg->data[source + z_offset], sizeof(float));
      const Point3 p = to_lidar(x, y, z, odom.pose.pose);
      const float range = std::hypot(p.x, p.y);
      if (!std::isfinite(range) || !std::isfinite(p.z) || range < 0.10f ||
          // A 5 cm floor margin admitted rough-floor/grazing returns which
          // became large 2D costmap blobs. Posts and walls still have ample
          // returns above 12 cm, so use a safer ground rejection margin.
          p.z < floor_z_ + 0.15f || p.z > 0.80f) {
        continue;
      }
      // cloud_deskewed is already expressed in the lidar LIO odom frame.
      // Keep that fixed-frame coordinate so several sparse sweeps can be
      // combined without drawing motion trails when the robot moves.
      current_cloud.odom_points.push_back(Point3{x, y, z});
    }
    cloud_history_.push_back(std::move(current_cloud));
    while (!cloud_history_.empty() &&
      (cloud_history_.size() > 1 ||
      cloud_history_.back().stamp - cloud_history_.front().stamp > 0.10))
    {
      cloud_history_.pop_front();
    }

    sensor_msgs::msg::PointCloud2 output = *msg;
    // The Unitree lidar messages use the robot's own clock, while the ROS 2
    // navigation stack and TF tree on this machine use system time.  The raw
    // timestamps are still used above to match the cloud with robot_odom, but
    // publishing that old time makes costmap/AMCL drop every scan because no
    // transform exists on that time axis.  At this point the cloud is already
    // motion-compensated and expressed in the current lidar frame, so stamp it
    // on the local ROS clock for downstream TF consumers.
    output.header.stamp = this->now();
    output.header.frame_id = "utlidar_lidar";
    output.height = 1;
    output.width = 0;
    output.row_step = 0;
    output.data.clear();
    output.is_dense = false;
    std::vector<Point3> candidates;
    for (const auto & stored_cloud : cloud_history_) {
      for (const auto & odom_point : stored_cloud.odom_points) {
      const Point3 p = to_lidar(
        odom_point.x, odom_point.y, odom_point.z, odom.pose.pose);
      const float range = std::hypot(p.x, p.y);
      if (!std::isfinite(range) || !std::isfinite(p.z) || range < 0.10f ||
          p.z < -0.75f || p.z > 0.80f) {
        continue;
      }
      candidates.push_back(p);
      }
    }

    // A real post/wall produces several neighboring 3D returns, while cover
    // dirt, multipath and grazing-ground errors are mostly isolated. Require
    // local spatial support before collapsing the cloud to a 2D LaserScan.
    constexpr float voxel = 0.08f;
    auto voxel_key = [](int x, int y) -> int64_t {
        return static_cast<int64_t>(
          (static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32) |
          static_cast<uint32_t>(y));
      };
    std::unordered_map<int64_t, unsigned int> density;
    for (const auto & p : candidates) {
      const int ix = static_cast<int>(std::floor(p.x / voxel));
      const int iy = static_cast<int>(std::floor(p.y / voxel));
      density[voxel_key(ix, iy)]++;
    }
    for (const auto & p : candidates) {
      const int ix = static_cast<int>(std::floor(p.x / voxel));
      const int iy = static_cast<int>(std::floor(p.y / voxel));
      unsigned int support = 0;
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          const auto found = density.find(voxel_key(ix + dx, iy + dy));
          if (found != density.end()) support += found->second;
        }
      }
      const float range = std::hypot(p.x, p.y);
      const unsigned int required_support = range < 0.40f ? 2u : 3u;
      if (support < required_support) continue;
      const size_t destination = output.data.size();
      output.data.resize(destination + output.point_step, 0);
      std::memcpy(&output.data[destination + x_offset], &p.x, sizeof(float));
      std::memcpy(&output.data[destination + y_offset], &p.y, sizeof(float));
      std::memcpy(&output.data[destination + z_offset], &p.z, sizeof(float));
      output.width++;
    }
    output.row_step = output.width * output.point_step;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "deskew filter: floor=%.3f current=%zu candidates=%zu supported=%u sweeps=%zu pose_dt=%.3f",
      floor_z_, cloud_history_.back().odom_points.size(), candidates.size(), output.width,
      cloud_history_.size(), time_error);
    publisher_->publish(output);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  std::mutex odom_mutex_;
  std::deque<nav_msgs::msg::Odometry> odom_history_;
  std::deque<TimedCloud> cloud_history_;
  float floor_z_{-0.70f};
  bool has_floor_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DeskewedCloudProcessor>());
  rclcpp::shutdown();
  return 0;
}

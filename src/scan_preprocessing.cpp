#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

class ScanPreprocessingNode : public rclcpp::Node
{
public:
  ScanPreprocessingNode()
  : Node("scan_preprocessing")
  {
    // ---- Parameters ----
    input_scan_topic_ = this->declare_parameter<std::string>("input_scan_topic", "/scan");
    input_odom_topic_ = this->declare_parameter<std::string>("input_odom_topic", "/odom");
    output_scan_topic_ = this->declare_parameter<std::string>("output_scan_topic", "/scan/filtered");

    min_range_ = this->declare_parameter<double>("min_range", 0.05);
    max_range_ = this->declare_parameter<double>("max_range", 30.0);

    // angle crop (rad). If disabled, pass-through full scan angles.
    enable_angle_crop_ = this->declare_parameter<bool>("enable_angle_crop", false);
    crop_angle_min_ = this->declare_parameter<double>("crop_angle_min", -M_PI);
    crop_angle_max_ = this->declare_parameter<double>("crop_angle_max",  M_PI);

    // downsample: keep every N-th beam (1 = no downsample)
    downsample_step_ = this->declare_parameter<int>("downsample_step", 1);

    // invalid handling
    // - if true: invalid/filtered-out beams become max_range (common for some stacks)
    // - if false: invalid/filtered-out beams become NaN
    replace_invalid_with_max_ = this->declare_parameter<bool>("replace_invalid_with_max", true);

    // Whether to require odom before publishing scan (some pipelines want synchronized gating)
    require_odom_ = this->declare_parameter<bool>("require_odom", false);

    // ---- Subscribers / Publisher ----
    // QoS: LaserScan often uses SensorDataQoS
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      input_scan_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&ScanPreprocessingNode::scanCallback, this, std::placeholders::_1)
    );

    // Odometry can be reliable; keep last
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      input_odom_topic_,
      rclcpp::QoS(rclcpp::KeepLast(20)).reliable(),
      std::bind(&ScanPreprocessingNode::odomCallback, this, std::placeholders::_1)
    );

    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      output_scan_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)).best_effort()
    );

    RCLCPP_INFO(this->get_logger(),
      "scan_preprocessing ready. scan: %s, odom: %s -> %s",
      input_scan_topic_.c_str(), input_odom_topic_.c_str(), output_scan_topic_.c_str());
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(odom_mtx_);
    last_odom_ = *msg;
    last_odom_stamp_ = msg->header.stamp;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    // If user wants odom gating, ensure we have odom once.
    if (require_odom_) {
      std::lock_guard<std::mutex> lk(odom_mtx_);
      if (!last_odom_stamp_.has_value()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "require_odom=true but odom not received yet. skip scan.");
        return;
      }
    }

    if (downsample_step_ < 1) downsample_step_ = 1;

    // Precompute crop indices if enabled.
    int start_idx = 0;
    int end_idx = static_cast<int>(scan->ranges.size()) - 1;

    if (enable_angle_crop_) {
      // Clamp requested crop within scan angle range.
      const double req_min = std::max(crop_angle_min_, static_cast<double>(scan->angle_min));
      const double req_max = std::min(crop_angle_max_, static_cast<double>(scan->angle_max));
      if (req_min >= req_max) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Angle crop invalid (min>=max) after clamp. Publishing empty scan.");
        sensor_msgs::msg::LaserScan out = *scan;
        out.ranges.clear();
        out.intensities.clear();
        scan_pub_->publish(out);
        return;
      }

      // Convert angle to index
      start_idx = angleToIndex(req_min, scan->angle_min, scan->angle_increment, scan->ranges.size());
      end_idx   = angleToIndex(req_max, scan->angle_min, scan->angle_increment, scan->ranges.size());
      start_idx = std::clamp(start_idx, 0, static_cast<int>(scan->ranges.size()) - 1);
      end_idx   = std::clamp(end_idx, 0, static_cast<int>(scan->ranges.size()) - 1);
      if (start_idx > end_idx) std::swap(start_idx, end_idx);
    }

    sensor_msgs::msg::LaserScan out;
    out.header = scan->header;
    out.range_min = static_cast<float>(min_range_);
    out.range_max = static_cast<float>(max_range_);
    out.time_increment = scan->time_increment;
    out.scan_time = scan->scan_time;

    // Update output angles based on cropping + downsample
    // We will rebuild with new angle_min/max/increment
    const int total_in = static_cast<int>(scan->ranges.size());
    if (total_in == 0) return;

    const int cropped_len = end_idx - start_idx + 1;
    const int out_len = (cropped_len + downsample_step_ - 1) / downsample_step_;

    out.ranges.resize(out_len);
    if (!scan->intensities.empty()) out.intensities.resize(out_len);

    const double in_angle_min = scan->angle_min + start_idx * scan->angle_increment;
    out.angle_min = static_cast<float>(in_angle_min);
    out.angle_increment = static_cast<float>(scan->angle_increment * downsample_step_);
    out.angle_max = static_cast<float>(in_angle_min + (out_len - 1) * out.angle_increment);

    const float invalid_value = replace_invalid_with_max_
      ? static_cast<float>(max_range_)
      : std::numeric_limits<float>::quiet_NaN();

    int out_i = 0;
    for (int i = start_idx; i <= end_idx; i += downsample_step_) {
      float r = scan->ranges[i];

      // 1) NaN/Inf check
      if (!std::isfinite(r)) {
        out.ranges[out_i] = invalid_value;
        if (!out.intensities.empty()) out.intensities[out_i] = scan->intensities[i];
        out_i++;
        continue;
      }

      // 2) range filter
      if (r < static_cast<float>(min_range_) || r > static_cast<float>(max_range_)) {
        out.ranges[out_i] = invalid_value;
        if (!out.intensities.empty()) out.intensities[out_i] = scan->intensities[i];
        out_i++;
        continue;
      }

      // pass
      out.ranges[out_i] = r;
      if (!out.intensities.empty()) out.intensities[out_i] = scan->intensities[i];
      out_i++;
    }

    // Safety: out_i may be slightly less due to loop (should match out_len)
    if (out_i != out_len) {
      out.ranges.resize(out_i);
      if (!out.intensities.empty()) out.intensities.resize(out_i);
      out.angle_max = static_cast<float>(out.angle_min + (out_i - 1) * out.angle_increment);
    }

    scan_pub_->publish(out);
  }

  static int angleToIndex(double angle, double angle_min, double angle_inc, size_t n)
  {
    if (n == 0) return 0;
    const double idx_f = (angle - angle_min) / angle_inc;
    int idx = static_cast<int>(std::round(idx_f));
    return idx;
  }

private:
  // Topics
  std::string input_scan_topic_;
  std::string input_odom_topic_;
  std::string output_scan_topic_;

  // Params
  double min_range_;
  double max_range_;

  bool enable_angle_crop_;
  double crop_angle_min_;
  double crop_angle_max_;

  int downsample_step_;
  bool replace_invalid_with_max_;
  bool require_odom_;

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;

  // Odom cache (현재 코드에서는 gating 용도; 필요하면 여기서 자세/속도 사용해서 추가 로직 넣으면 됨)
  std::mutex odom_mtx_;
  nav_msgs::msg::Odometry last_odom_;
  std::optional<rclcpp::Time> last_odom_stamp_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ScanPreprocessingNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

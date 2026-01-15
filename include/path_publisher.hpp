#ifndef PATH_PUBLISHER_HPP
#define PATH_PUBLISHER_HPP

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <array>
#include <memory>
#include <cmath>

#include "path_repository.hpp"

using path_storage::PathRepository;
using path_storage::PathPoint;
using path_storage::Config;

/**
 * @brief PathPublisher - RViz에 경로를 시각화하는 ROS 2 노드
 *
 * path_repository의 center/left/right 경로 데이터를 읽어
 * visualization_msgs::msg::MarkerArray로 퍼블리시한다.
 *
 * 기능:
 * - centerline: 중심 경로 (LINE_STRIP)
 * - left bound: 좌측 경계 경로 (LINE_STRIP)
 * - right bound: 우측 경계 경로 (LINE_STRIP)
 * - optional POINTS marker for debugging
 *
 * 설계 원칙:
 * - path_repository의 데이터는 읽기 전용
 * - 동적 할당 최소화: marker 메시지를 멤버에 캐시
 * - 주기 퍼블리시: 1 Hz (정적 경로)
 * - 고정 marker id/ns로 RViz 안정성 보장
 */
class PathPublisher : public rclcpp::Node {
 public:
  explicit PathPublisher(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~PathPublisher() override = default;

 private:
  // Core members
  PathRepository repo_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;

  // Cached marker array for efficient republishing
  visualization_msgs::msg::MarkerArray cached_marker_array_;
  bool is_initialized_;

  // ROS parameters
  std::string frame_id_;
  std::string marker_topic_;
  double publish_rate_hz_;
  float line_width_;
  float z_offset_;

  bool enable_center_;
  bool enable_left_;
  bool enable_right_;
  bool enable_points_debug_;
  bool use_boundary_points_;

  std::string ns_center_;
  std::string ns_left_;
  std::string ns_right_;
  std::string ns_points_;

  std::array<float, 4> center_rgba_;
  std::array<float, 4> left_rgba_;
  std::array<float, 4> right_rgba_;
  std::array<float, 4> points_rgba_;

  // Methods
  void initializeParameters();
  void initializeRepository();
  void publishTimerCallback();

  void createMarkerArray();

  visualization_msgs::msg::Marker createLineMarker(
      const std::string& ns,
      int id,
      const std::array<float, 4>& rgba,
      const std::vector<geometry_msgs::msg::Point>& points);

  visualization_msgs::msg::Marker createPointsMarker(
      const std::vector<geometry_msgs::msg::Point>& points);

  void fillCenterlinePoints(std::vector<geometry_msgs::msg::Point>& points);
  void fillLeftBoundaryPoints(std::vector<geometry_msgs::msg::Point>& points);
  void fillRightBoundaryPoints(std::vector<geometry_msgs::msg::Point>& points);
  void fillDebugPoints(std::vector<geometry_msgs::msg::Point>& points);

  std_msgs::msg::ColorRGBA toColorRGBA(const std::array<float, 4>& rgba);
};

#endif  // PATH_PUBLISHER_HPP

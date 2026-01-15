#include "path_publisher.hpp"
#include "path_repository.hpp"
#include <iostream>
#include <iomanip>
#include <cmath>

using path_storage::PathRepository;
using path_storage::PathPoint;
using path_storage::Config;

PathPublisher::PathPublisher(const rclcpp::NodeOptions& options)
    : rclcpp::Node("path_publisher", options),
      is_initialized_(false) {
  RCLCPP_INFO(get_logger(), "PathPublisher initializing...");

  try {
    // Initialize parameters first
    initializeParameters();

    // Initialize repository
    initializeRepository();

    // Create publisher
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        marker_topic_, rclcpp::QoS(10).transient_local());

    RCLCPP_INFO(get_logger(), "Publisher created on topic: %s", marker_topic_.c_str());

    // Create marker array from loaded repository
    createMarkerArray();
    is_initialized_ = true;

    // Create and start timer for periodic publishing
    auto period = std::chrono::milliseconds(
        static_cast<int64_t>(1000.0 / publish_rate_hz_));
    publish_timer_ = create_wall_timer(
        period, std::bind(&PathPublisher::publishTimerCallback, this));

    RCLCPP_INFO(get_logger(), "PathPublisher initialized successfully");
    RCLCPP_INFO(get_logger(), "  Frame ID: %s", frame_id_.c_str());
    RCLCPP_INFO(get_logger(), "  Publish rate: %.1f Hz", publish_rate_hz_);
    RCLCPP_INFO(get_logger(), "  Line width: %.3f m", line_width_);
    RCLCPP_INFO(get_logger(), "  Points stored: %zu", repo_.size());

  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Failed to initialize PathPublisher: %s", e.what());
    throw;
  }
}

void PathPublisher::initializeParameters() {
  // Frame and topic parameters
  declare_parameter<std::string>("frame_id", "map");
  frame_id_ = get_parameter("frame_id").as_string();

  declare_parameter<std::string>("marker_topic", "/path_markers");
  marker_topic_ = get_parameter("marker_topic").as_string();

  declare_parameter<double>("publish_rate_hz", 1.0);
  publish_rate_hz_ = get_parameter("publish_rate_hz").as_double();

  declare_parameter<float>("line_width", 0.08f);
  line_width_ = get_parameter("line_width").as_double();

  declare_parameter<float>("z_offset", 0.0f);
  z_offset_ = get_parameter("z_offset").as_double();

  // Enable flags
  declare_parameter<bool>("enable_center", true);
  enable_center_ = get_parameter("enable_center").as_bool();

  declare_parameter<bool>("enable_left", true);
  enable_left_ = get_parameter("enable_left").as_bool();

  declare_parameter<bool>("enable_right", true);
  enable_right_ = get_parameter("enable_right").as_bool();

  declare_parameter<bool>("enable_points_debug", false);
  enable_points_debug_ = get_parameter("enable_points_debug").as_bool();

  declare_parameter<bool>("use_boundary_points", true);
  use_boundary_points_ = get_parameter("use_boundary_points").as_bool();

  // Namespace parameters
  declare_parameter<std::string>("ns_center", "center");
  ns_center_ = get_parameter("ns_center").as_string();

  declare_parameter<std::string>("ns_left", "left");
  ns_left_ = get_parameter("ns_left").as_string();

  declare_parameter<std::string>("ns_right", "right");
  ns_right_ = get_parameter("ns_right").as_string();

  declare_parameter<std::string>("ns_points", "debug_points");
  ns_points_ = get_parameter("ns_points").as_string();

  // Color parameters (RGBA: R, G, B, A)
  declare_parameter<std::vector<double>>("center_rgba", std::vector<double>{0.0, 1.0, 0.0, 1.0});
  {
    auto rgba = get_parameter("center_rgba").as_double_array();
    for (size_t i = 0; i < 4 && i < rgba.size(); ++i) {
      center_rgba_[i] = static_cast<float>(rgba[i]);
    }
  }

  declare_parameter<std::vector<double>>("left_rgba", std::vector<double>{0.0, 0.0, 1.0, 1.0});
  {
    auto rgba = get_parameter("left_rgba").as_double_array();
    for (size_t i = 0; i < 4 && i < rgba.size(); ++i) {
      left_rgba_[i] = static_cast<float>(rgba[i]);
    }
  }

  declare_parameter<std::vector<double>>("right_rgba", std::vector<double>{1.0, 0.0, 0.0, 1.0});
  {
    auto rgba = get_parameter("right_rgba").as_double_array();
    for (size_t i = 0; i < 4 && i < rgba.size(); ++i) {
      right_rgba_[i] = static_cast<float>(rgba[i]);
    }
  }

  declare_parameter<std::vector<double>>("points_rgba", std::vector<double>{1.0, 1.0, 0.0, 1.0});
  {
    auto rgba = get_parameter("points_rgba").as_double_array();
    for (size_t i = 0; i < 4 && i < rgba.size(); ++i) {
      points_rgba_[i] = static_cast<float>(rgba[i]);
    }
  }

  // Path loading parameters
  declare_parameter<std::string>("csv_file_path", "path/1201_track.csv");
  declare_parameter<double>("downsample_distance_m", 0.5);
  declare_parameter<int>("downsample_step_points", -1);

  RCLCPP_DEBUG(get_logger(), "Parameters initialized");
}

void PathPublisher::initializeRepository() {
  auto csv_path = get_parameter("csv_file_path").as_string();
  auto downsample_dist = get_parameter("downsample_distance_m").as_double();

  path_storage::Config cfg;
  cfg.path_file = csv_path;
  cfg.sampling_distance_m = downsample_dist;
  cfg.downsample_mode = "distance";
  cfg.compute_yaw_enable = true;
  cfg.store_boundaries_enable = true;
  cfg.yaw_method = "central_diff";
  cfg.min_segment_length_m = 0.01;

  bool result = repo_.loadFromCsv(csv_path, cfg);
  if (!result) {
    throw std::runtime_error("Failed to load path from CSV: " + csv_path);
  }

  RCLCPP_INFO(get_logger(), "Repository loaded: %zu points from %s",
              repo_.size(), csv_path.c_str());
}

void PathPublisher::publishTimerCallback() {
  if (!is_initialized_ || repo_.size() < 2) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Insufficient points to publish: %zu", repo_.size());
    return;
  }

  // Update timestamp
  cached_marker_array_.markers[0].header.stamp = now();
  for (auto& marker : cached_marker_array_.markers) {
    marker.header.stamp = now();
  }

  // Publish
  marker_pub_->publish(cached_marker_array_);
}

void PathPublisher::createMarkerArray() {
  cached_marker_array_.markers.clear();

  if (repo_.size() < 2) {
    RCLCPP_WARN(get_logger(), "Repository has less than 2 points, skipping marker creation");
    return;
  }

  int marker_id = 0;

  // Create centerline marker
  if (enable_center_) {
    std::vector<geometry_msgs::msg::Point> center_points;
    fillCenterlinePoints(center_points);

    if (!center_points.empty()) {
      auto marker = createLineMarker(ns_center_, marker_id++, center_rgba_, center_points);
      cached_marker_array_.markers.push_back(marker);
      RCLCPP_DEBUG(get_logger(), "Created centerline marker with %zu points",
                   center_points.size());
    }
  }

  // Create left boundary marker
  if (enable_left_) {
    std::vector<geometry_msgs::msg::Point> left_points;
    fillLeftBoundaryPoints(left_points);

    if (!left_points.empty()) {
      auto marker = createLineMarker(ns_left_, marker_id++, left_rgba_, left_points);
      cached_marker_array_.markers.push_back(marker);
      RCLCPP_DEBUG(get_logger(), "Created left boundary marker with %zu points",
                   left_points.size());
    }
  }

  // Create right boundary marker
  if (enable_right_) {
    std::vector<geometry_msgs::msg::Point> right_points;
    fillRightBoundaryPoints(right_points);

    if (!right_points.empty()) {
      auto marker = createLineMarker(ns_right_, marker_id++, right_rgba_, right_points);
      cached_marker_array_.markers.push_back(marker);
      RCLCPP_DEBUG(get_logger(), "Created right boundary marker with %zu points",
                   right_points.size());
    }
  }

  // Create debug points marker
  if (enable_points_debug_) {
    std::vector<geometry_msgs::msg::Point> debug_points;
    fillDebugPoints(debug_points);

    if (!debug_points.empty()) {
      auto marker = createPointsMarker(debug_points);
      cached_marker_array_.markers.push_back(marker);
      RCLCPP_DEBUG(get_logger(), "Created debug points marker with %zu points",
                   debug_points.size());
    }
  }

  RCLCPP_INFO(get_logger(), "MarkerArray created with %zu markers",
              cached_marker_array_.markers.size());
}

visualization_msgs::msg::Marker PathPublisher::createLineMarker(
    const std::string& ns,
    int id,
    const std::array<float, 4>& rgba,
    const std::vector<geometry_msgs::msg::Point>& points) {
  visualization_msgs::msg::Marker marker;

  marker.header.frame_id = frame_id_;
  marker.header.stamp = now();
  marker.ns = ns;
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;

  // Pose (identity rotation)
  marker.pose.orientation.w = 1.0;

  // Scale (line width)
  marker.scale.x = line_width_;

  // Color
  marker.color = toColorRGBA(rgba);

  // Points
  marker.points = points;

  return marker;
}

visualization_msgs::msg::Marker PathPublisher::createPointsMarker(
    const std::vector<geometry_msgs::msg::Point>& points) {
  visualization_msgs::msg::Marker marker;

  marker.header.frame_id = frame_id_;
  marker.header.stamp = now();
  marker.ns = ns_points_;
  marker.id = 100;  // Fixed ID for points marker
  marker.type = visualization_msgs::msg::Marker::POINTS;
  marker.action = visualization_msgs::msg::Marker::ADD;

  // Pose (identity rotation)
  marker.pose.orientation.w = 1.0;

  // Scale (point size)
  marker.scale.x = 0.1;  // 10 cm diameter
  marker.scale.y = 0.1;

  // Color
  marker.color = toColorRGBA(points_rgba_);

  // Points
  marker.points = points;

  return marker;
}

void PathPublisher::fillCenterlinePoints(std::vector<geometry_msgs::msg::Point>& points) {
  points.reserve(repo_.size());

  for (size_t i = 0; i < repo_.size(); ++i) {
    const auto& pt = repo_.at(i);
    geometry_msgs::msg::Point p;
    p.x = pt.x;
    p.y = pt.y;
    p.z = z_offset_;
    points.push_back(p);
  }
}

void PathPublisher::fillLeftBoundaryPoints(std::vector<geometry_msgs::msg::Point>& points) {
  points.reserve(repo_.size());

  for (size_t i = 0; i < repo_.size(); ++i) {
    const auto& pt = repo_.at(i);
    geometry_msgs::msg::Point p;

    if (use_boundary_points_) {
      // Use pre-computed boundary coordinates
      p.x = pt.x_left;
      p.y = pt.y_left;
    } else {
      // Compute on-the-fly from width and normal
      float nx = -std::sin(pt.yaw);
      float ny = std::cos(pt.yaw);
      p.x = pt.x + pt.w_left * nx;
      p.y = pt.y + pt.w_left * ny;
    }

    p.z = z_offset_;
    points.push_back(p);
  }
}

void PathPublisher::fillRightBoundaryPoints(std::vector<geometry_msgs::msg::Point>& points) {
  points.reserve(repo_.size());

  for (size_t i = 0; i < repo_.size(); ++i) {
    const auto& pt = repo_.at(i);
    geometry_msgs::msg::Point p;

    if (use_boundary_points_) {
      // Use pre-computed boundary coordinates
      p.x = pt.x_right;
      p.y = pt.y_right;
    } else {
      // Compute on-the-fly from width and normal
      float nx = -std::sin(pt.yaw);
      float ny = std::cos(pt.yaw);
      p.x = pt.x - pt.w_right * nx;
      p.y = pt.y - pt.w_right * ny;
    }

    p.z = z_offset_;
    points.push_back(p);
  }
}

void PathPublisher::fillDebugPoints(std::vector<geometry_msgs::msg::Point>& points) {
  // Use downsampled points for debugging (every 10th point or so)
  points.reserve(repo_.size() / 10 + 1);

  for (size_t i = 0; i < repo_.size(); i += 10) {
    const auto& pt = repo_.at(i);
    geometry_msgs::msg::Point p;
    p.x = pt.x;
    p.y = pt.y;
    p.z = z_offset_;
    points.push_back(p);
  }
}

std_msgs::msg::ColorRGBA PathPublisher::toColorRGBA(const std::array<float, 4>& rgba) {
  std_msgs::msg::ColorRGBA color;
  color.r = rgba[0];
  color.g = rgba[1];
  color.b = rgba[2];
  color.a = rgba[3];
  return color;
}

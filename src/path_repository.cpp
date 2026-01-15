#include "path_repository.hpp"

#include <fstream>
#include <sstream>
#include <iostream>
#include <vector>
#include <limits>
#include <algorithm>
#include <cmath>
#include <charconv>

namespace path_storage {

// ============================================================================
// Constructor
// ============================================================================
PathRepository::PathRepository()
    : size_(0),
      total_length_m_(0.0f),
      min_x_(std::numeric_limits<float>::max()),
      max_x_(std::numeric_limits<float>::lowest()),
      min_y_(std::numeric_limits<float>::max()),
      max_y_(std::numeric_limits<float>::lowest()),
      rows_skipped_(0) {}

// ============================================================================
// Public API: loadFromCsv
// ============================================================================
bool PathRepository::loadFromCsv(const std::string& path, const Config& cfg) {
  std::ifstream file(path);
  if (!file.is_open()) {
    std::cerr << "[PathRepository::loadFromCsv] Failed to open file: " << path
              << std::endl;
    return false;
  }

  std::string line;
  size_t line_num = 0;

  // Expected columns (case-sensitive as per spec)
  const std::string header_x = "# x_m";
  const std::string header_y = "y_m";
  const std::string header_w_right = "w_tr_right_m";
  const std::string header_w_left = "w_tr_left_m";

  // Parse header to find column indices
  if (!std::getline(file, line)) {
    std::cerr << "[PathRepository::loadFromCsv] Empty file: " << path
              << std::endl;
    return false;
  }
  line_num++;

  // Parse CSV header manually
  std::vector<std::string> headers;
  {
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) {
      headers.push_back(field);
    }
  }

  // Locate column indices
  int idx_x = -1, idx_y = -1, idx_w_right = -1, idx_w_left = -1;
  for (size_t i = 0; i < headers.size(); ++i) {
    if (headers[i] == header_x) idx_x = i;
    else if (headers[i] == header_y) idx_y = i;
    else if (headers[i] == header_w_right) idx_w_right = i;
    else if (headers[i] == header_w_left) idx_w_left = i;
  }

  if (idx_x < 0 || idx_y < 0 || idx_w_right < 0 || idx_w_left < 0) {
    std::cerr << "[PathRepository::loadFromCsv] Missing required columns in "
                 "header. Expected: '# x_m', 'y_m', 'w_tr_right_m', "
                 "'w_tr_left_m'"
              << std::endl;
    std::cerr << "  Found columns: ";
    for (const auto& h : headers) std::cerr << "'" << h << "' ";
    std::cerr << std::endl;
    return false;
  }

  // State for downsampling - buffer to process rows
  std::vector<std::tuple<double, double, double, double>> valid_rows;
  size_t raw_row_count = 0;

  // Process data rows - first pass: parse and validate
  while (std::getline(file, line)) {
    line_num++;
    raw_row_count++;

    // Skip empty lines
    if (line.empty()) continue;

    // Parse row values
    double x, y, w_right, w_left;
    if (!parseRow(line, line_num, x, y, w_right, w_left)) {
      rows_skipped_++;
      continue;
    }

    // Validate row
    if (cfg.validate_enable &&
        !validateRow(x, y, w_right, w_left, cfg, line_num)) {
      rows_skipped_++;
      continue;
    }

    // Valid row - store for downsampling pass
    valid_rows.push_back(std::make_tuple(x, y, w_right, w_left));
  }

  file.close();

  // Second pass: apply downsampling with guarantee on first/last points
  if (!valid_rows.empty()) {
    float last_kept_x = 0.0f, last_kept_y = 0.0f;
    float accumulated_distance = 0.0f;
    int step_counter = 0;

    for (size_t row_idx = 0; row_idx < valid_rows.size(); ++row_idx) {
      const auto& [x, y, w_right, w_left] = valid_rows[row_idx];
      bool is_first = (row_idx == 0);
      bool is_last = (row_idx == valid_rows.size() - 1);
      bool keep_this_point = false;

      if (is_first) {
        // Always keep first point
        keep_this_point = true;
        last_kept_x = static_cast<float>(x);
        last_kept_y = static_cast<float>(y);
        accumulated_distance = 0.0f;
        step_counter = 0;
      } else if (is_last) {
        // Always keep last point to preserve end-of-path
        keep_this_point = true;
      } else {
        if (cfg.downsample_mode == "step") {
          // Keep every K-th row
          step_counter++;
          if (step_counter >= cfg.sampling_step) {
            keep_this_point = true;
            step_counter = 0;
            last_kept_x = static_cast<float>(x);
            last_kept_y = static_cast<float>(y);
          }
        } else if (cfg.downsample_mode == "distance") {
          // Distance-based: accumulate until >= sampling_distance_m
          float dx = static_cast<float>(x) - last_kept_x;
          float dy = static_cast<float>(y) - last_kept_y;
          float ds = std::hypot(dx, dy);

          // Skip points with zero or near-zero distance (duplicates)
          if (ds < 1e-6f) {
            continue;
          }

          accumulated_distance += ds;
          if (accumulated_distance >= static_cast<float>(cfg.sampling_distance_m)) {
            keep_this_point = true;
            last_kept_x = static_cast<float>(x);
            last_kept_y = static_cast<float>(y);
            accumulated_distance = 0.0f;
          }
        } else {
          // Unknown mode; default to keeping the point
          keep_this_point = true;
        }
      }

      if (keep_this_point) {
        // Compute arc length and yaw (will be finalized in computeYaw)
        float cumulative_s = total_length_m_;
        if (size_ > 0) {
          float dx = static_cast<float>(x) - data_[size_ - 1].x;
          float dy = static_cast<float>(y) - data_[size_ - 1].y;
          cumulative_s = data_[size_ - 1].cumulative_length_s +
                         std::hypot(dx, dy);
        }

        addPoint(static_cast<float>(x), static_cast<float>(y),
                 static_cast<float>(w_right), static_cast<float>(w_left),
                 cumulative_s, 0.0f);  // yaw computed later

        if (size_ >= cfg.max_points) {
          std::cerr << "[PathRepository::loadFromCsv] WARN: Buffer full "
                       "(max_points="
                    << cfg.max_points << "). Dropping remaining rows."
                    << std::endl;
          break;
        }
      }
    }
  }

  // Always keep the last point (ensure it's in buffer)
  // Already handled by the above logic since we process sequentially

  // Finalize cumulative arc length
  if (size_ > 0) {
    total_length_m_ = data_[size_ - 1].cumulative_length_s;
  }

  // Compute yaw angles
  if (cfg.compute_yaw_enable) {
    if (cfg.yaw_method == "central_diff") {
      computeYawCentralDiff(cfg);
    } else {
      computeYaw();  // Default: forward difference
    }
  }

  // Compute boundary coordinates
  if (cfg.store_boundaries_enable) {
    computeBoundaryCoordinates();
  }

  std::cout << "[PathRepository::loadFromCsv] Success:" << std::endl;
  std::cout << "  File: " << path << std::endl;
  std::cout << "  Raw rows (excluding header): " << raw_row_count << std::endl;
  std::cout << "  Rows skipped (validation): " << rows_skipped_ << std::endl;
  std::cout << "  Points stored: " << size_ << std::endl;
  std::cout << "  Total length: " << total_length_m_ << " m" << std::endl;
  std::cout << "  Bounding box: x=[" << min_x_ << ", " << max_x_ << "], "
            << "y=[" << min_y_ << ", " << max_y_ << "]" << std::endl;

  return true;
}

// ============================================================================
// Accessors
// ============================================================================
const PathPoint& PathRepository::at(size_t i) const {
  if (i >= size_) {
    throw std::out_of_range(
        "[PathRepository::at] Index " + std::to_string(i) +
        " out of range (size=" + std::to_string(size_) + ")");
  }
  return data_[i];
}

std::optional<size_t> PathRepository::nearestIndex(float x, float y) const {
  if (size_ == 0) return std::nullopt;

  size_t best_idx = 0;
  float best_dist_sq =
      (data_[0].x - x) * (data_[0].x - x) + (data_[0].y - y) * (data_[0].y - y);

  for (size_t i = 1; i < size_; ++i) {
    float dx = data_[i].x - x;
    float dy = data_[i].y - y;
    float dist_sq = dx * dx + dy * dy;
    if (dist_sq < best_dist_sq) {
      best_dist_sq = dist_sq;
      best_idx = i;
    }
  }

  return best_idx;
}

std::optional<PathPoint> PathRepository::sampleByS(float s) const {
  if (size_ == 0) return std::nullopt;
  if (s < 0.0f) return data_[0];
  if (s >= total_length_m_) return data_[size_ - 1];

  // Linear search for the bracketing points
  size_t idx = 0;
  for (size_t i = 0; i < size_ - 1; ++i) {
    if (data_[i + 1].cumulative_length_s >= s) {
      idx = i;
      break;
    }
  }

  const PathPoint& p0 = data_[idx];
  if (idx + 1 >= size_) return p0;

  const PathPoint& p1 = data_[idx + 1];
  float s0 = p0.cumulative_length_s;
  float s1 = p1.cumulative_length_s;
  float ds = s1 - s0;

  if (ds < 1e-6f) return p0;  // Avoid division by zero

  float t = (s - s0) / ds;  // Interpolation factor [0, 1]

  // Linear interpolation
  PathPoint result;
  result.x = p0.x + t * (p1.x - p0.x);
  result.y = p0.y + t * (p1.y - p0.y);
  result.w_right = p0.w_right + t * (p1.w_right - p0.w_right);
  result.w_left = p0.w_left + t * (p1.w_left - p0.w_left);
  result.cumulative_length_s = s;
  result.yaw = p0.yaw + t * (p1.yaw - p0.yaw);

  return result;
}

// ============================================================================
// Private helpers
// ============================================================================
bool PathRepository::parseRow(const std::string& line, size_t line_num,
                              double& x, double& y, double& w_right,
                              double& w_left) {
  std::vector<std::string> fields;
  {
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) {
      fields.push_back(field);
    }
  }

  if (fields.size() < 4) {
    std::cerr << "[PathRepository::parseRow] Line " << line_num
              << ": Not enough fields. Expected 4, got " << fields.size()
              << std::endl;
    return false;
  }

  // Parse numeric values
  try {
    x = std::stod(fields[0]);
    y = std::stod(fields[1]);
    w_right = std::stod(fields[2]);
    w_left = std::stod(fields[3]);
  } catch (const std::exception& e) {
    std::cerr << "[PathRepository::parseRow] Line " << line_num
              << ": Failed to parse numeric value: " << e.what() << std::endl;
    return false;
  }

  // Check for NaN and Inf
  if (std::isnan(x) || std::isnan(y) || std::isnan(w_right) ||
      std::isnan(w_left)) {
    std::cerr << "[PathRepository::parseRow] Line " << line_num
              << ": NaN value detected" << std::endl;
    return false;
  }

  if (std::isinf(x) || std::isinf(y) || std::isinf(w_right) ||
      std::isinf(w_left)) {
    std::cerr << "[PathRepository::parseRow] Line " << line_num
              << ": Inf value detected" << std::endl;
    return false;
  }

  return true;
}

bool PathRepository::validateRow(double x, double y, double w_right,
                                 double w_left, const Config& cfg,
                                 size_t line_num) {
  // Width validity: non-negative
  if (w_right < 0.0 || w_left < 0.0) {
    std::cerr << "[PathRepository::validateRow] Line " << line_num
              << ": Negative width detected (w_right=" << w_right
              << ", w_left=" << w_left << ")" << std::endl;
    return false;
  }

  // Width constraint: sum >= min_track_width_m
  if (w_right + w_left < cfg.min_track_width_m) {
    std::cerr << "[PathRepository::validateRow] Line " << line_num
              << ": Total width too small. w_right=" << w_right
              << ", w_left=" << w_left
              << " (sum=" << (w_right + w_left) << " < "
              << cfg.min_track_width_m << ")" << std::endl;
    return false;
  }

  // Width constraint: individual max
  if (w_right > cfg.max_width_m || w_left > cfg.max_width_m) {
    std::cerr << "[PathRepository::validateRow] Line " << line_num
              << ": Width exceeds max. w_right=" << w_right
              << ", w_left=" << w_left << " (max=" << cfg.max_width_m << ")"
              << std::endl;
    return false;
  }

  // Sanity constraint: XY bounds
  if (std::abs(x) > cfg.max_abs_xy_m || std::abs(y) > cfg.max_abs_xy_m) {
    std::cerr << "[PathRepository::validateRow] Line " << line_num
              << ": Position out of bounds. x=" << x << ", y=" << y
              << " (max_abs=" << cfg.max_abs_xy_m << ")" << std::endl;
    return false;
  }

  return true;
}

void PathRepository::addPoint(float x, float y, float w_right, float w_left,
                              float cumulative_s, float yaw) {
  if (size_ < MAX_POINTS) {
    data_[size_].x = x;
    data_[size_].y = y;
    data_[size_].w_right = w_right;
    data_[size_].w_left = w_left;
    data_[size_].cumulative_length_s = cumulative_s;
    data_[size_].yaw = yaw;
    ++size_;
    updateBounds(x, y);
  }
}

void PathRepository::updateBounds(float x, float y) {
  min_x_ = std::min(min_x_, x);
  max_x_ = std::max(max_x_, x);
  min_y_ = std::min(min_y_, y);
  max_y_ = std::max(max_y_, y);
}

void PathRepository::computeYaw() {
  if (size_ < 2) {
    // Single point or empty: yaw = 0
    if (size_ == 1) {
      data_[0].yaw = 0.0f;
    }
    return;
  }

  // Compute yaw for each point based on direction to next point
  for (size_t i = 0; i < size_; ++i) {
    float yaw;
    if (i < size_ - 1) {
      // Use direction to next point
      float dx = data_[i + 1].x - data_[i].x;
      float dy = data_[i + 1].y - data_[i].y;
      yaw = std::atan2(dy, dx);
    } else {
      // Last point: use direction from previous point
      float dx = data_[i].x - data_[i - 1].x;
      float dy = data_[i].y - data_[i - 1].y;
      yaw = std::atan2(dy, dx);
    }
    data_[i].yaw = yaw;
  }
}

// ============================================================================
// computeYawCentralDiff: Central difference method for yaw computation
// ============================================================================
void PathRepository::computeYawCentralDiff(const Config& cfg) {
  if (size_ < 2) {
    // Single point or empty: yaw = 0
    if (size_ == 1) {
      data_[0].yaw = 0.0f;
    }
    return;
  }

  // Compute yaw for each point using central difference
  for (size_t i = 0; i < size_; ++i) {
    float yaw;
    
    if (i == 0) {
      // First point: use forward difference (p[1] - p[0])
      float dx = data_[1].x - data_[0].x;
      float dy = data_[1].y - data_[0].y;
      float ds = std::hypot(dx, dy);
      
      if (ds >= static_cast<float>(cfg.min_segment_length_m)) {
        yaw = std::atan2(dy, dx);
      } else {
        yaw = 0.0f;  // Fallback if segment too short
      }
    } else if (i == size_ - 1) {
      // Last point: use backward difference (p[n-1] - p[n-2])
      float dx = data_[size_ - 1].x - data_[size_ - 2].x;
      float dy = data_[size_ - 1].y - data_[size_ - 2].y;
      float ds = std::hypot(dx, dy);
      
      if (ds >= static_cast<float>(cfg.min_segment_length_m)) {
        yaw = std::atan2(dy, dx);
      } else {
        yaw = data_[size_ - 2].yaw;  // Use previous yaw
      }
    } else {
      // Middle point: use central difference (p[i+1] - p[i-1])
      float dx = data_[i + 1].x - data_[i - 1].x;
      float dy = data_[i + 1].y - data_[i - 1].y;
      float ds = std::hypot(dx, dy);
      
      if (ds >= static_cast<float>(cfg.min_segment_length_m)) {
        yaw = std::atan2(dy, dx);
      } else {
        // Fallback: use forward difference from previous point
        yaw = data_[i - 1].yaw;
      }
    }
    
    data_[i].yaw = yaw;
  }
}

// ============================================================================
// computeBoundaryCoordinates: Calculate left/right boundary points
// ============================================================================
void PathRepository::computeBoundaryCoordinates() {
  for (size_t i = 0; i < size_; ++i) {
    float yaw = data_[i].yaw;
    
    // Normal vector (perpendicular to tangent, pointing left)
    // tangent = (cos(yaw), sin(yaw))
    // normal_left = (-sin(yaw), cos(yaw))
    float nx = -std::sin(yaw);
    float ny = std::cos(yaw);
    
    // Store normal vector
    data_[i].nx = nx;
    data_[i].ny = ny;
    
    // Calculate left boundary
    // x_left = x + w_left * nx
    // y_left = y + w_left * ny
    data_[i].x_left = data_[i].x + data_[i].w_left * nx;
    data_[i].y_left = data_[i].y + data_[i].w_left * ny;
    
    // Calculate right boundary
    // x_right = x - w_right * nx
    // y_right = y - w_right * ny
    data_[i].x_right = data_[i].x - data_[i].w_right * nx;
    data_[i].y_right = data_[i].y - data_[i].w_right * ny;
    
    // Validate computed coordinates (check for NaN/Inf)
    if (!validateComputedPoint(i)) {
      std::cerr << "[PathRepository::computeBoundaryCoordinates] Warning: "
                << "Point " << i << " has invalid boundary coordinates. "
                << "Setting to center point.\n";
      data_[i].x_left = data_[i].x;
      data_[i].y_left = data_[i].y;
      data_[i].x_right = data_[i].x;
      data_[i].y_right = data_[i].y;
    }
  }
}

// ============================================================================
// validateComputedPoint: Check if computed point is valid (no NaN/Inf)
// ============================================================================
bool PathRepository::validateComputedPoint(size_t idx) const {
  if (idx >= size_) return false;
  
  const auto& pt = data_[idx];
  
  // Check all computed fields for NaN/Inf
  if (std::isnan(pt.nx) || std::isinf(pt.nx) ||
      std::isnan(pt.ny) || std::isinf(pt.ny) ||
      std::isnan(pt.x_left) || std::isinf(pt.x_left) ||
      std::isnan(pt.y_left) || std::isinf(pt.y_left) ||
      std::isnan(pt.x_right) || std::isinf(pt.x_right) ||
      std::isnan(pt.y_right) || std::isinf(pt.y_right)) {
    return false;
  }
  
  return true;
}

}  // namespace path_storage

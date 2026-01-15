#ifndef PATH_REPOSITORY_HPP_
#define PATH_REPOSITORY_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <optional>
#include <vector>

namespace path_storage {

// ============================================================================
// PathPoint: Single sampled path point with boundary information
// ============================================================================
struct PathPoint {
  // Center point
  float x;                  // X position [m]
  float y;                  // Y position [m]
  
  // Boundary widths
  float w_right;            // Right boundary width [m]
  float w_left;             // Left boundary width [m]
  
  // Heading and geometry
  float cumulative_length_s; // Cumulative arc length from start [m]
  float yaw;                // Heading angle [rad]
  
  // Normal vector (unit vector perpendicular to tangent, pointing left)
  float nx;                 // Normal X component (= -sin(yaw))
  float ny;                 // Normal Y component (=  cos(yaw))
  
  // Boundary coordinates (calculated from center + normal offset)
  float x_left;             // Left boundary X [m]
  float y_left;             // Left boundary Y [m]
  float x_right;            // Right boundary X [m]
  float y_right;            // Right boundary Y [m]
};

// ============================================================================
// Config: Configuration for path loading and downsampling
// ============================================================================
struct Config {
  // Path file location
  std::string path_file;

  // Buffer size limit
  size_t max_points = 4096;

  // Downsampling mode: "step" or "distance"
  std::string downsample_mode = "distance";

  // Step mode: keep every K-th row
  int sampling_step = 5;

  // Distance mode: keep point when arc length >= this distance [m]
  double sampling_distance_m = 0.20;

  // Validation constraints
  bool validate_enable = true;
  double min_track_width_m = 0.30;  // min(w_right + w_left)
  double max_width_m = 5.0;         // max single width
  double max_abs_xy_m = 1e4;        // reject if |x| or |y| > this

  // Boundary computation
  bool store_boundaries_enable = true;
  bool compute_yaw_enable = true;
  std::string yaw_method = "central_diff"; // "central_diff" or "forward"
  double min_segment_length_m = 0.01;      // min tangent length threshold
};

// ============================================================================
// PathRepository: Fixed-size container for path points with metadata
// ============================================================================
class PathRepository {
 public:
  static constexpr size_t MAX_POINTS = 4096;

  // Constructor
  PathRepository();

  // Load path from CSV file using provided configuration
  bool loadFromCsv(const std::string& path, const Config& cfg);

  // -------- Accessors --------

  // Number of valid points stored
  size_t size() const { return size_; }

  // Bounds-checked access to a point
  const PathPoint& at(size_t i) const;

  // Pointer to contiguous storage
  const PathPoint* data() const { return data_.data(); }

  // -------- Metadata --------

  // Total path length [m]
  float total_length_m() const { return total_length_m_; }

  // Bounding box
  float min_x() const { return min_x_; }
  float max_x() const { return max_x_; }
  float min_y() const { return min_y_; }
  float max_y() const { return max_y_; }

  // Number of rows skipped during load (validation)
  size_t rows_skipped() const { return rows_skipped_; }

  // -------- Query helpers --------

  // Find nearest point by Euclidean distance (O(n) linear search)
  std::optional<size_t> nearestIndex(float x, float y) const;

  // Sample a point by cumulative arc length (linear search + interpolation)
  std::optional<PathPoint> sampleByS(float s) const;

 private:
  // Fixed buffer storage
  std::array<PathPoint, MAX_POINTS> data_;
  size_t size_ = 0;

  // Metadata
  float total_length_m_ = 0.0f;
  float min_x_ = std::numeric_limits<float>::max();
  float max_x_ = std::numeric_limits<float>::lowest();
  float min_y_ = std::numeric_limits<float>::max();
  float max_y_ = std::numeric_limits<float>::lowest();
  size_t rows_skipped_ = 0;

  // Internal helpers for parsing and validation
  bool parseRow(const std::string& line, size_t line_num, double& x, double& y,
                double& w_right, double& w_left);

  bool validateRow(double x, double y, double w_right, double w_left,
                   const Config& cfg, size_t line_num);

  void addPoint(float x, float y, float w_right, float w_left,
                float cumulative_s, float yaw);

  void updateBounds(float x, float y);

  void computeYaw();

  // Boundary computation helpers
  void computeYawCentralDiff(const Config& cfg);
  void computeBoundaryCoordinates();
  
  // Validate computed point (check for NaN/Inf after calculations)
  bool validateComputedPoint(size_t idx) const;
};

}  // namespace path_storage

#endif  // PATH_REPOSITORY_HPP_

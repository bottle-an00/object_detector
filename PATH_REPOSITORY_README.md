# Path Storage & Downsampling Module

## Overview

The Path Storage & Downsampling Module provides fast, memory-efficient storage and querying of a 2D path with boundary information. It loads path points from a CSV file, applies optional downsampling, and stores them in a fixed pre-allocated buffer for O(1) indexed access at runtime.

### Key Features

- **Fixed-size memory buffer**: Uses `std::array<PathPoint, MAX_POINTS>` for guaranteed O(1) access and predictable memory footprint
- **Two downsampling modes**:
  - **Distance-based** (recommended): Keeps points when cumulative arc length ≥ sampling_distance_m
  - **Step-based**: Keeps every K-th raw data point
- **Comprehensive validation**: Rejects invalid rows (NaN, negative widths, out-of-bounds positions)
- **Geometry computation**: Automatically calculates cumulative arc length and heading angle (yaw) for all points
- **Query helpers**: Provides O(n) nearest-point lookup and arc-length-based sampling
- **No runtime allocations**: All memory is pre-allocated at load time

---

## Architecture

### Data Model

#### `PathPoint` Struct
```cpp
struct PathPoint {
  float x;                  // X position [m]
  float y;                  // Y position [m]
  float w_right;            // Right boundary width [m]
  float w_left;             // Left boundary width [m]
  float cumulative_length_s; // Cumulative arc length from start [m]
  float yaw;                // Heading angle [rad]
};
```

#### `Config` Struct
Configuration parameters for loading and downsampling:
```cpp
struct Config {
  std::string path_file;           // Path to CSV file
  size_t max_points = 4096;        // Buffer size limit
  std::string downsample_mode = "distance"; // "step" or "distance"
  int sampling_step = 5;           // For step mode
  double sampling_distance_m = 0.20; // For distance mode [m]
  bool validate_enable = true;     // Enable row validation
  double min_track_width_m = 0.30; // Min total width constraint [m]
  double max_width_m = 5.0;        // Max individual width [m]
  double max_abs_xy_m = 1e4;       // Max absolute x,y coordinate [m]
};
```

#### `PathRepository` Class
The main container providing storage and query interface:

**Core API:**
- `bool loadFromCsv(const std::string& path, const Config& cfg)`
  - Loads path from CSV file with validation and downsampling
  - Returns `true` on success, `false` on failure
  - Logs detailed progress and statistics to stdout

- `size_t size() const` - Number of stored points

- `const PathPoint& at(size_t i) const` - Bounds-checked access

- `const PathPoint* data() const` - Pointer to contiguous buffer

**Metadata:**
- `float total_length_m() const` - Total path length
- `float min_x(), max_x(), min_y(), max_y()` - Bounding box
- `size_t rows_skipped() const` - Rows rejected during validation

**Query helpers:**
- `std::optional<size_t> nearestIndex(float x, float y) const`
  - Finds nearest point by Euclidean distance (O(n) linear search)

- `std::optional<PathPoint> sampleByS(float s) const`
  - Interpolates point at given cumulative arc length
  - Linear interpolation between bracketing points

---

## Input CSV Format

**File:** `path/1201_track.csv`

**Header (case-sensitive):**
```
# x_m,y_m,w_tr_right_m,w_tr_left_m
```

**Columns:**
1. `# x_m` - X position in meters
2. `y_m` - Y position in meters
3. `w_tr_right_m` - Right boundary width in meters
4. `w_tr_left_m` - Left boundary width in meters

**Example:**
```
# x_m,y_m,w_tr_right_m,w_tr_left_m
-1.6300,9.2300,0.9925,0.9925
-1.6300,9.1800,1.0000,1.0000
-1.6800,9.1300,1.0124,1.0124
-1.7300,9.0800,1.0000,1.0000
-1.7800,9.0300,0.9925,0.9925
```

**Observed value ranges (from 1201_track.csv):**
- x: [-5.030, 8.970] m
- y: [0.480, 16.480] m
- w_right & w_left: [0.619, 1.450] m

---

## Loading and Downsampling Pipeline

### Phase 1: Parsing & Validation
1. Read CSV header and validate column names
2. For each data row:
   - Parse x, y, w_right, w_left using `std::stod()`
   - Check for NaN/Inf values
   - Apply validation constraints (widths, position bounds)
   - Skip invalid rows and log warnings

### Phase 2: Downsampling
After collecting all valid rows:

**Distance-based mode (recommended):**
- Always keep first point
- Accumulate Euclidean distance from last kept point
- When accumulated distance ≥ `sampling_distance_m`, keep the point and reset accumulator
- Always keep the last point to preserve end-of-path

**Step-based mode:**
- Always keep first point
- Keep every K-th raw point (where K = `sampling_step`)
- Always keep the last point

**Edge rules:**
- Duplicate/zero-distance points are skipped
- First and last points are always retained

### Phase 3: Geometry Computation
1. Calculate cumulative arc length for each point
2. Compute heading angle (yaw) based on direction to next point
3. Update bounding box metadata

---

## Configuration (YAML)

Parameters are defined in `config/scan_preprocessing.yaml`:

```yaml
path_storage:
  ros__parameters:
    path_file: "install/object_detector/share/object_detector/path/1201_track.csv"
    max_points: 4096
    downsample_mode: "distance"  # or "step"
    sampling_step: 5             # for step mode
    sampling_distance_m: 0.20    # for distance mode [m]
    validate_enable: true
    min_track_width_m: 0.30
    max_width_m: 5.0
    max_abs_xy_m: 10000.0
```

---

## Validation Rules

**All of the following are applied when `cfg.validate_enable = true`:**

1. **NaN/Inf check**: Row rejected if any value is NaN or Inf
2. **Width validity**: Both `w_right` and `w_left` must be ≥ 0
3. **Min track width**: Sum of widths must be ≥ `min_track_width_m`
4. **Max width constraint**: Individual widths must be ≤ `max_width_m`
5. **Position bounds**: |x| and |y| must be ≤ `max_abs_xy_m`

When a row fails validation:
- Row is skipped (not added to buffer)
- Warning logged to stderr with line number and reason
- `rows_skipped_` counter incremented

---

## Memory Model

### Fixed Buffer
```cpp
std::array<PathPoint, MAX_POINTS> data_; // 4096 * sizeof(PathPoint)
size_t size_;                            // Number of valid points
```

**Memory footprint per point:**
- 4 floats (x, y, w_right, w_left): 16 bytes
- 2 floats (cumulative_length_s, yaw): 8 bytes
- **Total: 24 bytes per point**

**Buffer size at MAX_POINTS=4096:**
- 4096 × 24 bytes = 98 KB (stack-allocated)

### No Dynamic Allocations After Load
- `loadFromCsv()` temporarily uses `std::vector` for parsing, then deallocates
- After load, only fixed `std::array` is used
- All accessors (`at()`, `data()`, `nearestIndex()`) are allocation-free

---

## Test Coverage

### Unit Tests (20 tests in `src/path_repository_test.cpp`)

**Parsing & Validation:**
- Load valid CSV successfully
- Reject invalid headers
- Skip NaN rows
- Reject negative widths
- Enforce min/max width constraints
- Enforce position bounds

**Downsampling:**
- Distance-based downsampling correctness
- Step-based downsampling correctness
- Always keep first and last points

**Access Patterns:**
- Bounds-checked access (`at()`)
- Pointer-based access (`data()`)
- Nearest-point query
- Arc-length sampling

**Geometry:**
- Cumulative arc length computation
- Bounding box computation
- Yaw angle computation

**Integration:**
- Real CSV file loading (1201_track.csv)
- Buffer size limits

### Demo/Integration Test (`src/path_repository_demo.cpp`)

Five integration tests verifying:
1. Distance-based downsampling on real data (931 rows → 357 points)
2. Step-based downsampling (934 rows → 94 points with 89.9% reduction)
3. O(1) access patterns with random indices
4. Nearest-point query accuracy
5. Arc-length interpolation

---

## Usage Example

```cpp
#include "path_repository.hpp"
using namespace path_storage;

int main() {
  // Create configuration
  Config cfg;
  cfg.path_file = "/path/to/1201_track.csv";
  cfg.downsample_mode = "distance";
  cfg.sampling_distance_m = 0.20;
  cfg.validate_enable = true;
  cfg.min_track_width_m = 0.30;
  cfg.max_width_m = 5.0;

  // Load path
  PathRepository repo;
  if (!repo.loadFromCsv(cfg.path_file, cfg)) {
    std::cerr << "Failed to load path\n";
    return 1;
  }

  // Query statistics
  std::cout << "Loaded " << repo.size() << " points\n";
  std::cout << "Total length: " << repo.total_length_m() << " m\n";

  // Access points (O(1))
  const auto& first_pt = repo.at(0);
  std::cout << "Start: (" << first_pt.x << ", " << first_pt.y << ")\n";

  // Find nearest point to a query location
  auto nearest_idx = repo.nearestIndex(1.5f, 8.0f);
  if (nearest_idx.has_value()) {
    const auto& pt = repo.at(nearest_idx.value());
    std::cout << "Nearest point at index " << nearest_idx.value() 
              << ": (" << pt.x << ", " << pt.y << ")\n";
  }

  // Sample point at specific arc length
  auto sampled = repo.sampleByS(28.0f);  // 28 meters along path
  if (sampled.has_value()) {
    std::cout << "Point at s=28m: (" << sampled->x << ", " 
              << sampled->y << ")\n";
  }

  return 0;
}
```

---

## Building

### Prerequisites
- CMake 3.8+
- C++17 compiler
- ROS 2 (for colcon build)
- GTest (for unit tests)

### Build
```bash
cd /home/jba/object_detector
colcon build --symlink-install
```

### Running Tests
```bash
# Unit tests (20 test cases)
./build/object_detector/path_repository_test

# Integration demo
./build/object_detector/path_repository_demo
```

### Example Output
```
[PathRepository::loadFromCsv] Success:
  File: /home/jba/object_detector/path/1201_track.csv
  Raw rows (excluding header): 931
  Rows skipped (validation): 0
  Points stored: 357
  Total length: 56.3349 m
  Bounding box: x=[-5.03, 8.97], y=[0.48, 16.48]
```

---

## Real Data Results (1201_track.csv)

**Without downsampling (step=1):**
- Raw points: 931
- Stored points: 931
- Total length: ~56 m
- No rows rejected (all valid)

**With distance-based downsampling (0.20 m):**
- Raw points: 931
- Stored points: 357 (61.7% reduction)
- Total length: 56.33 m
- All points valid

**With step-based downsampling (every 10th):**
- Raw points: 931
- Stored points: 94 (89.9% reduction)
- Total length: 55.75 m
- All points valid

---

## Performance Characteristics

| Operation | Complexity | Notes |
|-----------|------------|-------|
| Load CSV | O(n) | n = raw rows; one-pass parsing |
| Access point `at(i)` | O(1) | Contiguous array, bounds-checked |
| Pointer access `data()` | O(1) | Direct pointer return |
| Nearest point | O(n) | Linear search; n = stored points |
| Sample by arc length | O(n) | Linear search for bracketing points |
| Total memory | O(1) | Fixed 98 KB (at MAX_POINTS=4096) |

---

## Design Decisions

1. **Fixed array vs vector**: `std::array` guarantees no dynamic allocations after load and provides O(1) compile-time sizing

2. **Two-phase downsampling**: Parse all rows first, then downsample. Enables:
   - Guaranteed preservation of first and last points
   - Simpler skip-point logic
   - Separation of concerns

3. **Float storage**: Trade-off between precision (double) and cache efficiency (float). Computations use double during load, converted to float in buffer

4. **Distance-based downsampling default**: More geometrically meaningful than step-based; adapts to variable spacing in raw data

5. **Linear search for queries**: Simple, cache-friendly for small-medium buffers (~4K points). KD-tree optimization left for future if needed

---

## Future Enhancements

- Spatial indexing (KD-tree) for faster nearest-point queries
- Curvature-aware downsampling mode
- ROS 2 service/action for remote path queries
- Spline interpolation for smoothing downsampled points
- Path validity scoring (heading smoothness, distance consistency)
- Visualization node (RViz Path messages)

---

## File Structure

```
object_detector/
├── include/
│   └── path_repository.hpp         # Main header with Config and PathRepository
├── src/
│   ├── path_repository.cpp         # Implementation
│   ├── path_repository_test.cpp    # Unit tests (20 test cases)
│   └── path_repository_demo.cpp    # Integration demo
├── path/
│   └── 1201_track.csv              # Input path data (931 points)
├── config/
│   └── scan_preprocessing.yaml      # Configuration with path_storage params
├── CMakeLists.txt                   # Build configuration
└── package.xml                      # ROS 2 package metadata
```

---

## Acceptance Criteria ✓

- [x] Loads 1201_track.csv successfully (931 rows → 357 points with distance-based downsampling)
- [x] Downsampling reduces points according to configured rule
- [x] No dynamic allocations occur after load (uses fixed std::array)
- [x] Provides stable O(1) access to stored points
- [x] Comprehensive validation rejects invalid rows with warnings
- [x] Geometry computations (yaw, arc-length, bounds) correct
- [x] All 20 unit tests pass
- [x] Integration demo verifies all features working together

---

## Contact

For questions or issues, refer to the original design specification in the workspace.

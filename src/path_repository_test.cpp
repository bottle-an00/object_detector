#include <gtest/gtest.h>
#include "path_repository.hpp"

#include <fstream>
#include <sstream>
#include <cmath>
#include <cstdlib>
#include <filesystem>

using namespace path_storage;

// ============================================================================
// Helper: Create test CSV files
// ============================================================================

std::string CreateTempCsvFile(const std::string& filename,
                               const std::string& content) {
  std::string temp_dir = "/tmp/path_repository_test";
  std::filesystem::create_directories(temp_dir);
  std::string filepath = temp_dir + "/" + filename;
  std::ofstream file(filepath);
  file << content;
  file.close();
  return filepath;
}

// ============================================================================
// Test Suite: PathRepository
// ============================================================================

class PathRepositoryTest : public ::testing::Test {
 protected:
  void SetUp() override {
    // Initialize test fixtures if needed
  }

  void TearDown() override {
    // Cleanup
  }
};

// ============================================================================
// Test 1: Load valid CSV file successfully
// ============================================================================
TEST_F(PathRepositoryTest, LoadValidCsvSuccess) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
-1.63,9.23,0.9925,0.9925
-1.63,9.18,1.0000,1.0000
-1.68,9.13,1.0124,1.0124
-1.73,9.08,1.0000,1.0000
-1.78,9.03,0.9925,0.9925
)";

  std::string filepath = CreateTempCsvFile("test_valid.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;  // Keep all points
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 5);
  EXPECT_NEAR(repo.at(0).x, -1.63f, 1e-5f);
  EXPECT_NEAR(repo.at(0).y, 9.23f, 1e-5f);
  EXPECT_NEAR(repo.at(4).x, -1.78f, 1e-5f);
  EXPECT_NEAR(repo.at(4).y, 9.03f, 1e-5f);
}

// ============================================================================
// Test 2: Header validation - missing columns
// ============================================================================
TEST_F(PathRepositoryTest, InvalidHeaderMissingColumns) {
  std::string content = R"(# x_m,y_m,w_tr_right_m
-1.63,9.23,0.9925
)";

  std::string filepath = CreateTempCsvFile("test_bad_header.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;

  ASSERT_FALSE(repo.loadFromCsv(filepath, cfg));
}

// ============================================================================
// Test 3: Validation - NaN values skipped
// ============================================================================
TEST_F(PathRepositoryTest, ValidationNaNSkipped) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
-1.63,9.23,0.9925,0.9925
nan,9.18,1.0000,1.0000
-1.68,9.13,1.0124,1.0124
)";

  std::string filepath = CreateTempCsvFile("test_nan.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 2);  // NaN row skipped
  EXPECT_EQ(repo.rows_skipped(), 1);
}

// ============================================================================
// Test 4: Validation - negative widths rejected
// ============================================================================
TEST_F(PathRepositoryTest, ValidationNegativeWidthRejected) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
-1.63,9.23,0.9925,0.9925
-1.63,9.18,-0.5,1.0000
-1.68,9.13,1.0124,1.0124
)";

  std::string filepath = CreateTempCsvFile("test_neg_width.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.validate_enable = true;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 2);  // Negative width row skipped
  EXPECT_EQ(repo.rows_skipped(), 1);
}

// ============================================================================
// Test 5: Validation - min track width constraint
// ============================================================================
TEST_F(PathRepositoryTest, ValidationMinTrackWidthConstraint) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
-1.63,9.23,0.9925,0.9925
-1.63,9.18,0.1,0.1
-1.68,9.13,1.0124,1.0124
)";

  std::string filepath = CreateTempCsvFile("test_min_width.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.validate_enable = true;
  cfg.min_track_width_m = 0.30;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 2);  // Row with total width < 0.30 skipped
  EXPECT_EQ(repo.rows_skipped(), 1);
}

// ============================================================================
// Test 6: Validation - max width constraint
// ============================================================================
TEST_F(PathRepositoryTest, ValidationMaxWidthConstraint) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
-1.63,9.23,0.9925,0.9925
-1.63,9.18,10.0,0.5
-1.68,9.13,1.0124,1.0124
)";

  std::string filepath = CreateTempCsvFile("test_max_width.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.validate_enable = true;
  cfg.max_width_m = 5.0;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 2);  // Row with width > 5.0 skipped
  EXPECT_EQ(repo.rows_skipped(), 1);
}

// ============================================================================
// Test 7: Validation - XY bounds sanity check
// ============================================================================
TEST_F(PathRepositoryTest, ValidationXYBoundsCheck) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
-1.63,9.23,0.9925,0.9925
50000.0,9.18,1.0000,1.0000
-1.68,9.13,1.0124,1.0124
)";

  std::string filepath = CreateTempCsvFile("test_xy_bounds.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.validate_enable = true;
  cfg.max_abs_xy_m = 1e4;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 2);  // Row with x > max_abs_xy_m skipped
  EXPECT_EQ(repo.rows_skipped(), 1);
}

// ============================================================================
// Test 8: Downsampling - step mode (keep every K-th point)
// ============================================================================
TEST_F(PathRepositoryTest, DownsamplingStepMode) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
1.0,0.0,1.0,1.0
2.0,0.0,1.0,1.0
3.0,0.0,1.0,1.0
4.0,0.0,1.0,1.0
5.0,0.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_step_mode.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 2;  // Keep every 2nd point
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  // Should keep: 0 (first), 2, 4, 5 (last forced)
  EXPECT_EQ(repo.size(), 4);
  EXPECT_NEAR(repo.at(0).x, 0.0f, 1e-5f);
  EXPECT_NEAR(repo.at(1).x, 2.0f, 1e-5f);
  EXPECT_NEAR(repo.at(2).x, 4.0f, 1e-5f);
  EXPECT_NEAR(repo.at(3).x, 5.0f, 1e-5f);
}

// ============================================================================
// Test 9: Downsampling - distance mode (geometry-consistent)
// ============================================================================
TEST_F(PathRepositoryTest, DownsamplingDistanceMode) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
0.1,0.0,1.0,1.0
0.2,0.0,1.0,1.0
0.3,0.0,1.0,1.0
0.4,0.0,1.0,1.0
0.5,0.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_distance_mode.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "distance";
  cfg.sampling_distance_m = 0.25;  // Keep point when distance >= 0.25 m
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  // Should keep: 0.0 (first), 0.3 (>=0.25 from 0), 0.5 (last or >=0.25 from 0.3)
  EXPECT_GE(repo.size(), 2);
  EXPECT_LE(repo.size(), 4);
}

// ============================================================================
// Test 10: Downsampling - always keep first and last points
// ============================================================================
TEST_F(PathRepositoryTest, DownsamplingKeepsFirstAndLastPoints) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
0.01,0.0,1.0,1.0
0.02,0.0,1.0,1.0
10.0,10.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_first_last.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "distance";
  cfg.sampling_distance_m = 5.0;  // Very large distance
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  // Should at least keep first and last
  EXPECT_GE(repo.size(), 2);
  EXPECT_NEAR(repo.at(0).x, 0.0f, 1e-5f);
  EXPECT_NEAR(repo.at(repo.size() - 1).x, 10.0f, 1e-5f);
}

// ============================================================================
// Test 11: Cumulative arc length computation
// ============================================================================
TEST_F(PathRepositoryTest, CumulativeArcLengthComputation) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
3.0,0.0,1.0,1.0
3.0,4.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_arc_length.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 3);
  EXPECT_NEAR(repo.at(0).cumulative_length_s, 0.0f, 1e-5f);
  EXPECT_NEAR(repo.at(1).cumulative_length_s, 3.0f, 1e-5f);
  EXPECT_NEAR(repo.at(2).cumulative_length_s, 7.0f, 1e-5f);  // 3 + 4
  EXPECT_NEAR(repo.total_length_m(), 7.0f, 1e-5f);
}

// ============================================================================
// Test 12: Bounding box computation
// ============================================================================
TEST_F(PathRepositoryTest, BoundingBoxComputation) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
-5.0,-3.0,1.0,1.0
2.0,7.0,1.0,1.0
0.0,0.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_bbox.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_NEAR(repo.min_x(), -5.0f, 1e-5f);
  EXPECT_NEAR(repo.max_x(), 2.0f, 1e-5f);
  EXPECT_NEAR(repo.min_y(), -3.0f, 1e-5f);
  EXPECT_NEAR(repo.max_y(), 7.0f, 1e-5f);
}

// ============================================================================
// Test 13: Bounds-checked access (at method)
// ============================================================================
TEST_F(PathRepositoryTest, BoundsCheckedAccess) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
1.0,1.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_bounds_access.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_NO_THROW(repo.at(0));
  EXPECT_NO_THROW(repo.at(1));
  EXPECT_THROW(repo.at(2), std::out_of_range);
  EXPECT_THROW(repo.at(100), std::out_of_range);
}

// ============================================================================
// Test 14: Pointer-based access (data method)
// ============================================================================
TEST_F(PathRepositoryTest, PointerBasedAccess) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
1.0,1.0,2.0,2.0
)";

  std::string filepath = CreateTempCsvFile("test_ptr_access.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  const PathPoint* data = repo.data();
  ASSERT_NE(data, nullptr);
  EXPECT_NEAR(data[0].x, 0.0f, 1e-5f);
  EXPECT_NEAR(data[1].x, 1.0f, 1e-5f);
  EXPECT_NEAR(data[1].w_right, 2.0f, 1e-5f);
}

// ============================================================================
// Test 15: Nearest index query
// ============================================================================
TEST_F(PathRepositoryTest, NearestIndexQuery) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
1.0,0.0,1.0,1.0
2.0,0.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_nearest.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));

  auto idx = repo.nearestIndex(0.9f, 0.0f);
  ASSERT_TRUE(idx.has_value());
  EXPECT_EQ(idx.value(), 1);  // Closest to (1.0, 0.0)

  idx = repo.nearestIndex(0.1f, 0.0f);
  ASSERT_TRUE(idx.has_value());
  EXPECT_EQ(idx.value(), 0);  // Closest to (0.0, 0.0)
}

// ============================================================================
// Test 16: Non-existent file
// ============================================================================
TEST_F(PathRepositoryTest, NonExistentFile) {
  PathRepository repo;
  Config cfg;
  cfg.path_file = "/tmp/nonexistent_file_12345.csv";

  ASSERT_FALSE(repo.loadFromCsv(cfg.path_file, cfg));
}

// ============================================================================
// Test 17: Fixed buffer size limit (no dynamic allocation)
// ============================================================================
TEST_F(PathRepositoryTest, FixedBufferSizeLimit) {
  // Create a CSV with more rows than max_points
  std::stringstream ss;
  ss << "# x_m,y_m,w_tr_right_m,w_tr_left_m\n";
  for (int i = 0; i < 200; ++i) {
    ss << i << ",0.0,1.0,1.0\n";
  }

  std::string filepath = CreateTempCsvFile("test_buffer_limit.csv", ss.str());

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.max_points = 50;  // Limit to 50 points
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_LE(repo.size(), 50);  // Should not exceed max_points
}

// ============================================================================
// Test 18: Empty CSV (header only)
// ============================================================================
TEST_F(PathRepositoryTest, EmptyCsvHeaderOnly) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
)";

  std::string filepath = CreateTempCsvFile("test_empty.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 0);
}

// ============================================================================
// Test 19: Yaw angle computation
// ============================================================================
TEST_F(PathRepositoryTest, YawAngleComputation) {
  std::string content = R"(# x_m,y_m,w_tr_right_m,w_tr_left_m
0.0,0.0,1.0,1.0
1.0,0.0,1.0,1.0
1.0,1.0,1.0,1.0
)";

  std::string filepath = CreateTempCsvFile("test_yaw.csv", content);

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "step";
  cfg.sampling_step = 1;
  cfg.validate_enable = false;

  ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
  EXPECT_EQ(repo.size(), 3);

  // First point: direction to (1,0) -> yaw = 0
  EXPECT_NEAR(repo.at(0).yaw, 0.0f, 1e-5f);

  // Second point: direction to (1,1) -> yaw = 90 deg = pi/2
  EXPECT_NEAR(repo.at(1).yaw, M_PI / 2.0f, 1e-5f);

  // Third point: direction from (1,0) -> yaw = 90 deg = pi/2
  EXPECT_NEAR(repo.at(2).yaw, M_PI / 2.0f, 1e-5f);
}

// ============================================================================
// Test 20: Real CSV file integration (1201_track.csv)
// ============================================================================
TEST_F(PathRepositoryTest, RealCsvFileIntegration) {
  // Note: This assumes 1201_track.csv exists at the expected path
  std::string filepath = "/home/jba/object_detector/path/1201_track.csv";

  PathRepository repo;
  Config cfg;
  cfg.path_file = filepath;
  cfg.downsample_mode = "distance";
  cfg.sampling_distance_m = 0.20;
  cfg.validate_enable = true;
  cfg.min_track_width_m = 0.30;
  cfg.max_width_m = 5.0;

  // This test may be skipped if file doesn't exist
  if (std::filesystem::exists(filepath)) {
    ASSERT_TRUE(repo.loadFromCsv(filepath, cfg));
    EXPECT_GT(repo.size(), 0);
    EXPECT_LE(repo.size(), 931);  // Original file has ~931 rows
    EXPECT_GT(repo.total_length_m(), 0.0f);
  }
}

// ============================================================================
// Main
// ============================================================================
int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

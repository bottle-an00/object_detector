cmake_minimum_required(VERSION 3.8)
project(object_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Add path_repository library
add_library(path_repository src/path_repository.cpp)
target_include_directories(path_repository PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(scan_preprocessing src/scan_preprocessing.cpp)
target_include_directories(scan_preprocessing PRIVATE include)
ament_target_dependencies(scan_preprocessing
  rclcpp sensor_msgs nav_msgs
)
target_link_libraries(scan_preprocessing path_repository)

# PathPublisher library
add_library(path_publisher_lib src/path_publisher.cpp)

# Include directories for path_publisher_lib
target_include_directories(path_publisher_lib PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(path_publisher_lib
  rclcpp visualization_msgs std_msgs geometry_msgs
)
target_link_libraries(path_publisher_lib path_repository)

# PathPublisher executable
add_executable(path_publisher src/path_publisher_main.cpp)
target_include_directories(path_publisher PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(path_publisher
  rclcpp visualization_msgs std_msgs geometry_msgs
)
target_link_libraries(path_publisher path_publisher_lib)

# Demo/integration test executable
add_executable(path_repository_demo src/path_repository_demo.cpp)
target_link_libraries(path_repository_demo path_repository)
target_include_directories(path_repository_demo PRIVATE include)

# Install library and headers
install(TARGETS path_repository path_publisher_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS path_publisher
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(GTest REQUIRED)
  
  # PathRepository unit tests - standalone executable
  add_executable(path_repository_test src/path_repository_test.cpp)
  target_link_libraries(path_repository_test
    path_repository
    GTest::GTest
    GTest::Main
  )
  target_include_directories(path_repository_test PRIVATE include)
  
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

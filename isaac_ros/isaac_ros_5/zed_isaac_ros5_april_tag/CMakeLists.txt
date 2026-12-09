cmake_minimum_required(VERSION 3.8)
project(zed_isaac_ros5_april_tag)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# Install LAUNCH, CONFIG and RViz files
install(DIRECTORY
  launch config rviz2
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

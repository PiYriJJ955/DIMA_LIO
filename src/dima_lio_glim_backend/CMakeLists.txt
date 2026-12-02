cmake_minimum_required(VERSION 3.16)
project(dima_lio_glim_backend VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io kdtree registration)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(dima_lio REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# The locally installed GLIM/gtsam_points binaries were built against the
# Ubuntu GTSAM package. ROS Humble also ships a different libgtsam.so.4, and
# mixing their headers and libraries causes runtime ABI failures.
set(DIMA_LIO_GLIM_GTSAM_CMAKE_DIR "/usr/lib/cmake" CACHE PATH
  "CMake package root for the GTSAM ABI used to build local GLIM")
if(EXISTS "${DIMA_LIO_GLIM_GTSAM_CMAKE_DIR}/GTSAM/GTSAMConfig.cmake")
  set(GTSAM_DIR "${DIMA_LIO_GLIM_GTSAM_CMAKE_DIR}/GTSAM" CACHE PATH "" FORCE)
  set(GTSAM_UNSTABLE_DIR
    "${DIMA_LIO_GLIM_GTSAM_CMAKE_DIR}/GTSAM_UNSTABLE" CACHE PATH "" FORCE)
endif()
find_package(glim REQUIRED CONFIG)

add_library(dima_lio_glim_backend_core
  src/keyframe_selector.cpp
  src/pose_correction.cpp
  src/glim_frame_adapter.cpp
  src/backend_pipeline.cpp
  src/scan_context.cpp
  src/loop_closure_verifier.cpp
  src/loop_closure_manager.cpp
)
target_include_directories(dima_lio_glim_backend_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(dima_lio_glim_backend_core PUBLIC
  pcl_conversions
  sensor_msgs
  dima_lio
)
target_link_libraries(dima_lio_glim_backend_core PUBLIC
  Eigen3::Eigen
  glim::glim
  ${PCL_LIBRARIES}
)

add_executable(dima_lio_glim_backend_node
  src/backend_node.cpp
  src/backend_main.cpp
)
target_link_libraries(dima_lio_glim_backend_node
  dima_lio_glim_backend_core
)
ament_target_dependencies(dima_lio_glim_backend_node
  ament_index_cpp
  diagnostic_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  rclcpp
  sensor_msgs
  std_srvs
  dima_lio
  tf2_ros
  visualization_msgs
)

install(TARGETS dima_lio_glim_backend_core
  EXPORT export_dima_lio_glim_backend_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS dima_lio_glim_backend_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch rviz LICENSES
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_keyframe_selector test/test_keyframe_selector.cpp)
  target_link_libraries(test_keyframe_selector dima_lio_glim_backend_core)

  ament_add_gtest(test_pose_correction test/test_pose_correction.cpp)
  target_link_libraries(test_pose_correction dima_lio_glim_backend_core)

  ament_add_gtest(test_glim_frame_adapter test/test_glim_frame_adapter.cpp)
  target_link_libraries(test_glim_frame_adapter dima_lio_glim_backend_core)

  ament_add_gtest(test_backend_pipeline test/test_backend_pipeline.cpp)
  target_compile_definitions(test_backend_pipeline PRIVATE
    TEST_GLIM_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config/glim"
  )
  target_link_libraries(test_backend_pipeline dima_lio_glim_backend_core)

  ament_add_gtest(test_scan_context test/test_scan_context.cpp)
  target_link_libraries(test_scan_context dima_lio_glim_backend_core)

  ament_add_gtest(test_loop_closure_verifier
    test/test_loop_closure_verifier.cpp)
  target_link_libraries(test_loop_closure_verifier
    dima_lio_glim_backend_core)

  ament_add_gtest(test_loop_closure_manager
    test/test_loop_closure_manager.cpp)
  target_link_libraries(test_loop_closure_manager
    dima_lio_glim_backend_core)

  set(_glim_test_library_path
    "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}:$ENV{LD_LIBRARY_PATH}")
  set_tests_properties(
    test_keyframe_selector
    test_pose_correction
    test_glim_frame_adapter
    test_backend_pipeline
    test_scan_context
    test_loop_closure_verifier
    test_loop_closure_manager
    PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${_glim_test_library_path}"
  )
endif()

ament_export_targets(export_dima_lio_glim_backend_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 pcl_conversions sensor_msgs dima_lio glim)
ament_package()

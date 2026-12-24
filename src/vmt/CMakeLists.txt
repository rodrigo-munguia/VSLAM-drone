cmake_minimum_required(VERSION 3.8)
project(vmt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# OpenCV: ArUco detection (A2) and PnP / projection (A3a).
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d aruco)

# ROS 2 (sensor integration — vmt_ros / vmt_node only).
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generic processing-control action (A7c). Used by vmt_ros only.
rosidl_generate_interfaces(${PROJECT_NAME} "action/TrackMarkers.action")
rosidl_get_typesupport_target(
  vmt_action_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")

# ---------------------------------------------------------------------------
# vmt_core — ROS-independent library.
# ---------------------------------------------------------------------------
add_library(vmt_core SHARED
  src/vmt_version.cpp
  src/aruco_detector.cpp
  src/aruco_diagnostics.cpp
  src/camera_calibration.cpp
  src/marker_geometry.cpp
  src/square_marker_pnp.cpp
  src/pnp_covariance.cpp
  src/quat_math.cpp
  src/nav_buffer.cpp
  src/camera_extrinsics.cpp
  src/camera_pose_query.cpp
  src/rodrigues_quat.cpp
  src/map_pose_transform.cpp
  src/direct_pose_ekf.cpp
  src/confirmation_evidence.cpp
  src/marker_track_manager.cpp
  src/candidate_selector.cpp
  src/marker_projection.cpp
  src/vmt_processor.cpp)

target_include_directories(vmt_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS})

target_compile_features(vmt_core PUBLIC cxx_std_17)

target_link_libraries(vmt_core
  PUBLIC
    ${OpenCV_LIBS})

# ---------------------------------------------------------------------------
# vmt_ros — ROS adapter (subscriptions, conversions, sync, node).
# ---------------------------------------------------------------------------
add_library(vmt_ros SHARED
  src/ros/vmt_ros_conversions.cpp
  src/ros/split_position_matcher.cpp
  src/ros/pending_image_queue.cpp
  src/ros/pose_covariance_ros.cpp
  src/ros/orientation_uncertainty_viz.cpp
  src/ros/detection_reporting.cpp
  src/ros/vmt_visualization.cpp
  src/ros/vmt_node_params.cpp
  src/ros/frame_diagnostics_reporting.cpp
  src/ros/vmt_node.cpp)

target_include_directories(vmt_ros
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include>)

target_compile_features(vmt_ros PUBLIC cxx_std_17)

target_link_libraries(vmt_ros PUBLIC vmt_core "${vmt_action_typesupport}")

ament_target_dependencies(vmt_ros PUBLIC
  rclcpp
  rclcpp_action
  sensor_msgs
  geometry_msgs
  std_msgs
  builtin_interfaces
  cv_bridge
  tf2
  tf2_ros
  vision_msgs
  visualization_msgs)

add_executable(vmt_node src/ros/vmt_main.cpp)
target_link_libraries(vmt_node PRIVATE vmt_ros)

install(TARGETS vmt_core vmt_ros
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS vmt_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/track_markers_client.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME track_markers_client)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

install(FILES
  src/vmt_version.hpp
  src/aruco_observation.hpp
  src/aruco_detector_config.hpp
  src/aruco_detector.hpp
  src/aruco_diagnostics.hpp
  src/camera_calibration.hpp
  src/marker_geometry.hpp
  src/pnp_pose.hpp
  src/square_marker_pnp.hpp
  src/pnp_covariance.hpp
  src/nav_timestamp.hpp
  src/nav_types.hpp
  src/quat_math.hpp
  src/nav_buffer.hpp
  src/camera_extrinsics.hpp
  src/camera_pose_query.hpp
  src/rodrigues_quat.hpp
  src/map_marker_measurement.hpp
  src/map_pose_transform.hpp
  src/direct_pose_ekf.hpp
  src/marker_identity.hpp
  src/marker_track.hpp
  src/confirmation_evidence.hpp
  src/marker_track_manager.hpp
  src/pose_candidate_set.hpp
  src/candidate_selector.hpp
  src/marker_projection.hpp
  src/vmt_processor.hpp
  DESTINATION include)

install(FILES
  src/ros/vmt_ros_conversions.hpp
  src/ros/split_position_matcher.hpp
  src/ros/pending_image_queue.hpp
  src/ros/pose_covariance_ros.hpp
  src/ros/orientation_uncertainty_viz.hpp
  src/ros/detection_reporting.hpp
  src/ros/frame_diagnostics_reporting.hpp
  src/ros/vmt_visualization.hpp
  src/ros/vmt_node_params.hpp
  src/ros/vmt_node.hpp
  DESTINATION include/ros)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp sensor_msgs geometry_msgs std_msgs builtin_interfaces
  cv_bridge tf2 tf2_ros vision_msgs visualization_msgs
  rclcpp_action rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_vmt_smoke test/test_vmt_smoke.cpp)
    if(TARGET test_vmt_smoke)
      target_link_libraries(test_vmt_smoke vmt_core)
      target_include_directories(test_vmt_smoke PRIVATE src)
    endif()

    ament_add_gtest(test_vmt_opencv_compat test/test_vmt_opencv_compat.cpp)
    if(TARGET test_vmt_opencv_compat)
      target_include_directories(test_vmt_opencv_compat PRIVATE
        ${OpenCV_INCLUDE_DIRS})
      target_link_libraries(test_vmt_opencv_compat ${OpenCV_LIBS})
    endif()

    set(_vmt_evidence_a2
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a2")
    file(MAKE_DIRECTORY "${_vmt_evidence_a2}")

    ament_add_gtest(test_vmt_aruco_detect test/test_vmt_aruco_detect.cpp)
    if(TARGET test_vmt_aruco_detect)
      target_link_libraries(test_vmt_aruco_detect vmt_core)
      target_include_directories(test_vmt_aruco_detect PRIVATE src)
      target_compile_definitions(test_vmt_aruco_detect PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a2}\"")
    endif()

    ament_add_gtest(test_vmt_corner_refinement
      test/test_vmt_corner_refinement.cpp)
    if(TARGET test_vmt_corner_refinement)
      target_link_libraries(test_vmt_corner_refinement vmt_core)
      target_include_directories(test_vmt_corner_refinement PRIVATE src)
    endif()

    set(_vmt_evidence_a3a
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a3a")
    file(MAKE_DIRECTORY "${_vmt_evidence_a3a}")

    ament_add_gtest(test_vmt_square_marker_pnp
      test/test_vmt_square_marker_pnp.cpp)
    if(TARGET test_vmt_square_marker_pnp)
      target_link_libraries(test_vmt_square_marker_pnp vmt_core)
      target_include_directories(test_vmt_square_marker_pnp PRIVATE src)
      target_compile_definitions(test_vmt_square_marker_pnp PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a3a}\"")
    endif()

    set(_vmt_evidence_a3b
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a3b")
    file(MAKE_DIRECTORY "${_vmt_evidence_a3b}")

    ament_add_gtest(test_vmt_pnp_covariance test/test_vmt_pnp_covariance.cpp)
    if(TARGET test_vmt_pnp_covariance)
      target_link_libraries(test_vmt_pnp_covariance vmt_core)
      target_include_directories(test_vmt_pnp_covariance PRIVATE src)
      target_compile_definitions(test_vmt_pnp_covariance PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a3b}\"")
    endif()

    set(_vmt_evidence_a4a
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a4a")
    file(MAKE_DIRECTORY "${_vmt_evidence_a4a}")

    ament_add_gtest(test_vmt_nav_alignment test/test_vmt_nav_alignment.cpp)
    if(TARGET test_vmt_nav_alignment)
      target_link_libraries(test_vmt_nav_alignment vmt_core)
      target_include_directories(test_vmt_nav_alignment PRIVATE src)
      target_compile_definitions(test_vmt_nav_alignment PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a4a}\"")
    endif()

    set(_vmt_evidence_a4b
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a4b")
    file(MAKE_DIRECTORY "${_vmt_evidence_a4b}")

    ament_add_gtest(test_vmt_map_pose_transform
      test/test_vmt_map_pose_transform.cpp)
    if(TARGET test_vmt_map_pose_transform)
      target_link_libraries(test_vmt_map_pose_transform vmt_core)
      target_include_directories(test_vmt_map_pose_transform PRIVATE src)
      target_compile_definitions(test_vmt_map_pose_transform PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a4b}\"")
    endif()

    set(_vmt_evidence_a5a
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a5a")
    file(MAKE_DIRECTORY "${_vmt_evidence_a5a}")

    ament_add_gtest(test_vmt_direct_pose_ekf test/test_vmt_direct_pose_ekf.cpp)
    if(TARGET test_vmt_direct_pose_ekf)
      target_link_libraries(test_vmt_direct_pose_ekf vmt_core)
      target_include_directories(test_vmt_direct_pose_ekf PRIVATE src)
      target_compile_definitions(test_vmt_direct_pose_ekf PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a5a}\"")
    endif()

    set(_vmt_evidence_a5b
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a5b")
    file(MAKE_DIRECTORY "${_vmt_evidence_a5b}")

    ament_add_gtest(test_vmt_direct_pose_measure
      test/test_vmt_direct_pose_measure.cpp)
    if(TARGET test_vmt_direct_pose_measure)
      target_link_libraries(test_vmt_direct_pose_measure vmt_core)
      target_include_directories(test_vmt_direct_pose_measure PRIVATE src)
      target_compile_definitions(test_vmt_direct_pose_measure PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a5b}\"")
    endif()

    set(_vmt_evidence_a6a
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a6a")
    file(MAKE_DIRECTORY "${_vmt_evidence_a6a}")

    ament_add_gtest(test_vmt_marker_track_manager
      test/test_vmt_marker_track_manager.cpp)
    if(TARGET test_vmt_marker_track_manager)
      target_link_libraries(test_vmt_marker_track_manager vmt_core)
      target_include_directories(test_vmt_marker_track_manager PRIVATE src)
      target_compile_definitions(test_vmt_marker_track_manager PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a6a}\"")
    endif()

    set(_vmt_evidence_a8b5a
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a8b5a")
    file(MAKE_DIRECTORY "${_vmt_evidence_a8b5a}")

    ament_add_gtest(test_vmt_confirmation_evidence
      test/test_vmt_confirmation_evidence.cpp TIMEOUT 120)
    if(TARGET test_vmt_confirmation_evidence)
      target_link_libraries(test_vmt_confirmation_evidence vmt_core)
      target_include_directories(test_vmt_confirmation_evidence PRIVATE src)
    endif()

    ament_add_gtest(test_vmt_tentative_expiration
      test/test_vmt_tentative_expiration.cpp TIMEOUT 120)
    if(TARGET test_vmt_tentative_expiration)
      target_link_libraries(test_vmt_tentative_expiration vmt_core)
      target_include_directories(test_vmt_tentative_expiration PRIVATE src)
      target_compile_definitions(test_vmt_tentative_expiration PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a8b5a}\"")
    endif()

    set(_vmt_evidence_a6b
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a6b")
    file(MAKE_DIRECTORY "${_vmt_evidence_a6b}")

    ament_add_gtest(test_vmt_candidate_selection
      test/test_vmt_candidate_selection.cpp)
    if(TARGET test_vmt_candidate_selection)
      target_link_libraries(test_vmt_candidate_selection vmt_core)
      target_include_directories(test_vmt_candidate_selection PRIVATE src)
      target_compile_definitions(test_vmt_candidate_selection PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a6b}\"")
    endif()

    set(_vmt_evidence_a6c
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a6c")
    file(MAKE_DIRECTORY "${_vmt_evidence_a6c}")

    ament_add_gtest(test_vmt_processor test/test_vmt_processor.cpp)
    if(TARGET test_vmt_processor)
      target_link_libraries(test_vmt_processor vmt_core)
      target_include_directories(test_vmt_processor PRIVATE src)
      target_compile_definitions(test_vmt_processor PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a6c}\"")
    endif()

    # --- VMT-IMPL-A7a ROS adapter / sync / integration ---
    set(_vmt_evidence_a7a
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a7a")
    file(MAKE_DIRECTORY "${_vmt_evidence_a7a}")

    ament_add_gtest(test_vmt_ros_conversions
      test/test_vmt_ros_conversions.cpp TIMEOUT 120)
    if(TARGET test_vmt_ros_conversions)
      target_link_libraries(test_vmt_ros_conversions vmt_ros)
      target_include_directories(test_vmt_ros_conversions PRIVATE src)
      target_compile_definitions(test_vmt_ros_conversions PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a7a}\"")
    endif()

    ament_add_gtest(test_vmt_ros_sync
      test/test_vmt_ros_sync.cpp TIMEOUT 120)
    if(TARGET test_vmt_ros_sync)
      target_link_libraries(test_vmt_ros_sync vmt_ros)
      target_include_directories(test_vmt_ros_sync PRIVATE src)
      target_compile_definitions(test_vmt_ros_sync PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a7a}\"")
    endif()

    find_package(rosgraph_msgs REQUIRED)
    ament_add_gtest(test_vmt_ros_node
      test/test_vmt_ros_node.cpp TIMEOUT 180)
    if(TARGET test_vmt_ros_node)
      target_link_libraries(test_vmt_ros_node vmt_ros)
      ament_target_dependencies(test_vmt_ros_node rosgraph_msgs)
      target_include_directories(test_vmt_ros_node PRIVATE src)
      target_compile_definitions(test_vmt_ros_node PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a7a}\"")
    endif()

    # --- VMT-IMPL-A7b detection reporting / visualization ---
    set(_vmt_evidence_a7b
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a7b")
    file(MAKE_DIRECTORY "${_vmt_evidence_a7b}")

    ament_add_gtest(test_vmt_ros_reporting
      test/test_vmt_ros_reporting.cpp TIMEOUT 180)
    if(TARGET test_vmt_ros_reporting)
      target_link_libraries(test_vmt_ros_reporting vmt_ros)
      target_include_directories(test_vmt_ros_reporting PRIVATE src)
      target_compile_definitions(test_vmt_ros_reporting PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a7b}\"")
    endif()

    set(_vmt_evidence_a8a3
      "${CMAKE_CURRENT_SOURCE_DIR}/../../docs/evidence/vmt-impl-a8a3")
    file(MAKE_DIRECTORY "${_vmt_evidence_a8a3}")

    ament_add_gtest(test_vmt_orientation_uncertainty
      test/test_vmt_orientation_uncertainty.cpp TIMEOUT 60)
    if(TARGET test_vmt_orientation_uncertainty)
      target_link_libraries(test_vmt_orientation_uncertainty vmt_ros)
      target_include_directories(test_vmt_orientation_uncertainty PRIVATE src)
      target_compile_definitions(test_vmt_orientation_uncertainty PRIVATE
        "VMT_EVIDENCE_DIR=\"${_vmt_evidence_a8a3}\"")
    endif()
  endif()
endif()

ament_package()

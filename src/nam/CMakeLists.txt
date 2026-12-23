cmake_minimum_required(VERSION 3.8)
project(nam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -g
    -DARMA_DONT_USE_WRAPPER -DARMA_USE_BLAS -DARMA_USE_LAPACK)
endif()

find_package(ament_cmake REQUIRED)
find_package(BLAS REQUIRED)
find_package(LAPACK REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs video features2d)
find_package(cv_bridge REQUIRED)

# Optional: mavros_msgs/Altitude (.relative = navigation Z). When absent the
# adapter falls back to geometry_msgs/PointStamped.z on a dedicated topic.
find_package(mavros_msgs QUIET)
if(mavros_msgs_FOUND)
  message(STATUS "nam: mavros_msgs found -> NAM_HAVE_MAVROS (Altitude.relative)")
else()
  message(STATUS "nam: mavros_msgs not found -> PointStamped altitude only")
endif()

# ROS-independent mathematical / map-core library.
# No rclcpp, OpenCV, LocalSLAM or GlobalSLAM dependencies.
add_library(nam_core SHARED
  src/quaternion_math.cpp
  src/covariance_math.cpp
  src/navigation_model.cpp
  src/navigation_jacobians.cpp
  src/navigation_process_noise.cpp
  src/navigation_measurements.cpp
  src/ahrs_compatibility.cpp
  src/navigation_initialization.cpp
  src/nam_config.cpp
  src/measurement_scheduler.cpp
  src/estimator_cycle.cpp
  src/navigation_measurement_buffer.cpp
  src/navigation_processor.cpp
  src/navigation_filter.cpp
  src/augmented_state_layout.cpp
  src/augmented_prediction.cpp
  src/measurement_correction.cpp
  src/landmark_augmentation.cpp
  src/camera_pose_history.cpp
  src/delayed_triangulation.cpp
  src/landmark_initialization.cpp
  src/progressive_init.cpp
  src/map_management.cpp
  src/camera_model.cpp
  src/camera_distortion.cpp
  src/visual_measurements.cpp
  src/visual_jacobians.cpp
  src/visual_correction.cpp
  src/joint_visual_correction.cpp
  src/visual_frame_correction.cpp
  src/navigation_filter_test_support.cpp
  src/weighted_linear_regression.cpp
  src/historical_attitude_initialization.cpp
  src/historical_position_initialization.cpp
  src/historical_navigation_collector.cpp
  src/historical_navigation_initialization.cpp
  src/navigation_lifecycle.cpp
  src/camera_time_prior.cpp
  src/projection_uncertainty.cpp)

target_include_directories(nam_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include>)

target_compile_features(nam_core PUBLIC cxx_std_17)

target_link_libraries(nam_core
  PUBLIC
    ${BLAS_LIBRARIES}
    ${LAPACK_LIBRARIES})

# OpenCV visual library (ROS-independent). No rclcpp.
add_library(nam_visual SHARED
  src/visual/camera_frame.cpp
  src/visual/image_conversion.cpp
  src/visual/optical_flow_tracker.cpp
  src/visual/detection_mask.cpp
  src/visual/image_motion.cpp
  src/visual/feature_detector.cpp
  src/visual/candidate_track_registry.cpp
  src/visual/pending_frame_store.cpp
  src/visual/mapped_projection.cpp
  src/visual/descriptor_extractor.cpp
  src/visual/landmark_descriptor_store.cpp
  src/visual/mapped_recovery.cpp
  src/visual/visual_frontend.cpp
  src/landmark_init_orchestrator.cpp)

target_include_directories(nam_visual
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS})

target_compile_features(nam_visual PUBLIC cxx_std_17)

target_link_libraries(nam_visual
  PUBLIC
    nam_core
    ${OpenCV_LIBS})

# ROS 2 adapter library (parameters, conversions, odometry output, camera ingest).
# nam_core remains ROS-free and OpenCV-free; nam_visual remains ROS-free.
add_library(nam_ros SHARED
  src/nam_ros_parameters.cpp
  src/nam_ros_conversions.cpp
  src/nam_ros_output.cpp
  src/camera_info_adapter.cpp
  src/nam_node.cpp)

target_include_directories(nam_ros
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include>)

target_compile_features(nam_ros PUBLIC cxx_std_17)

target_link_libraries(nam_ros PUBLIC nam_core nam_visual)

ament_target_dependencies(nam_ros PUBLIC
  rclcpp
  ament_index_cpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  std_srvs
  builtin_interfaces
  cv_bridge)

if(mavros_msgs_FOUND)
  ament_target_dependencies(nam_ros PUBLIC mavros_msgs)
  target_compile_definitions(nam_ros PUBLIC NAM_HAVE_MAVROS=1)
endif()

add_executable(nam_node src/nam_main.cpp)
target_link_libraries(nam_node PRIVATE nam_ros)

install(TARGETS nam_core nam_visual nam_ros
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS nam_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(FILES
  src/nam_types.hpp
  src/quaternion_math.hpp
  src/covariance_math.hpp
  src/navigation_model.hpp
  src/navigation_jacobians.hpp
  src/navigation_process_noise.hpp
  src/navigation_measurements.hpp
  src/ahrs_compatibility.hpp
  src/navigation_initialization.hpp
  src/nam_config.hpp
  src/timestamp.hpp
  src/timestamped_navigation_measurements.hpp
  src/measurement_scheduler.hpp
  src/attitude_scheduler.hpp
  src/navigation_measurement_buffer.hpp
  src/navigation_processor.hpp
  src/navigation_filter.hpp
  src/weighted_linear_regression.hpp
  src/historical_attitude_initialization.hpp
  src/historical_position_initialization.hpp
  src/historical_navigation_collector.hpp
  src/historical_navigation_initialization.hpp
  src/navigation_lifecycle.hpp
  src/nam_ros_parameters.hpp
  src/nam_ros_conversions.hpp
  src/nam_ros_output.hpp
  src/nam_node.hpp
  DESTINATION include)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)

# Library-path environment hook is generated by ament_export_targets(
# HAS_LIBRARY_TARGET) below.

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_nam_navigation_state test/test_nam_navigation_state.cpp)
    if(TARGET test_nam_navigation_state)
      target_link_libraries(test_nam_navigation_state nam_core)
      target_include_directories(test_nam_navigation_state PRIVATE src)
    endif()

    ament_add_gtest(test_nam_quaternion_math test/test_nam_quaternion_math.cpp)
    if(TARGET test_nam_quaternion_math)
      target_link_libraries(test_nam_quaternion_math nam_core)
      target_include_directories(test_nam_quaternion_math PRIVATE src)
    endif()

    ament_add_gtest(test_nam_covariance_normalize
      test/test_nam_covariance_normalize.cpp)
    if(TARGET test_nam_covariance_normalize)
      target_link_libraries(test_nam_covariance_normalize nam_core)
      target_include_directories(test_nam_covariance_normalize PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_model
      test/test_nam_navigation_model.cpp)
    if(TARGET test_nam_navigation_model)
      target_link_libraries(test_nam_navigation_model nam_core)
      target_include_directories(test_nam_navigation_model PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_jacobians
      test/test_nam_navigation_jacobians.cpp)
    if(TARGET test_nam_navigation_jacobians)
      target_link_libraries(test_nam_navigation_jacobians nam_core)
      target_include_directories(test_nam_navigation_jacobians PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_process_noise
      test/test_nam_navigation_process_noise.cpp)
    if(TARGET test_nam_navigation_process_noise)
      target_link_libraries(test_nam_navigation_process_noise nam_core)
      target_include_directories(test_nam_navigation_process_noise PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_filter
      test/test_nam_navigation_filter.cpp)
    if(TARGET test_nam_navigation_filter)
      target_link_libraries(test_nam_navigation_filter nam_core)
      target_include_directories(test_nam_navigation_filter PRIVATE src)
    endif()

    ament_add_gtest(test_nam_augmented_state_layout
      test/test_nam_augmented_state_layout.cpp)
    if(TARGET test_nam_augmented_state_layout)
      target_link_libraries(test_nam_augmented_state_layout nam_core)
      target_include_directories(test_nam_augmented_state_layout PRIVATE src)
    endif()

    ament_add_gtest(test_nam_augmented_predict_correct
      test/test_nam_augmented_predict_correct.cpp)
    if(TARGET test_nam_augmented_predict_correct)
      target_link_libraries(test_nam_augmented_predict_correct nam_core)
      target_include_directories(test_nam_augmented_predict_correct PRIVATE src)
    endif()

    ament_add_gtest(test_nam_landmark_augmentation
      test/test_nam_landmark_augmentation.cpp)
    if(TARGET test_nam_landmark_augmentation)
      target_link_libraries(test_nam_landmark_augmentation nam_core)
      target_include_directories(test_nam_landmark_augmentation PRIVATE src)
    endif()

    ament_add_gtest(test_nam_camera_projection
      test/test_nam_camera_projection.cpp)
    if(TARGET test_nam_camera_projection)
      target_link_libraries(test_nam_camera_projection nam_core)
      target_include_directories(test_nam_camera_projection PRIVATE src)
    endif()

    ament_add_gtest(test_nam_camera_distortion
      test/test_nam_camera_distortion.cpp)
    if(TARGET test_nam_camera_distortion)
      set_tests_properties(test_nam_camera_distortion PROPERTIES TIMEOUT 180)
    endif()

    ament_add_gtest(test_nam_visual_frames
      test/test_nam_visual_frames.cpp)
    if(TARGET test_nam_visual_frames)
      target_link_libraries(test_nam_visual_frames nam_visual)
      target_include_directories(test_nam_visual_frames PRIVATE src)
    endif()

    ament_add_gtest(test_nam_camera_info_adapter
      test/test_nam_camera_info_adapter.cpp)
    if(TARGET test_nam_camera_info_adapter)
      target_link_libraries(test_nam_camera_info_adapter nam_ros)
      target_include_directories(test_nam_camera_info_adapter PRIVATE src)
    endif()

    ament_add_gtest(test_nam_visual_ingest
      test/test_nam_visual_ingest.cpp)
    if(TARGET test_nam_visual_ingest)
      target_link_libraries(test_nam_visual_ingest nam_ros)
      target_include_directories(test_nam_visual_ingest PRIVATE src)
      target_compile_definitions(test_nam_visual_ingest PRIVATE
        NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
        NAM_A31B_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-1b/artifacts"
        NAM_A32_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-2/artifacts"
        NAM_A33_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-3/artifacts")
      set_tests_properties(test_nam_visual_ingest PROPERTIES TIMEOUT 120)
    endif()

    ament_add_gtest(test_nam_optical_flow
      test/test_nam_optical_flow.cpp)
    if(TARGET test_nam_optical_flow)
      target_link_libraries(test_nam_optical_flow nam_visual)
      target_include_directories(test_nam_optical_flow PRIVATE src)
      target_compile_definitions(test_nam_optical_flow PRIVATE
        NAM_A32_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-2/artifacts")
      set_tests_properties(test_nam_optical_flow PROPERTIES TIMEOUT 180)
    endif()

    ament_add_gtest(test_nam_optical_flow_sequences
      test/test_nam_optical_flow_sequences.cpp)
    if(TARGET test_nam_optical_flow_sequences)
      target_link_libraries(test_nam_optical_flow_sequences nam_visual)
      target_include_directories(test_nam_optical_flow_sequences PRIVATE src)
      target_compile_definitions(test_nam_optical_flow_sequences PRIVATE
        NAM_A32_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-2/artifacts"
        NAM_A31B_LIVE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-1b/artifacts/live")
      set_tests_properties(test_nam_optical_flow_sequences PROPERTIES TIMEOUT 300)
    endif()

    ament_add_gtest(test_nam_distorted_tracking_investigation
      test/test_nam_distorted_tracking_investigation.cpp)
    if(TARGET test_nam_distorted_tracking_investigation)
      target_link_libraries(test_nam_distorted_tracking_investigation nam_visual)
      target_include_directories(test_nam_distorted_tracking_investigation PRIVATE src)
      target_compile_definitions(test_nam_distorted_tracking_investigation PRIVATE
        NAM_A33_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-3/artifacts")
      set_tests_properties(test_nam_distorted_tracking_investigation PROPERTIES TIMEOUT 180)
    endif()

    ament_add_gtest(test_nam_visual_frontend
      test/test_nam_visual_frontend.cpp)
    if(TARGET test_nam_visual_frontend)
      target_link_libraries(test_nam_visual_frontend nam_visual)
      target_include_directories(test_nam_visual_frontend PRIVATE src)
      target_compile_definitions(test_nam_visual_frontend PRIVATE
        NAM_A33_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-3/artifacts")
      set_tests_properties(test_nam_visual_frontend PROPERTIES TIMEOUT 120)
    endif()

    ament_add_gtest(test_nam_mapped_tracks
      test/test_nam_mapped_tracks.cpp)
    if(TARGET test_nam_mapped_tracks)
      target_link_libraries(test_nam_mapped_tracks nam_visual)
      target_include_directories(test_nam_mapped_tracks PRIVATE src)
    endif()

    ament_add_gtest(test_nam_map_aware_frontend
      test/test_nam_map_aware_frontend.cpp)
    if(TARGET test_nam_map_aware_frontend)
      target_link_libraries(test_nam_map_aware_frontend nam_visual)
      target_include_directories(test_nam_map_aware_frontend PRIVATE src)
      target_compile_definitions(test_nam_map_aware_frontend PRIVATE
        NAM_A34B_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a3-4b/artifacts")
      set_tests_properties(test_nam_map_aware_frontend PROPERTIES TIMEOUT 120)
    endif()

    ament_add_gtest(test_nam_visual_frontend_sequences
      test/test_nam_visual_frontend_sequences.cpp)
    if(TARGET test_nam_visual_frontend_sequences)
      target_link_libraries(test_nam_visual_frontend_sequences nam_visual)
      target_include_directories(test_nam_visual_frontend_sequences PRIVATE src)
      target_compile_definitions(test_nam_visual_frontend_sequences PRIVATE
        NAM_A33_ARTIFACTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-3/artifacts"
        NAM_A31B_LIVE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../docs/nam-a3-1b/artifacts/live")
      set_tests_properties(test_nam_visual_frontend_sequences PROPERTIES TIMEOUT 300)
    endif()

    ament_add_gtest(test_nam_visual_jacobians
      test/test_nam_visual_jacobians.cpp)
    if(TARGET test_nam_visual_jacobians)
      target_link_libraries(test_nam_visual_jacobians nam_core)
      target_include_directories(test_nam_visual_jacobians PRIVATE src)
    endif()

    ament_add_gtest(test_nam_visual_correction
      test/test_nam_visual_correction.cpp)
    if(TARGET test_nam_visual_correction)
      target_link_libraries(test_nam_visual_correction nam_core)
      target_include_directories(test_nam_visual_correction PRIVATE src)
      target_compile_definitions(test_nam_visual_correction PRIVATE
        NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    set(NAM_SYNTHETIC_SOURCES
      test/synthetic/synthetic_trajectory.cpp
      test/synthetic/synthetic_rng.cpp
      test/synthetic/synthetic_observation.cpp
      test/synthetic/synthetic_metrics.cpp
      test/synthetic/synthetic_experiment.cpp
      test/synthetic/synthetic_diagnostics.cpp)

    function(nam_link_synthetic_gtest target_name test_cpp)
      if(TARGET ${target_name})
        target_sources(${target_name} PRIVATE ${NAM_SYNTHETIC_SOURCES})
        target_link_libraries(${target_name} nam_core)
        target_include_directories(${target_name} PRIVATE src test)
      endif()
    endfunction()

    nam_link_synthetic_gtest(test_nam_camera_distortion
      test/test_nam_camera_distortion.cpp)

    ament_add_gtest(test_nam_synthetic_harness
      test/test_nam_synthetic_harness.cpp)
    nam_link_synthetic_gtest(test_nam_synthetic_harness
      test/test_nam_synthetic_harness.cpp)

    ament_add_gtest(test_nam_synthetic_campaign
      test/test_nam_synthetic_campaign.cpp)
    if(TARGET test_nam_synthetic_campaign)
      set_tests_properties(test_nam_synthetic_campaign PROPERTIES TIMEOUT 300)
    endif()
    nam_link_synthetic_gtest(test_nam_synthetic_campaign
      test/test_nam_synthetic_campaign.cpp)

    ament_add_gtest(test_nam_a2b6a_diagnostics
      test/test_nam_a2b6a_diagnostics.cpp)
    if(TARGET test_nam_a2b6a_diagnostics)
      set_tests_properties(test_nam_a2b6a_diagnostics PROPERTIES TIMEOUT 300)
    endif()
    nam_link_synthetic_gtest(test_nam_a2b6a_diagnostics
      test/test_nam_a2b6a_diagnostics.cpp)

    ament_add_gtest(test_nam_a2b6b_tuning
      test/test_nam_a2b6b_tuning.cpp)
    if(TARGET test_nam_a2b6b_tuning)
      set_tests_properties(test_nam_a2b6b_tuning PROPERTIES TIMEOUT 600)
    endif()
    nam_link_synthetic_gtest(test_nam_a2b6b_tuning
      test/test_nam_a2b6b_tuning.cpp)

    ament_add_gtest(test_nam_navigation_position_update
      test/test_nam_navigation_position_update.cpp)
    if(TARGET test_nam_navigation_position_update)
      target_link_libraries(test_nam_navigation_position_update nam_core)
      target_include_directories(test_nam_navigation_position_update PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_altitude_velocity_update
      test/test_nam_navigation_altitude_velocity_update.cpp)
    if(TARGET test_nam_navigation_altitude_velocity_update)
      target_link_libraries(test_nam_navigation_altitude_velocity_update nam_core)
      target_include_directories(
        test_nam_navigation_altitude_velocity_update PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_attitude_update
      test/test_nam_navigation_attitude_update.cpp)
    if(TARGET test_nam_navigation_attitude_update)
      target_link_libraries(test_nam_navigation_attitude_update nam_core)
      target_include_directories(test_nam_navigation_attitude_update PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_initialization
      test/test_nam_navigation_initialization.cpp)
    if(TARGET test_nam_navigation_initialization)
      target_link_libraries(test_nam_navigation_initialization nam_core)
      target_include_directories(test_nam_navigation_initialization PRIVATE src)
    endif()

    ament_add_gtest(test_nam_config test/test_nam_config.cpp)
    if(TARGET test_nam_config)
      target_link_libraries(test_nam_config nam_core)
      target_include_directories(test_nam_config PRIVATE src)
      target_compile_definitions(test_nam_config PRIVATE
        NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    ament_add_gtest(test_nam_measurement_scheduler
      test/test_nam_measurement_scheduler.cpp)
    if(TARGET test_nam_measurement_scheduler)
      target_link_libraries(test_nam_measurement_scheduler nam_core)
      target_include_directories(test_nam_measurement_scheduler PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_processor
      test/test_nam_navigation_processor.cpp)
    if(TARGET test_nam_navigation_processor)
      target_link_libraries(test_nam_navigation_processor nam_core)
      target_include_directories(test_nam_navigation_processor PRIVATE src)
    endif()

    ament_add_gtest(test_nam_navigation_measurement_buffer
      test/test_nam_navigation_measurement_buffer.cpp)
    if(TARGET test_nam_navigation_measurement_buffer)
      target_link_libraries(test_nam_navigation_measurement_buffer nam_core)
      target_include_directories(
        test_nam_navigation_measurement_buffer PRIVATE src)
    endif()

    ament_add_gtest(test_nam_historical_attitude_initialization
      test/test_nam_historical_attitude_initialization.cpp)
    if(TARGET test_nam_historical_attitude_initialization)
      target_link_libraries(
        test_nam_historical_attitude_initialization nam_core)
      target_include_directories(
        test_nam_historical_attitude_initialization PRIVATE src)
    endif()

    ament_add_gtest(test_nam_historical_position_initialization
      test/test_nam_historical_position_initialization.cpp)
    if(TARGET test_nam_historical_position_initialization)
      target_link_libraries(
        test_nam_historical_position_initialization nam_core)
      target_include_directories(
        test_nam_historical_position_initialization PRIVATE src)
    endif()

    ament_add_gtest(test_nam_historical_navigation_collector
      test/test_nam_historical_navigation_collector.cpp)
    if(TARGET test_nam_historical_navigation_collector)
      target_link_libraries(
        test_nam_historical_navigation_collector nam_core)
      target_include_directories(
        test_nam_historical_navigation_collector PRIVATE src)
      target_compile_definitions(test_nam_historical_navigation_collector PRIVATE
        NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    ament_add_gtest(test_nam_historical_navigation_initialization
      test/test_nam_historical_navigation_initialization.cpp)
    if(TARGET test_nam_historical_navigation_initialization)
      target_link_libraries(
        test_nam_historical_navigation_initialization nam_core)
      target_include_directories(
        test_nam_historical_navigation_initialization PRIVATE src)
      target_compile_definitions(test_nam_historical_navigation_initialization PRIVATE
        NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    ament_add_gtest(test_nam_estimator_cycle
      test/test_nam_estimator_cycle.cpp)
    if(TARGET test_nam_estimator_cycle)
      target_link_libraries(test_nam_estimator_cycle nam_core)
      target_include_directories(test_nam_estimator_cycle PRIVATE src)
      target_compile_definitions(test_nam_estimator_cycle PRIVATE
        NAM_A36A1_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a3-6a-1/artifacts")
      set_tests_properties(test_nam_estimator_cycle PROPERTIES TIMEOUT 120)
    endif()

    ament_add_gtest(test_nam_a36a2_matched
      test/test_nam_a36a2_matched.cpp)
    ament_add_gtest(test_nam_a36b_visual_frame
      test/test_nam_a36b_visual_frame.cpp)
    if(TARGET test_nam_a36b_visual_frame)
      target_link_libraries(test_nam_a36b_visual_frame nam_core)
      target_include_directories(test_nam_a36b_visual_frame PRIVATE src)
    endif()

    ament_add_gtest(test_nam_a37_map_refinement
      test/test_nam_a37_map_refinement.cpp)
    if(TARGET test_nam_a37_map_refinement)
      target_link_libraries(test_nam_a37_map_refinement nam_visual)
      target_include_directories(test_nam_a37_map_refinement PRIVATE src)
      target_compile_definitions(test_nam_a37_map_refinement PRIVATE
        NAM_A37_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a3-7/artifacts")
      set_tests_properties(test_nam_a37_map_refinement PROPERTIES TIMEOUT 180)
    endif()

    ament_add_gtest(test_nam_a38_joint_visual
      test/test_nam_a38_joint_visual.cpp)
    if(TARGET test_nam_a38_joint_visual)
      target_link_libraries(test_nam_a38_joint_visual nam_core)
      target_include_directories(test_nam_a38_joint_visual PRIVATE src)
      target_compile_definitions(test_nam_a38_joint_visual PRIVATE
        NAM_A38_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a3-8/artifacts")
      set_tests_properties(test_nam_a38_joint_visual PROPERTIES TIMEOUT 300)
    endif()

    ament_add_gtest(test_nam_a4_landmark_init
      test/test_nam_a4_landmark_init.cpp)
    if(TARGET test_nam_a4_landmark_init)
      target_link_libraries(test_nam_a4_landmark_init nam_core)
      target_include_directories(test_nam_a4_landmark_init PRIVATE src)
      target_compile_definitions(test_nam_a4_landmark_init PRIVATE
        NAM_A4_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a4/artifacts")
      set_tests_properties(test_nam_a4_landmark_init PROPERTIES TIMEOUT 180)
    endif()

    ament_add_gtest(test_nam_qa_a1_progressive_init
      test/test_nam_qa_a1_progressive_init.cpp)
    if(TARGET test_nam_qa_a1_progressive_init)
      # nam_visual: covers the orchestrator as well as the nam_core filter bank.
      target_link_libraries(test_nam_qa_a1_progressive_init nam_visual)
      target_include_directories(test_nam_qa_a1_progressive_init PRIVATE src)
      set_tests_properties(test_nam_qa_a1_progressive_init PROPERTIES TIMEOUT 120)
    endif()

    ament_add_gtest(test_nam_qa_a2a_correspondence
      test/test_nam_qa_a2a_correspondence.cpp)
    if(TARGET test_nam_qa_a2a_correspondence)
      target_link_libraries(test_nam_qa_a2a_correspondence nam_visual)
      target_include_directories(test_nam_qa_a2a_correspondence PRIVATE src)
      set_tests_properties(test_nam_qa_a2a_correspondence PROPERTIES TIMEOUT 120)
    endif()

    ament_add_gtest(test_nam_a5_map_management
      test/test_nam_a5_map_management.cpp)
    if(TARGET test_nam_a5_map_management)
      # nam_ros: includes one end-to-end NamNode mapping test.
      target_link_libraries(test_nam_a5_map_management nam_ros)
      target_include_directories(test_nam_a5_map_management PRIVATE src)
      target_compile_definitions(test_nam_a5_map_management PRIVATE
        NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
      set_tests_properties(test_nam_a5_map_management PROPERTIES TIMEOUT 180)
    endif()
    if(TARGET test_nam_a36a2_matched)
      target_link_libraries(test_nam_a36a2_matched nam_core)
      target_include_directories(test_nam_a36a2_matched PRIVATE src)
      set_tests_properties(test_nam_a36a2_matched PROPERTIES TIMEOUT 120)
    endif()

    ament_add_gtest(test_nam_navigation_lifecycle
      test/test_nam_navigation_lifecycle.cpp)
    if(TARGET test_nam_navigation_lifecycle)
      target_link_libraries(test_nam_navigation_lifecycle nam_core)
      target_include_directories(test_nam_navigation_lifecycle PRIVATE src)
      target_compile_definitions(test_nam_navigation_lifecycle PRIVATE
        NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    endif()

    ament_add_gtest(test_nam_camera_time_prior
      test/test_nam_camera_time_prior.cpp)
    if(TARGET test_nam_camera_time_prior)
      target_link_libraries(test_nam_camera_time_prior nam_core)
      target_include_directories(test_nam_camera_time_prior PRIVATE src)
      target_compile_definitions(test_nam_camera_time_prior PRIVATE
        NAM_A34A_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a3-4a/artifacts")
    endif()

    ament_add_gtest(test_nam_projection_uncertainty
      test/test_nam_projection_uncertainty.cpp)
    if(TARGET test_nam_projection_uncertainty)
      target_link_libraries(test_nam_projection_uncertainty nam_core)
      target_include_directories(test_nam_projection_uncertainty PRIVATE src)
      target_compile_definitions(test_nam_projection_uncertainty PRIVATE
        NAM_A35_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a3-5/artifacts")
    endif()

    ament_add_gtest(test_nam_descriptor_recovery
      test/test_nam_descriptor_recovery.cpp)
    if(TARGET test_nam_descriptor_recovery)
      target_link_libraries(test_nam_descriptor_recovery nam_visual)
      target_include_directories(test_nam_descriptor_recovery PRIVATE src)
      target_compile_definitions(test_nam_descriptor_recovery PRIVATE
        NAM_A35_ARTIFACTS_DIR="${CMAKE_SOURCE_DIR}/../../docs/nam-a3-5/artifacts")
    endif()

    # --- NAM-A2a.6c ROS adapter tests (nam_ros) ---
    foreach(_nam_ros_test
        test_nam_ros_parameters
        test_nam_ros_conversions
        test_nam_ros_output
        test_nam_ros_smoke)
      ament_add_gtest(${_nam_ros_test} test/${_nam_ros_test}.cpp TIMEOUT 120)
      if(TARGET ${_nam_ros_test})
        target_link_libraries(${_nam_ros_test} nam_ros)
        target_include_directories(${_nam_ros_test} PRIVATE src)
        target_compile_definitions(${_nam_ros_test} PRIVATE
          NAM_SOURCE_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
      endif()
    endforeach()
  endif()
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  BLAS LAPACK rclcpp ament_index_cpp sensor_msgs geometry_msgs nav_msgs std_msgs std_srvs
  builtin_interfaces)
if(mavros_msgs_FOUND)
  ament_export_dependencies(mavros_msgs)
endif()

ament_package()

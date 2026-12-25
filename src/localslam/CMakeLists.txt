cmake_minimum_required(VERSION 3.8)
project(localslam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -g -fpermissive -DARMA_DONT_USE_WRAPPER -DARMA_USE_BLAS -DARMA_USE_LAPACK)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcutils REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)
find_package(BLAS REQUIRED)
find_package(LAPACK REQUIRED)

include_directories(include)

set(SOURCE_FILES
  src/localslam_component.cpp
  src/sensors_callbacks.cpp
  src/sensor_conversions.cpp
  src/odometry_conversions.cpp
  src/odometry_conversions_quat.cpp
  src/ekf.cpp
  src/ekf_prediction.cpp
  ../common/Transforms/Euler_to_Ra2b.cpp
  ../common/Transforms/Ra2b_TO_Quat_a2b.cpp
  ../common/Transforms/quaternion_math.cpp
  src/ekf_attitude_update.cpp
  ../common/Transforms/AngleWrap.cpp
  src/ekf_speed_update.cpp
  ../common/Transforms/quat2R.cpp
  src/ekf_altitude_update.cpp
  src/ekf_position_xy_update.cpp
  src/ekf_rangetobase_update.cpp
  src/ekf_visual_update.cpp
  src/ekf_visual_aux_methods.cpp
  src/ekf_visual_shared_orb.cpp
  ../common/anms/anms.cpp
  ../common/Vision/vision.cpp
  src/ekf_Jacobians.cpp
  src/ekf_quat_prediction.cpp
  src/ekf_quat_attitude.cpp
  src/ekf_quat_visual.cpp
  src/ekf_quat_init.cpp
  src/ekf_quat_ingress.cpp
  src/ekf_quat_system_init.cpp
  src/ekf_visual_init_feats.cpp
  src/ekf_visual_match_feats.cpp
  src/ekf_visual_delete_feats.cpp
  src/ekf_visual_update_WO_validation.cpp
  src/ekf_visual_update_With_validation.cpp
  src/ekf_visual_hyp_block.cpp
  src/ekf_visual_batch_block.cpp
  src/parameters.cpp
  src/time_diag.cpp
  src/pending_latest_slots.cpp
  src/opencv_thread_config.cpp
  src/blas_runtime_report.cpp)

add_library(localslam_component SHARED ${SOURCE_FILES})

target_compile_definitions(localslam_component
  PRIVATE "COMPOSITION_BUILDING_DLL")

ament_target_dependencies(localslam_component
  "interfaces"
  "rclcpp"
  "rclcpp_components"
  "std_msgs"
  "std_srvs"
  "OpenCV"
  "cv_bridge"
  "sensor_msgs"
  "geometry_msgs"
  "nav_msgs"
  "mavros_msgs"
  "Threads"
  "tf2"
  "tf2_ros"
  "BLAS"
  "LAPACK")

rclcpp_components_register_nodes(localslam_component "localslam::EKFslam")

# dlsym for optional OpenBLAS runtime queries (Linux).
if(UNIX AND NOT APPLE)
  target_link_libraries(localslam_component dl)
endif()

if(NOT WIN32)
  ament_environment_hooks(
    "${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
endif()

install(TARGETS
  localslam_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Standalone launch + config (no ekf_monoslam_bringup required).
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.py")
# Ensure blas_env.py is installed with launch (DIRECTORY already covers *.py).

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_sensor_conversions test/test_sensor_conversions.cpp
      src/sensor_conversions.cpp
      ../common/Transforms/Euler_to_Ra2b.cpp)
    if(TARGET test_sensor_conversions)
      ament_target_dependencies(test_sensor_conversions
        sensor_msgs
        geometry_msgs
        mavros_msgs
        tf2
        std_msgs)
      target_include_directories(test_sensor_conversions PRIVATE src)
    endif()

    ament_add_gtest(test_opencv_num_threads test/test_opencv_num_threads.cpp
      src/opencv_thread_config.cpp)
    if(TARGET test_opencv_num_threads)
      ament_target_dependencies(test_opencv_num_threads OpenCV rclcpp)
      target_include_directories(test_opencv_num_threads PRIVATE src)
    endif()

    ament_add_gtest(test_blas_runtime_report test/test_blas_runtime_report.cpp
      src/blas_runtime_report.cpp)
    if(TARGET test_blas_runtime_report)
      ament_target_dependencies(test_blas_runtime_report rclcpp)
      target_include_directories(test_blas_runtime_report PRIVATE src)
      if(UNIX AND NOT APPLE)
        target_link_libraries(test_blas_runtime_report dl)
      endif()
    endif()

    ament_add_gtest(test_range_acceptance_params
      test/test_range_acceptance_params.cpp)
    if(TARGET test_range_acceptance_params)
      ament_target_dependencies(test_range_acceptance_params rclcpp)
      target_include_directories(test_range_acceptance_params PRIVATE src)
    endif()

    ament_add_gtest(test_odometry_conversions test/test_odometry_conversions.cpp
      src/odometry_conversions.cpp
      ../common/Transforms/Euler_to_Ra2b.cpp)
    if(TARGET test_odometry_conversions)
      ament_target_dependencies(test_odometry_conversions tf2)
      target_include_directories(test_odometry_conversions PRIVATE src)
    endif()

    ament_add_gtest(test_map_path_conversions test/test_map_path_conversions.cpp)
    if(TARGET test_map_path_conversions)
      ament_target_dependencies(test_map_path_conversions
        sensor_msgs
        nav_msgs
        geometry_msgs
        std_msgs)
      target_include_directories(test_map_path_conversions PRIVATE src)
    endif()

    ament_add_gtest(test_cl_radius test/test_cl_radius.cpp)
    if(TARGET test_cl_radius)
      target_include_directories(test_cl_radius PRIVATE src)
    endif()

    ament_add_gtest(test_camera_calibration test/test_camera_calibration.cpp)
    if(TARGET test_camera_calibration)
      ament_target_dependencies(test_camera_calibration sensor_msgs std_msgs)
      target_include_directories(test_camera_calibration PRIVATE src)
    endif()

    ament_add_gtest(test_pressure_altitude test/test_pressure_altitude.cpp)
    if(TARGET test_pressure_altitude)
      ament_target_dependencies(test_pressure_altitude sensor_msgs std_msgs)
      target_include_directories(test_pressure_altitude PRIVATE src)
    endif()

    ament_add_gtest(test_lc_test_a1_drift_inject test/test_lc_test_a1_drift_inject.cpp)
    if(TARGET test_lc_test_a1_drift_inject)
      target_include_directories(test_lc_test_a1_drift_inject PRIVATE src)
    endif()

    ament_add_gtest(test_ls_pos_update_policy test/test_ls_pos_update_policy.cpp)
    if(TARGET test_ls_pos_update_policy)
      target_include_directories(test_ls_pos_update_policy PRIVATE src ../common)
    endif()

    ament_add_gtest(test_ls_pos_apply_policy test/test_ls_pos_apply_policy.cpp)
    if(TARGET test_ls_pos_apply_policy)
      target_include_directories(test_ls_pos_apply_policy PRIVATE src)
    endif()

    # E5e-A3a: Euler P = diagmat(p_ini) regression (links estimator library).
    ament_add_gtest(test_euler_cov_init test/test_euler_cov_init.cpp)
    if(TARGET test_euler_cov_init)
      target_link_libraries(test_euler_cov_init localslam_component)
      target_include_directories(test_euler_cov_init PRIVATE src ../common)
    endif()
    ament_add_gtest(test_sigma_att_yaw_a1c test/test_sigma_att_yaw_a1c.cpp)
    if(TARGET test_sigma_att_yaw_a1c)
      target_include_directories(test_sigma_att_yaw_a1c PRIVATE src)
    endif()
    ament_add_gtest(test_historical_orientation_a2 test/test_historical_orientation_a2.cpp)
    if(TARGET test_historical_orientation_a2)
      target_include_directories(test_historical_orientation_a2 PRIVATE src)
    endif()
    ament_add_gtest(test_init_mode_c1_a2 test/test_init_mode_c1_a2.cpp)
    if(TARGET test_init_mode_c1_a2)
      target_link_libraries(test_init_mode_c1_a2 localslam_component)
      target_include_directories(test_init_mode_c1_a2 PRIVATE src ../common)
    endif()
    ament_add_gtest(test_historical_external_xy_a3 test/test_historical_external_xy_a3.cpp)
    if(TARGET test_historical_external_xy_a3)
      target_include_directories(test_historical_external_xy_a3 PRIVATE src)
    endif()
    ament_add_gtest(test_external_xy_ekf_a3 test/test_external_xy_ekf_a3.cpp)
    if(TARGET test_external_xy_ekf_a3)
      target_link_libraries(test_external_xy_ekf_a3 localslam_component)
      target_include_directories(test_external_xy_ekf_a3 PRIVATE src ../common)
    endif()
    ament_add_gtest(test_mode2_lifecycle_a4 test/test_mode2_lifecycle_a4.cpp)
    if(TARGET test_mode2_lifecycle_a4)
      target_link_libraries(test_mode2_lifecycle_a4 localslam_component)
      target_include_directories(test_mode2_lifecycle_a4 PRIVATE src ../common)
    endif()
    ament_add_gtest(test_deferred_reinit_history_a7vb
      test/test_deferred_reinit_history_a7vb.cpp)
    if(TARGET test_deferred_reinit_history_a7vb)
      target_link_libraries(test_deferred_reinit_history_a7vb localslam_component)
      target_include_directories(test_deferred_reinit_history_a7vb PRIVATE src ../common)
      ament_target_dependencies(test_deferred_reinit_history_a7vb rclcpp)
    endif()
    ament_add_gtest(test_initialization_epoch_a5d test/test_initialization_epoch_a5d.cpp)
    if(TARGET test_initialization_epoch_a5d)
      target_link_libraries(test_initialization_epoch_a5d localslam_component)
      target_include_directories(test_initialization_epoch_a5d PRIVATE src ../common)
    endif()

    # E5e-G2: horizontal-plane range init geometry + Jacobian finite differences.
    ament_add_gtest(test_range_horizontal_plane_init
      test/test_range_horizontal_plane_init.cpp)
    if(TARGET test_range_horizontal_plane_init)
      target_link_libraries(test_range_horizontal_plane_init localslam_component)
      target_include_directories(test_range_horizontal_plane_init PRIVATE src ../common)
    endif()

    # LSLAM-OPT-A4: remaining Jacobian FD / augmentation audits.
    ament_add_gtest(test_jacobian_audit_a4 test/test_jacobian_audit_a4.cpp)
    if(TARGET test_jacobian_audit_a4)
      target_link_libraries(test_jacobian_audit_a4 localslam_component)
      target_include_directories(test_jacobian_audit_a4 PRIVATE src ../common)
    endif()

    # LSLAM-DYNAMIC-CONSISTENCY-A2: Jac_e_uv_XYZ FD + attitude coupling.
    ament_add_gtest(test_visual_jacobian_attitude_coupling_a2
      test/test_visual_jacobian_attitude_coupling_a2.cpp)
    if(TARGET test_visual_jacobian_attitude_coupling_a2)
      target_link_libraries(test_visual_jacobian_attitude_coupling_a2 localslam_component)
      target_include_directories(test_visual_jacobian_attitude_coupling_a2 PRIVATE src ../common)
    endif()

    # LSLAM-DYNAMIC-CONSISTENCY-A2.2: FeatPrediction hi(1) = PredictedPoint.y.
    ament_add_gtest(test_ransac_feat_prediction_a2_2
      test/test_ransac_feat_prediction_a2_2.cpp)
    if(TARGET test_ransac_feat_prediction_a2_2)
      target_link_libraries(test_ransac_feat_prediction_a2_2 localslam_component)
      target_include_directories(test_ransac_feat_prediction_a2_2 PRIVATE src ../common)
    endif()

    # LSLAM-PERF-I1a: block-wise RANSAC hypothesis gain vs dense reference.
    ament_add_gtest(test_perf_i1a_hyp_block test/test_perf_i1a_hyp_block.cpp)
    if(TARGET test_perf_i1a_hyp_block)
      target_link_libraries(test_perf_i1a_hyp_block localslam_component)
      target_include_directories(test_perf_i1a_hyp_block PRIVATE src ../common)
    endif()

    # LSLAM-PERF-I1b: structured batch visual EKF vs dense reference.
    ament_add_gtest(test_perf_i1b_batch_block test/test_perf_i1b_batch_block.cpp)
    if(TARGET test_perf_i1b_batch_block)
      target_link_libraries(test_perf_i1b_batch_block localslam_component)
      target_include_directories(test_perf_i1b_batch_block PRIVATE src ../common)
    endif()

    ament_add_gtest(test_perf_i3a_copy_opt test/test_perf_i3a_copy_opt.cpp)
    if(TARGET test_perf_i3a_copy_opt)
      target_link_libraries(test_perf_i3a_copy_opt localslam_component)
      target_include_directories(test_perf_i3a_copy_opt PRIVATE src ../common)
    endif()

    ament_add_gtest(test_perf_i4c_shared_orb test/test_perf_i4c_shared_orb.cpp)
    if(TARGET test_perf_i4c_shared_orb)
      target_link_libraries(test_perf_i4c_shared_orb localslam_component)
      target_include_directories(test_perf_i4c_shared_orb PRIVATE src ../common)
    endif()

    ament_add_gtest(test_time_diag test/test_time_diag.cpp
      src/time_diag.cpp)
    if(TARGET test_time_diag)
      target_include_directories(test_time_diag PRIVATE src)
    endif()

    # LSLAM-TIME-B1: timestamp helpers + temporal state foundations.
    ament_add_gtest(test_timestamp_b1 test/test_timestamp_b1.cpp)
    if(TARGET test_timestamp_b1)
      target_link_libraries(test_timestamp_b1 localslam_component)
      ament_target_dependencies(test_timestamp_b1
        sensor_msgs
        geometry_msgs
        mavros_msgs
        tf2
        std_msgs)
      target_include_directories(test_timestamp_b1 PRIVATE src ../common)
    endif()

    # LSLAM-TIME-B2: Gate A prediction math + measurement-time temporal tests.
    ament_add_gtest(test_prediction_b2_math test/test_prediction_b2_math.cpp)
    if(TARGET test_prediction_b2_math)
      target_link_libraries(test_prediction_b2_math localslam_component)
      target_include_directories(test_prediction_b2_math PRIVATE src ../common)
    endif()

    # LSLAM-OPT-A1: discrete prediction Jacobian FD + covariance reference.
    ament_add_gtest(test_prediction_jacobian_a1 test/test_prediction_jacobian_a1.cpp)
    if(TARGET test_prediction_jacobian_a1)
      target_link_libraries(test_prediction_jacobian_a1 localslam_component)
      target_include_directories(test_prediction_jacobian_a1 PRIVATE src ../common)
    endif()

    # LSLAM-QUAT-A2: common quaternion mathematics (NAM-adapted, ROS-free).
    ament_add_gtest(test_common_quaternion_math test/test_common_quaternion_math.cpp
      ../common/Transforms/quaternion_math.cpp)
    if(TARGET test_common_quaternion_math)
      target_include_directories(test_common_quaternion_math PRIVATE src ../common)
      target_link_libraries(test_common_quaternion_math ${BLAS_LIBRARIES} ${LAPACK_LIBRARIES})
    endif()

    # LSLAM-QUAT-A2: Attitude_representation config, readiness gate, state layout.
    ament_add_gtest(test_attitude_representation_a2
      test/test_attitude_representation_a2.cpp)
    if(TARGET test_attitude_representation_a2)
      target_include_directories(test_attitude_representation_a2 PRIVATE src ../common)
    endif()

    # LSLAM-QUAT-A2: Euler/quat frame compatibility + sensor D boundary.
    ament_add_gtest(test_quat_frame_compat_a2 test/test_quat_frame_compat_a2.cpp
      ../common/Transforms/quaternion_math.cpp
      ../common/Transforms/Euler_to_Ra2b.cpp
      ../common/Transforms/Ra2b_TO_Quat_a2b.cpp)
    if(TARGET test_quat_frame_compat_a2)
      target_include_directories(test_quat_frame_compat_a2 PRIVATE src ../common)
      target_link_libraries(test_quat_frame_compat_a2 ${BLAS_LIBRARIES} ${LAPACK_LIBRARIES})
    endif()

    # LSLAM-QUAT-A3: nav→body quaternion prediction, F FD, equivalence, aug P.
    ament_add_gtest(test_quat_prediction_a3 test/test_quat_prediction_a3.cpp)
    if(TARGET test_quat_prediction_a3)
      target_link_libraries(test_quat_prediction_a3 localslam_component)
      target_include_directories(test_quat_prediction_a3 PRIVATE src ../common)
    endif()

    # LSLAM-QUAT-A4: attitude observation, H FD, normalize, aux hooks.
    ament_add_gtest(test_quat_attitude_a4 test/test_quat_attitude_a4.cpp)
    if(TARGET test_quat_attitude_a4)
      target_link_libraries(test_quat_attitude_a4 localslam_component)
      target_include_directories(test_quat_attitude_a4 PRIVATE src ../common)
    endif()

    # LSLAM-QUAT-A5: quaternion visual observation Jacobians + correction.
    ament_add_gtest(test_quat_visual_a5 test/test_quat_visual_a5.cpp)
    if(TARGET test_quat_visual_a5)
      target_link_libraries(test_quat_visual_a5 localslam_component)
      target_include_directories(test_quat_visual_a5 PRIVATE src ../common)
    endif()

    # LSLAM-QUAT-A6: quaternion feature initialization Jacobians + augmentation.
    ament_add_gtest(test_quat_init_a6 test/test_quat_init_a6.cpp)
    if(TARGET test_quat_init_a6)
      target_link_libraries(test_quat_init_a6 localslam_component)
      target_include_directories(test_quat_init_a6 PRIVATE src ../common)
    endif()

    ament_add_gtest(test_quat_system_init_a7a test/test_quat_system_init_a7a.cpp)
    if(TARGET test_quat_system_init_a7a)
      target_link_libraries(test_quat_system_init_a7a localslam_component)
      target_include_directories(test_quat_system_init_a7a PRIVATE src ../common)
    endif()

    ament_add_gtest(test_quat_operational_a7b test/test_quat_operational_a7b.cpp)
    if(TARGET test_quat_operational_a7b)
      target_link_libraries(test_quat_operational_a7b localslam_component)
      target_include_directories(test_quat_operational_a7b PRIVATE src ../common)
    endif()

    ament_add_gtest(test_quat_integration_a8 test/test_quat_integration_a8.cpp)
    if(TARGET test_quat_integration_a8)
      target_link_libraries(test_quat_integration_a8 localslam_component)
      target_include_directories(test_quat_integration_a8 PRIVATE src ../common)
    endif()

    ament_add_gtest(test_ekf_measurement_time_b2 test/test_ekf_measurement_time_b2.cpp)
    if(TARGET test_ekf_measurement_time_b2)
      target_link_libraries(test_ekf_measurement_time_b2 localslam_component)
      target_include_directories(test_ekf_measurement_time_b2 PRIVATE src ../common)
    endif()

  ament_add_gtest(test_prediction_config test/test_prediction_config.cpp)
  if(TARGET test_prediction_config)
    target_include_directories(test_prediction_config PRIVATE src)
  endif()

  ament_add_gtest(test_pending_latest_b3d test/test_pending_latest_b3d.cpp)
  if(TARGET test_pending_latest_b3d)
    target_link_libraries(test_pending_latest_b3d localslam_component)
    target_include_directories(test_pending_latest_b3d PRIVATE src ../common)
  endif()

  ament_add_gtest(test_ekf_prediction_only_b3e test/test_ekf_prediction_only_b3e.cpp)
  if(TARGET test_ekf_prediction_only_b3e)
    target_link_libraries(test_ekf_prediction_only_b3e localslam_component)
    target_include_directories(test_ekf_prediction_only_b3e PRIVATE src ../common)
  endif()

  ament_add_gtest(test_ekf_unified_cycle_b3e1 test/test_ekf_unified_cycle_b3e1.cpp)
  if(TARGET test_ekf_unified_cycle_b3e1)
    target_link_libraries(test_ekf_unified_cycle_b3e1 localslam_component)
    target_include_directories(test_ekf_unified_cycle_b3e1 PRIVATE src ../common)
  endif()

  ament_add_gtest(test_ekf_regular_cycle_b3e2b test/test_ekf_regular_cycle_b3e2b.cpp)
  if(TARGET test_ekf_regular_cycle_b3e2b)
    target_link_libraries(test_ekf_regular_cycle_b3e2b localslam_component)
    target_include_directories(test_ekf_regular_cycle_b3e2b PRIVATE src ../common)
  endif()

  ament_add_gtest(test_ekf_regular_cycle_b3e2c test/test_ekf_regular_cycle_b3e2c.cpp)
  if(TARGET test_ekf_regular_cycle_b3e2c)
    target_link_libraries(test_ekf_regular_cycle_b3e2c localslam_component)
    target_include_directories(test_ekf_regular_cycle_b3e2c PRIVATE src ../common)
  endif()

  ament_add_gtest(test_time_e2_horizon_retention test/test_time_e2_horizon_retention.cpp)
  if(TARGET test_time_e2_horizon_retention)
    target_link_libraries(test_time_e2_horizon_retention localslam_component)
    target_include_directories(test_time_e2_horizon_retention PRIVATE src ../common)
  endif()

  ament_add_gtest(test_visual_publication_d2a test/test_visual_publication_d2a.cpp)
  if(TARGET test_visual_publication_d2a)
    target_link_libraries(test_visual_publication_d2a localslam_component)
    target_include_directories(test_visual_publication_d2a PRIVATE src ../common)
    ament_target_dependencies(test_visual_publication_d2a OpenCV)
  endif()
  endif()
endif()

ament_package()

/**
 * NAM-A2a.6b0: configuration foundation — mapping, validation, integration.
 */

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_initialization.hpp"
#include "navigation_process_noise.hpp"
#include "quaternion_math.hpp"

using nam::AccelerationNoiseConfig;
using nam::InitializationReadiness;
using nam::MeasurementUpdateStatus;
using nam::MotionModelConfig;
using nam::NamConfig;
using nam::NamConfigStatus;
using nam::NavigationFilter;
using nam::NavigationInitializationMeasurements;
using nam::NavigationState;
using nam::assign_nam_config;
using nam::kDefaultAttitudeUpdateFrequencyHz;
using nam::kNavStateDim;
using nam::kVelIdx0;
using nam::nam_params_yaml_contains_required_keys;
using nam::nam_params_yaml_filename;
using nam::quat_identity;
using nam::validate_nam_config;

namespace
{

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

arma::mat eye13()
{
  return arma::eye(kNavStateDim, kNavStateDim);
}

std::string load_shipped_yaml()
{
#ifndef NAM_SOURCE_CONFIG_DIR
#error "NAM_SOURCE_CONFIG_DIR must be defined for config tests"
#endif
  const std::string path =
    std::string(NAM_SOURCE_CONFIG_DIR) + "/" + nam_params_yaml_filename();
  std::ifstream in(path);
  EXPECT_TRUE(in.good()) << path;
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

}  // namespace

TEST(NamConfigFile, ShippedYamlHasRequiredKeysAndDefaults)
{
  const std::string yaml = load_shipped_yaml();
  EXPECT_TRUE(nam_params_yaml_contains_required_keys(yaml));
  EXPECT_NE(yaml.find("PROVISIONAL"), std::string::npos);
  EXPECT_NE(yaml.find("Attitude_update_frequency_Hz: 50"), std::string::npos);
  EXPECT_NE(yaml.find("Measurement_reorder_window_ms:"), std::string::npos);
  EXPECT_NE(yaml.find("Measurement_buffer_max_size:"), std::string::npos);
}

TEST(NamConfigDefaults, BufferingProvisionalDefaults)
{
  const NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_DOUBLE_EQ(c.measurement_buffering.Measurement_reorder_window_ms, 40.0);
  EXPECT_EQ(c.measurement_buffering.Measurement_buffer_max_size, 256);
  EXPECT_TRUE(c.measurement_buffering.is_valid());
  const auto bc = c.buffer_config();
  EXPECT_EQ(bc.reorder_window_ns, 40000000LL);
  EXPECT_EQ(bc.max_pending, 256u);
}

TEST(NamConfigDefaults, ShippedDefaultsValidAndMatchAgreedFrequency)
{
  const NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_EQ(validate_nam_config(c), NamConfigStatus::Ok);
  EXPECT_DOUBLE_EQ(
    c.attitude_scheduling.attitude_update_frequency_hz,
    kDefaultAttitudeUpdateFrequencyHz);
  EXPECT_DOUBLE_EQ(c.motion.lambda_omega, 0.0);
  EXPECT_DOUBLE_EQ(c.motion.lambda_v, 0.0);
  EXPECT_DOUBLE_EQ(c.process_noise.sigma_alpha, 0.25);
  EXPECT_DOUBLE_EQ(c.process_noise.sigma_accel, 4.0);
  EXPECT_FALSE(c.gating.attitude.enabled);
  EXPECT_FALSE(c.gating.position_xy.enabled);
  EXPECT_FALSE(c.measurements.Velocity_aiding_enable);
}

TEST(NamConfigMapping, DistinctValuesMapToTypedStructures)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.motion.lambda_omega = 1.25;
  c.motion.lambda_v = 0.75;
  c.process_noise.sigma_alpha = 0.11;
  c.process_noise.sigma_accel = 2.2;
  c.initialization.Sigma_init_omega = 0.33;
  c.initialization.Sigma_init_v_unobserved = 1.7;
  c.measurements.Sigma_att_x = 0.01;
  c.measurements.Sigma_att_y = 0.02;
  c.measurements.Sigma_att_z = 0.03;
  c.measurements.Sigma_pos_x = 0.4;
  c.measurements.Sigma_pos_y = 0.5;
  c.measurements.Sigma_pos_z = 0.6;
  c.measurements.Sigma_alt = 0.7;
  c.measurements.Sigma_vel_x = 0.15;
  c.measurements.Sigma_vel_y = 0.25;
  c.measurements.Sigma_vel_z = 0.35;
  c.gating.altitude.enabled = true;
  c.gating.altitude.nis_threshold = 3.841;
  c.attitude_scheduling.attitude_update_frequency_hz = 25.0;

  ASSERT_EQ(validate_nam_config(c), NamConfigStatus::Ok);

  EXPECT_DOUBLE_EQ(c.motion_config().lambda_omega, 1.25);
  EXPECT_DOUBLE_EQ(c.motion_config().lambda_v, 0.75);
  EXPECT_DOUBLE_EQ(c.noise_config().sigma_alpha, 0.11);
  EXPECT_DOUBLE_EQ(c.noise_config().sigma_accel, 2.2);

  const auto init = c.initialization_config();
  ASSERT_TRUE(init.is_valid());
  EXPECT_NEAR(init.initial_angular_velocity_covariance(0, 0), 0.33 * 0.33, 1e-15);
  EXPECT_NEAR(
    init.unobserved_linear_velocity_covariance(1, 1), 1.7 * 1.7, 1e-15);

  const auto Rth = c.default_attitude_R_theta();
  EXPECT_NEAR(Rth(0, 0), 0.01 * 0.01, 1e-15);
  EXPECT_NEAR(Rth(1, 1), 0.02 * 0.02, 1e-15);
  EXPECT_NEAR(Rth(2, 2), 0.03 * 0.03, 1e-15);
  EXPECT_NEAR(Rth(0, 1), 0.0, 0.0);

  const auto Rxy = c.default_position_R_xy();
  EXPECT_NEAR(Rxy(0, 0), 0.16, 1e-15);
  EXPECT_NEAR(Rxy(1, 1), 0.25, 1e-15);

  const auto Rxyz = c.default_position_R_xyz();
  EXPECT_NEAR(Rxyz(2, 2), 0.36, 1e-15);

  EXPECT_NEAR(c.default_altitude_variance(), 0.49, 1e-15);

  const auto Rv = c.default_velocity_R_v();
  EXPECT_NEAR(Rv(0, 0), 0.0225, 1e-15);
  EXPECT_NEAR(Rv(1, 1), 0.0625, 1e-15);
  EXPECT_NEAR(Rv(2, 2), 0.1225, 1e-15);

  EXPECT_TRUE(c.gating.altitude.enabled);
  EXPECT_DOUBLE_EQ(c.gating.altitude.nis_threshold, 3.841);
  EXPECT_DOUBLE_EQ(c.scheduling_config().attitude_update_frequency_hz, 25.0);
}

TEST(NamConfigSemantics, StddevsSquaredExactlyOnce)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.process_noise.sigma_alpha = 3.0;
  c.process_noise.sigma_accel = 4.0;
  EXPECT_NEAR(
    c.noise_config().sigma_alpha * c.noise_config().sigma_alpha, 9.0, 0.0);

  arma::mat Qn;
  MotionModelConfig motion;
  ASSERT_TRUE(nam::compute_acceleration_noise_covariance(
    c.noise_config(), Qn));
  EXPECT_NEAR(Qn(0, 0), 9.0, 1e-14);
  EXPECT_NEAR(Qn(3, 3), 16.0, 1e-14);

  c.measurements.Sigma_att_x = 2.0;
  EXPECT_NEAR(c.default_attitude_R_theta()(0, 0), 4.0, 0.0);
  c.measurements.Sigma_pos_x = 3.0;
  EXPECT_NEAR(c.default_position_R_xy()(0, 0), 9.0, 0.0);
  c.measurements.Sigma_alt = 5.0;
  EXPECT_NEAR(c.default_altitude_variance(), 25.0, 0.0);
  c.measurements.Sigma_vel_z = 1.5;
  EXPECT_NEAR(c.default_velocity_R_v()(2, 2), 2.25, 0.0);
  c.initialization.Sigma_init_omega = 2.0;
  EXPECT_NEAR(
    c.initialization_config().initial_angular_velocity_covariance(0, 0), 4.0,
    0.0);
}

TEST(NamConfigAttitude, LocalAngularAxesIndependent)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.measurements.Sigma_att_x = 0.1;
  c.measurements.Sigma_att_y = 0.2;
  c.measurements.Sigma_att_z = 0.3;
  const auto R = c.default_attitude_R_theta();
  EXPECT_NEAR(R(0, 0), 0.01, 1e-15);
  EXPECT_NEAR(R(1, 1), 0.04, 1e-15);
  EXPECT_NEAR(R(2, 2), 0.09, 1e-15);
  EXPECT_EQ(arma::accu(arma::trimatu(R, 1)), 0.0);
}

TEST(NamConfigFullCov, EstimatorStillAcceptsCorrelatedR)
{
  NamConfig c = NamConfig::ShippedDefaults();
  NavigationFilter filt(c.motion_config(), c.noise_config());
  arma::mat P = eye13() * 0.1;
  ASSERT_TRUE(filt.initialize(
    NavigationState::ReferenceZero(), P));

  arma::mat::fixed<3, 3> R;
  R.eye();
  R *= 0.05;
  R(0, 1) = R(1, 0) = 0.01;
  ASSERT_EQ(
    filt.update_velocity_world(v3(0.1, 0.0, 0.0), R).status,
    MeasurementUpdateStatus::Accepted);
}

TEST(NamConfigFrequency, DefaultAndValidation)
{
  NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_DOUBLE_EQ(
    c.attitude_scheduling.attitude_update_frequency_hz, 50.0);
  EXPECT_DOUBLE_EQ(
    c.attitude_scheduling.position_xy_update_frequency_hz, 0.0);
  EXPECT_DOUBLE_EQ(
    c.attitude_scheduling.position_xyz_update_frequency_hz, 0.0);
  EXPECT_DOUBLE_EQ(
    c.attitude_scheduling.altitude_update_frequency_hz, 0.0);
  EXPECT_DOUBLE_EQ(
    c.attitude_scheduling.velocity_update_frequency_hz, 0.0);

  c.attitude_scheduling.attitude_update_frequency_hz = 12.5;
  EXPECT_EQ(validate_nam_config(c), NamConfigStatus::Ok);

  // Zero is explicit unlimited for every modality (including attitude).
  NamConfig unlimited = NamConfig::ShippedDefaults();
  unlimited.attitude_scheduling.attitude_update_frequency_hz = 0.0;
  EXPECT_EQ(validate_nam_config(unlimited), NamConfigStatus::Ok);

  for (double bad : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity()}) {
    NamConfig badc = NamConfig::ShippedDefaults();
    badc.attitude_scheduling.attitude_update_frequency_hz = bad;
    EXPECT_EQ(validate_nam_config(badc), NamConfigStatus::Invalid);
    badc = NamConfig::ShippedDefaults();
    badc.attitude_scheduling.position_xy_update_frequency_hz = bad;
    EXPECT_EQ(validate_nam_config(badc), NamConfigStatus::Invalid);
  }
}

TEST(NamConfigAugmented, MaxLandmarksDefaultAndValidation)
{
  NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_EQ(c.augmented_landmarks.Max_landmarks, 100);
  EXPECT_EQ(c.max_landmarks(), 100u);
  EXPECT_EQ(validate_nam_config(c), NamConfigStatus::Ok);

  c.augmented_landmarks.Max_landmarks = 0;
  EXPECT_EQ(validate_nam_config(c), NamConfigStatus::Ok);

  c.augmented_landmarks.Max_landmarks = -1;
  EXPECT_EQ(validate_nam_config(c), NamConfigStatus::Invalid);
}

TEST(NamConfigGating, IndependentAndDisabledByDefault)
{
  NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_FALSE(c.gating.attitude.enabled);
  EXPECT_FALSE(c.gating.velocity_world.enabled);

  c.gating.attitude.enabled = true;
  c.gating.attitude.nis_threshold = 11.345;
  c.gating.position_xy.enabled = true;
  c.gating.position_xy.nis_threshold = 5.991;
  EXPECT_EQ(validate_nam_config(c), NamConfigStatus::Ok);
  EXPECT_TRUE(c.gating.attitude.is_valid());

  c.gating.altitude.enabled = true;
  c.gating.altitude.nis_threshold = 0.0;
  EXPECT_EQ(validate_nam_config(c), NamConfigStatus::Invalid);
}

TEST(NamConfigInvalid, RejectionAndAtomicAssign)
{
  NamConfig good = NamConfig::ShippedDefaults();
  NamConfig dest = good;

  NamConfig bad = good;
  bad.motion.lambda_omega = -1.0;
  EXPECT_FALSE(assign_nam_config(dest, bad));
  EXPECT_DOUBLE_EQ(dest.motion.lambda_omega, 0.0);

  bad = good;
  bad.measurements.Sigma_att_x = 0.0;
  EXPECT_EQ(validate_nam_config(bad), NamConfigStatus::Invalid);

  bad = good;
  bad.initialization.Sigma_init_omega = -0.1;
  EXPECT_FALSE(assign_nam_config(dest, bad));

  bad = good;
  bad.process_noise.sigma_accel =
    std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(validate_nam_config(bad), NamConfigStatus::Invalid);

  NamConfig alt = good;
  alt.motion.lambda_v = 3.0;
  EXPECT_TRUE(assign_nam_config(dest, alt));
  EXPECT_DOUBLE_EQ(dest.motion.lambda_v, 3.0);
}

TEST(NamConfigIntegration, ParameterDifferencesAffectEstimator)
{
  // Damping difference → velocity decay
  NamConfig c_damp = NamConfig::ShippedDefaults();
  c_damp.motion.lambda_v = 2.0;
  NamConfig c_free = NamConfig::ShippedDefaults();

  NavigationState s0;
  s0.set_velocity_world(v3(10.0, 0.0, 0.0));
  arma::mat P0 = eye13() * 0.01;

  NavigationFilter f_damp(c_damp.motion_config(), c_damp.noise_config());
  NavigationFilter f_free(c_free.motion_config(), c_free.noise_config());
  ASSERT_TRUE(f_damp.initialize(s0, P0));
  ASSERT_TRUE(f_free.initialize(s0, P0));
  ASSERT_TRUE(f_damp.predict(0.5));
  ASSERT_TRUE(f_free.predict(0.5));
  EXPECT_LT(
    std::abs(f_damp.state().velocity_world()(0)),
    std::abs(f_free.state().velocity_world()(0)));

  // Process noise difference → Q_d / P growth
  NamConfig c_noisy = NamConfig::ShippedDefaults();
  c_noisy.process_noise.sigma_accel = 5.0;
  NamConfig c_quiet = NamConfig::ShippedDefaults();
  NavigationFilter f_n(c_noisy.motion_config(), c_noisy.noise_config());
  NavigationFilter f_q(c_quiet.motion_config(), c_quiet.noise_config());
  ASSERT_TRUE(f_n.initialize(NavigationState::ReferenceZero(), P0));
  ASSERT_TRUE(f_q.initialize(NavigationState::ReferenceZero(), P0));
  ASSERT_TRUE(f_n.predict(0.1));
  ASSERT_TRUE(f_q.predict(0.1));
  EXPECT_GT(
    f_n.covariance()(kVelIdx0, kVelIdx0),
    f_q.covariance()(kVelIdx0, kVelIdx0));

  // Init uncertainty difference
  NamConfig c_tight = NamConfig::ShippedDefaults();
  c_tight.initialization.Sigma_init_omega = 0.1;
  NamConfig c_loose = NamConfig::ShippedDefaults();
  c_loose.initialization.Sigma_init_omega = 1.0;
  EXPECT_LT(
    c_tight.initialization_config().initial_angular_velocity_covariance(0, 0),
    c_loose.initialization_config().initial_angular_velocity_covariance(0, 0));

  // Measurement uncertainty → correction strength
  NamConfig c_strong = NamConfig::ShippedDefaults();
  c_strong.measurements.Sigma_pos_x = 0.1;
  c_strong.measurements.Sigma_pos_y = 0.1;
  NamConfig c_weak = NamConfig::ShippedDefaults();
  c_weak.measurements.Sigma_pos_x = 5.0;
  c_weak.measurements.Sigma_pos_y = 5.0;

  NavigationFilter fs(c_strong.motion_config(), c_strong.noise_config());
  NavigationFilter fw(c_weak.motion_config(), c_weak.noise_config());
  NavigationState sp;
  sp.set_position_world(v3(0, 0, 0));
  arma::mat Pp = eye13() * 1.0;
  ASSERT_TRUE(fs.initialize(sp, Pp));
  ASSERT_TRUE(fw.initialize(sp, Pp));
  ASSERT_EQ(
    fs
      .update_position_xy(
        arma::vec::fixed<2>({1.0, 0.0}), c_strong.default_position_R_xy())
      .status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(
    fw
      .update_position_xy(
        arma::vec::fixed<2>({1.0, 0.0}), c_weak.default_position_R_xy())
      .status,
    MeasurementUpdateStatus::Accepted);
  EXPECT_GT(fs.state().position_world()(0), fw.state().position_world()(0));

  // Full path: config → init → predict → correct
  NamConfig cfg = NamConfig::ShippedDefaults();
  NavigationFilter filt(cfg.motion_config(), cfg.noise_config());
  NavigationInitializationMeasurements m;
  m.set_attitude(quat_identity(), cfg.default_attitude_R_theta());
  m.set_position_xyz(v3(1, 2, 3), cfg.default_position_R_xyz());
  ASSERT_EQ(
    nam::initialize_navigation_from_measurements(
      filt, m, cfg.initialization_config()),
    InitializationReadiness::Ready);
  ASSERT_TRUE(filt.predict(0.05));
  ASSERT_EQ(
    filt
      .update_altitude(3.1, cfg.default_altitude_variance(), cfg.gating.altitude)
      .status,
    MeasurementUpdateStatus::Accepted);
}

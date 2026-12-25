#include <stdexcept>

#include <gtest/gtest.h>

#include "meas_time_config.hpp"
#include "parameters.hpp"

TEST(PredictionConfig, NoiseDrivenIsTimestampDrivenOnly)
{
  parameters par{};
  par.Prediction_model = "noise_driven";
  EXPECT_NO_THROW(localslam::validate_prediction_configuration(par));
  EXPECT_TRUE(localslam::uses_timestamp_driven_estimator(par));
  EXPECT_FALSE(localslam::prediction_model_needs_timing_update(par));
}

TEST(PredictionConfig, OtherModelsKeptAndMarkedNeedsUpdate)
{
  // Legacy odometry predictors require explicit Euler (quaternion is default).
  parameters par{};
  par.Attitude_representation = "euler";
  par.Prediction_model = "differential_robot";
  EXPECT_NO_THROW(localslam::validate_prediction_configuration(par));
  EXPECT_TRUE(localslam::uses_odometry_prediction_model(par));
  EXPECT_TRUE(localslam::prediction_model_needs_timing_update(par));
  EXPECT_FALSE(localslam::uses_timestamp_driven_estimator(par));

  par.Prediction_model = "odometry_vw_robot";
  EXPECT_NO_THROW(localslam::validate_prediction_configuration(par));
  EXPECT_TRUE(localslam::uses_odometry_prediction_model(par));
  EXPECT_TRUE(localslam::prediction_model_needs_timing_update(par));
}

TEST(PredictionConfig, RejectsEmptyModel)
{
  parameters par{};
  par.Attitude_representation = "euler";
  par.Prediction_model = "";
  EXPECT_THROW(localslam::validate_prediction_configuration(par), std::runtime_error);
}

TEST(PredictionConfig, DefaultQuaternionRejectsLegacyPredictWithoutExplicitEuler)
{
  parameters par{};
  EXPECT_EQ(par.Attitude_representation, "quaternion");
  par.Prediction_model = "differential_robot";
  EXPECT_THROW(localslam::validate_prediction_configuration(par), std::runtime_error);
}

TEST(PredictionConfig, QuaternionRejectsLegacyOdometryModels)
{
  parameters par{};
  par.Attitude_representation = "quaternion";
  par.Prediction_model = "noise_driven";
  EXPECT_NO_THROW(localslam::validate_prediction_configuration(par));

  par.Prediction_model = "odometry_vw_robot";
  EXPECT_THROW(localslam::validate_prediction_configuration(par), std::runtime_error);
  par.Prediction_model = "differential_robot";
  EXPECT_THROW(localslam::validate_prediction_configuration(par), std::runtime_error);
}

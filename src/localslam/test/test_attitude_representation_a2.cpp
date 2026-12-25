/**
 * LSLAM-QUAT-A2: Attitude_representation config, readiness gate, state layout.
 */

#include <stdexcept>

#include <gtest/gtest.h>

#include "attitude_representation.hpp"
#include "parameters.hpp"

using localslam::AttitudeRepresentation;
using localslam::AttitudeRepresentationSession;
using localslam::attitude_representation_of;
using localslam::body_angular_velocity;
using localslam::body_linear_velocity;
using localslam::euler_attitude;
using localslam::kLandmarkStartIndex;
using localslam::kQuaternionEstimationReady;
using localslam::kRobotStateSize;
using localslam::navigation_position;
using localslam::parse_attitude_representation;
using localslam::quaternion_attitude;
using localslam::validate_attitude_representation_configuration;

TEST(AttitudeRepresentationConfig, DefaultIsQuaternion)
{
  parameters par{};
  EXPECT_EQ(par.Attitude_representation, "quaternion");
  EXPECT_NO_THROW(validate_attitude_representation_configuration(par));
  EXPECT_EQ(
    attitude_representation_of(par), AttitudeRepresentation::Quaternion);
  EXPECT_TRUE(kQuaternionEstimationReady);
}

TEST(AttitudeRepresentationConfig, ExplicitEulerSucceeds)
{
  parameters par{};
  par.Attitude_representation = "euler";
  EXPECT_NO_THROW(validate_attitude_representation_configuration(par));
}

TEST(AttitudeRepresentationConfig, QuaternionOperationalWhenReady)
{
  parameters par{};
  par.Attitude_representation = "quaternion";
  EXPECT_EQ(
    parse_attitude_representation("quaternion"),
    AttitudeRepresentation::Quaternion);
  ASSERT_TRUE(kQuaternionEstimationReady);
  EXPECT_NO_THROW(validate_attitude_representation_configuration(par));
}

TEST(AttitudeRepresentationConfig, InvalidValuesRejected)
{
  EXPECT_THROW(parse_attitude_representation(""), std::runtime_error);
  EXPECT_THROW(parse_attitude_representation("Euler"), std::runtime_error);
  EXPECT_THROW(parse_attitude_representation("quat"), std::runtime_error);

  parameters par{};
  par.Attitude_representation = "matrix";
  EXPECT_THROW(
    validate_attitude_representation_configuration(par), std::runtime_error);
}

TEST(AttitudeRepresentationConfig, NoSilentEulerFallbackOnUnknown)
{
  parameters par{};
  par.Attitude_representation = "matrix";
  EXPECT_THROW(
    validate_attitude_representation_configuration(par), std::runtime_error);
  EXPECT_EQ(par.Attitude_representation, "matrix");
}

TEST(AttitudeRepresentationSession, CannotChangeWhenLocked)
{
  AttitudeRepresentationSession session;
  EXPECT_FALSE(session.locked());
  session.lock(AttitudeRepresentation::Euler);
  EXPECT_TRUE(session.locked());
  EXPECT_NO_THROW(session.lock(AttitudeRepresentation::Euler));
  EXPECT_THROW(
    session.lock(AttitudeRepresentation::Quaternion), std::runtime_error);
  EXPECT_NO_THROW(session.require(AttitudeRepresentation::Euler));
}

TEST(AttitudeStateLayout, RobotSizeAndLandmarkIndex)
{
  EXPECT_EQ(kRobotStateSize, 13);
  EXPECT_EQ(kLandmarkStartIndex, 13);
  EXPECT_EQ(localslam::state_idx::kOmegaX, 4);
  EXPECT_EQ(localslam::state_idx::kPosX, 7);
  EXPECT_EQ(localslam::state_idx::kVelX, 10);
  EXPECT_EQ(localslam::state_idx::kEulerRoll, 1);
  EXPECT_EQ(localslam::state_idx::kQuatW, 0);
  EXPECT_EQ(localslam::state_idx::kQuatZ, 3);
}

TEST(AttitudeStateLayout, AccessorsUseCorrectIndices)
{
  arma::vec x(kRobotStateSize + 3, arma::fill::zeros);
  // Euler layout fixture (no quaternion init — layout only).
  x(0) = 0.0;
  x(1) = 0.11;
  x(2) = -0.22;
  x(3) = 0.33;
  x(4) = 1.0;
  x(5) = 2.0;
  x(6) = 3.0;
  x(7) = 10.0;
  x(8) = 20.0;
  x(9) = 30.0;
  x(10) = -1.0;
  x(11) = -2.0;
  x(12) = -3.0;
  x(13) = 100.0;
  x(14) = 200.0;
  x(15) = 300.0;

  EXPECT_NEAR(euler_attitude(x)(0), 0.11, 1e-15);
  EXPECT_NEAR(euler_attitude(x)(1), -0.22, 1e-15);
  EXPECT_NEAR(euler_attitude(x)(2), 0.33, 1e-15);
  EXPECT_NEAR(body_angular_velocity(x)(0), 1.0, 1e-15);
  EXPECT_NEAR(navigation_position(x)(1), 20.0, 1e-15);
  EXPECT_NEAR(body_linear_velocity(x)(2), -3.0, 1e-15);

  // Quaternion layout overlay on same buffer indices 0–3.
  x(0) = 0.9;
  x(1) = 0.1;
  x(2) = 0.2;
  x(3) = 0.3;
  EXPECT_NEAR(quaternion_attitude(x)(0), 0.9, 1e-15);
  EXPECT_NEAR(quaternion_attitude(x)(3), 0.3, 1e-15);
  // Shared slots unchanged meaning.
  EXPECT_NEAR(body_angular_velocity(x)(0), 1.0, 1e-15);
  EXPECT_NEAR(x(kLandmarkStartIndex), 100.0, 1e-15);
}

TEST(AttitudeStateLayout, PredictionModelUnrelated)
{
  parameters par{};
  par.Attitude_representation = "euler";
  par.Prediction_model = "noise_driven";
  EXPECT_NO_THROW(validate_attitude_representation_configuration(par));
  EXPECT_EQ(par.Prediction_model, "noise_driven");
}

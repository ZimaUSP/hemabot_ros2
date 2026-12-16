// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "hema_drive_core/drive_backend.hpp"

using hema_drive_core::BackendState;
using hema_drive_core::FaultCode;
using hema_drive_core::limit_preserving_curvature;

TEST(DriveCore, CurvatureIsPreservedWhenOneWheelSaturates)
{
  const auto result = limit_preserving_curvature({12.0, -6.0}, {8.0, 8.0});
  EXPECT_DOUBLE_EQ(result.left, 8.0);
  EXPECT_DOUBLE_EQ(result.right, -4.0);
}

TEST(DriveCore, InvalidCommandIsRejected)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(limit_preserving_curvature({nan, 1.0}, {8.0, 8.0}), std::invalid_argument);
  EXPECT_THROW(limit_preserving_curvature({1.0, 1.0}, {0.0, 8.0}), std::invalid_argument);
}

TEST(DriveCore, StatesAndFaultsHaveStableDiagnosticNames)
{
  EXPECT_EQ(hema_drive_core::to_string(BackendState::kWaitingForStop), "waiting_for_stop");
  EXPECT_EQ(hema_drive_core::to_string(FaultCode::kFeedbackLost), "feedback_lost");
}

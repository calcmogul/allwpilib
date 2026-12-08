// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <cstdint>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "wpi/math/kinematics/ChassisAccelerations.hpp"
#include "wpi/math/kinematics/ChassisVelocities.hpp"
#include "wpi/math/trajectory/HolonomicSample.hpp"
#include "wpi/math/trajectory/HolonomicTrajectory.hpp"
#include "wpi/units/acceleration.hpp"
#include "wpi/units/angle.hpp"
#include "wpi/units/angular_acceleration.hpp"
#include "wpi/units/angular_velocity.hpp"
#include "wpi/units/length.hpp"
#include "wpi/units/time.hpp"
#include "wpi/units/velocity.hpp"
#include "wpi/util/SmallVector.hpp"
#include "wpi/util/protobuf/Protobuf.hpp"

using namespace wpi::math;

namespace {
const HolonomicTrajectory EXPECTED_DATA =
    HolonomicTrajectory{std::vector<HolonomicSample>{
        HolonomicSample{
            0_s, Pose2d{}, ChassisVelocities{1_mps, 0_mps, 0_rad_per_s},
            ChassisAccelerations{0.5_mps_sq, 0_mps_sq, 0_rad_per_s_sq}},
        HolonomicSample{
            1_s, Pose2d{1.1_m, 2.2_m, 30_deg},
            ChassisVelocities{1.5_mps, 2_mps, 0.3_rad_per_s},
            ChassisAccelerations{0.1_mps_sq, 0.2_mps_sq, 0.4_rad_per_s_sq}}}};
}  // namespace

TEST_CASE("HolonomicTrajectoryProtoTest Roundtrip", "[wpimath]") {
  wpi::util::ProtobufMessage<decltype(EXPECTED_DATA)> message;
  wpi::util::SmallVector<uint8_t, 64> buf;

  REQUIRE(message.Pack(buf, EXPECTED_DATA));
  auto unpacked_data = message.Unpack(buf);
  REQUIRE(unpacked_data.has_value());

  CHECK(EXPECTED_DATA == unpacked_data.value());
}

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "wpi/commands2/ScheduleCommand.hpp"

#include <catch2/catch_test_macros.hpp>

#include "CommandTestBase.hpp"
#include "wpi/commands2/CommandScheduler.hpp"
#include "wpi/commands2/InstantCommand.hpp"

using namespace wpi::cmd;
class ScheduleCommandTest : public CommandTestBase {};

TEST_CASE_METHOD(ScheduleCommandTest,
                 "ScheduleCommandTest ScheduleCommandSchedule",
                 "[commandsv2][command]") {
  CommandScheduler& scheduler = CommandScheduler::GetInstance();

  bool scheduled = false;

  InstantCommand toSchedule([&scheduled] { scheduled = true; }, {});

  ScheduleCommand command(&toSchedule);

  scheduler.Schedule(&command);
  scheduler.Run();

  CHECK(scheduled);
  CHECK_FALSE(scheduler.IsScheduled(&command));
}

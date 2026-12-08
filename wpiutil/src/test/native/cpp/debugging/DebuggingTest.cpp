// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <catch2/catch_test_macros.hpp>
#include <debugging.hpp>

TEST_CASE("DebuggingTest IsDebuggerPresent", "[wpiutil]") {
  CHECK_FALSE(wpi::util::is_debugger_present());
}

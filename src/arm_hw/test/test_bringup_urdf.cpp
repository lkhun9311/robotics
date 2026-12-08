// SPDX-License-Identifier: Apache-2.0
// The bringup description of the arm (robot_bringup/config/arm_hw.urdf.xacro) through the real
// ros2_control parser: xacro expands it at test time, and parse_control_resources_from_urdf reads
// it as the controller manager does.
// ros2_control 4.48.1 does not throw on an empty <param>; it prints an error and stores "".
// So the checks are on what the parser printed and on the parameters it stored.
#include <gtest/gtest.h>
#include <sys/wait.h>

#include <array>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_info.hpp"

namespace {

// Runs xacro on the bringup description with the given arguments and returns the URDF.
// A missing xacro or a failed expansion fails the test; it is never a skip.
std::string expand(const std::string& args) {
  const std::string cmd = std::string("xacro '") + ARM_HW_BRINGUP_XACRO + "' " + args;
  FILE* pipe = popen(cmd.c_str(), "r");
  if (pipe == nullptr) {
    ADD_FAILURE() << "cannot start: " << cmd;
    return {};
  }
  std::string out;
  std::array<char, 4096> buf{};
  std::size_t n = 0;
  while ((n = std::fread(buf.data(), 1, buf.size(), pipe)) > 0) out.append(buf.data(), n);
  const int status = pclose(pipe);
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0) << cmd << " exited " << status;
  EXPECT_FALSE(out.empty()) << cmd;
  return out;
}

struct Parsed {
  std::vector<hardware_interface::HardwareInfo> info;
  std::string printed;
};

// Parses as the controller manager does and keeps everything the parser printed to stderr.
Parsed parse(const std::string& urdf) {
  Parsed p;
  ::testing::internal::CaptureStderr();
  try {
    p.info = hardware_interface::parse_control_resources_from_urdf(urdf);
  } catch (const std::exception& e) {
    ADD_FAILURE() << "parser threw: " << e.what();
  }
  p.printed = ::testing::internal::GetCapturedStderr();
  return p;
}

}  // namespace

TEST(BringupUrdf, DefaultDescriptionHasNoTracePathAndNoParserError) {
  const Parsed p = parse(expand(""));
  ASSERT_EQ(p.info.size(), 1U);
  const auto& params = p.info[0].hardware_parameters;
  EXPECT_EQ(params.count("hal_trace_path"), 0U);
  EXPECT_EQ(p.printed.find("text not specified"), std::string::npos) << p.printed;
  // The other parameters still arrive.
  ASSERT_EQ(params.count("can_interface"), 1U);
  EXPECT_EQ(params.at("can_interface"), "vcan_host");
}

TEST(BringupUrdf, TracePathArrivesIntactWhenSet) {
  const std::string path = "/var/tmp/arm hal/trace.jsonl";
  const Parsed p = parse(expand("'hal_trace_path:=" + path + "'"));
  ASSERT_EQ(p.info.size(), 1U);
  const auto& params = p.info[0].hardware_parameters;
  ASSERT_EQ(params.count("hal_trace_path"), 1U);
  EXPECT_EQ(params.at("hal_trace_path"), path);
  EXPECT_EQ(p.printed.find("text not specified"), std::string::npos) << p.printed;
}

// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include "manager_fixture/json_trace.hpp"
#include "manager_fixture/manager_core.hpp"
#include "support.hpp"

namespace mf = manager_fixture;
namespace mi = manager_ipc;
namespace rc = runtime_core;
using mf::test::count;
using mf::test::find;
using mf::test::has;

namespace {

// The text of field `name` in a one-record line, up to the next comma or closing brace.
std::string field(const std::string& line, const std::string& name) {
  const std::string key = "\"" + name + "\":";
  const auto at = line.find(key);
  if (at == std::string::npos) return "";
  const auto from = at + key.size();
  const auto to = line.find_first_of(",}", from);
  return line.substr(from, to - from);
}

}  // namespace

TEST(JsonTrace, DoublesRoundTripExactly) {
  const std::vector<double> values = {
      0.0,
      -0.0,
      1.0,
      -2.0,
      0.1,
      1.0 / 3.0,
      6.28319,
      -6.28319,
      1e22,
      1e-300,
      std::numeric_limits<double>::denorm_min(),
      std::numeric_limits<double>::max(),
      std::numeric_limits<double>::lowest(),
      std::numeric_limits<double>::epsilon(),
      9007199254740993.0,
      0.30000000000000004,
  };
  for (const double v : values) {
    const std::string line = mf::JsonRecord("t", rc::MonoTime{1}).f64("v", v).line();
    const std::string text = field(line, "v");
    ASSERT_FALSE(text.empty()) << line;
    // A float, never an integer, when read back as JSON.
    EXPECT_NE(text.find_first_of(".e"), std::string::npos) << text;
    const double back = std::strtod(text.c_str(), nullptr);
    EXPECT_EQ(std::bit_cast<std::uint64_t>(back), std::bit_cast<std::uint64_t>(v)) << text;
  }
  const std::string nan = mf::JsonRecord("t", rc::MonoTime{1}).f64("v", std::nan("")).line();
  EXPECT_EQ(field(nan, "v"), "null");
  const std::string inf =
      mf::JsonRecord("t", rc::MonoTime{1}).f64("v", std::numeric_limits<double>::infinity()).line();
  EXPECT_EQ(field(inf, "v"), "null");
}

TEST(JsonTrace, RecordShapeAndTypes) {
  const std::array<double, 2> d{0.5, -1.0};
  const std::array<std::int64_t, 3> i{std::numeric_limits<std::int64_t>::min(), 0,
                                      std::numeric_limits<std::int64_t>::max()};
  const std::array<std::array<double, 6>, 2> rows{{{1, 2, 3, 4, 5, 6}, {0.25, 0, 0, 0, 0, -0.5}}};
  const std::string line = mf::JsonRecord("rec", rc::MonoTime{-7})
                               .u64("u", std::numeric_limits<std::uint64_t>::max())
                               .boolean("b", true)
                               .str("s", "a\"b\\c\n")
                               .f64_array("d", d)
                               .i64_array("i", i)
                               .f64_rows("rows", rows)
                               .line();
  EXPECT_EQ(line,
            "{\"kind\":\"rec\",\"t_ns\":-7,\"clock\":\"monotonic\","
            "\"u\":18446744073709551615,\"b\":true,\"s\":\"a\\\"b\\\\c\\n\","
            "\"d\":[0.5,-1.0],\"i\":[-9223372036854775808,0,9223372036854775807],"
            "\"rows\":[[1.0,2.0,3.0,4.0,5.0,6.0],[0.25,0.0,0.0,0.0,0.0,-0.5]]}\n");
}

TEST(JsonTrace, FailedWriteIsReported) {
  mf::test::MemorySink sink;
  sink.fail_kind = "x";
  mf::JsonTrace trace(sink);
  std::vector<std::string> seen;
  trace.set_before_write([&](std::string_view kind) { seen.emplace_back(kind); });
  EXPECT_FALSE(trace.write(mf::JsonRecord("x", rc::MonoTime{1})));
  EXPECT_TRUE(trace.write(mf::JsonRecord("y", rc::MonoTime{2})));
  EXPECT_EQ(seen, (std::vector<std::string>{"x", "y"}));
  EXPECT_EQ(sink.lines.size(), 1U);
}

TEST(JsonTrace, RecordFlushedBeforeSend) {
  mf::ManagerConfig config;
  config.manager = rc::ManagerInstance{9};
  const rc::MonoTime t0{1'000'000'000};
  mi::Status idle;
  idle.output_state = mi::OutputState::kIdle;
  idle.hal_sampled_ns = t0.ns;

  // A working sink: when arm() returns its Arm, arm_requested naming that message is already in
  // the sink.
  {
    mf::test::MemorySink sink;
    mf::JsonTrace trace(sink);
    mf::ManagerCore core(config, trace);
    ASSERT_TRUE(core.begin("unit", t0));
    core.start(t0);
    core.on_status(idle, t0);
    const auto out = core.arm(t0);
    const auto* arm = find<mi::Arm>(out);
    ASSERT_NE(arm, nullptr);
    const auto rec = sink.of_kind("arm_requested");
    ASSERT_EQ(rec.size(), 1U);
    EXPECT_EQ(field(rec[0], "msg_seq"), std::to_string(out[0].header.msg_seq));
    EXPECT_EQ(field(rec[0], "request_id"), std::to_string(arm->request_id));
  }
  // A sink that refuses arm_requested: nothing is sent and the scenario fails.
  {
    mf::test::MemorySink sink;
    sink.fail_kind = "arm_requested";
    mf::JsonTrace trace(sink);
    mf::ManagerCore core(config, trace);
    ASSERT_TRUE(core.begin("unit", t0));
    core.start(t0);
    core.on_status(idle, t0);
    EXPECT_TRUE(core.arm(t0).empty());
    EXPECT_TRUE(core.failed());
    EXPECT_EQ(sink.refused, 1U);
    ASSERT_FALSE(sink.lines.empty());
    EXPECT_TRUE(has(sink.lines.back(), "\"kind\":\"scenario_failed\""));
    EXPECT_TRUE(has(sink.lines.back(), "trace_write"));
  }
  // A sink that refuses permit_issued: the confirming status sends no Permit.
  {
    mf::test::MemorySink sink;
    sink.fail_kind = "permit_issued";
    mf::JsonTrace trace(sink);
    mf::ManagerCore core(config, trace);
    ASSERT_TRUE(core.begin("unit", t0));
    core.start(t0);
    core.on_status(idle, t0);
    const mi::Arm arm = *find<mi::Arm>(core.arm(t0));
    mi::Status s = idle;
    s.adopted = arm.id;
    s.manager_request_id = arm.request_id;
    s.forwarded_request_id = 5;
    s.hal_armed_request_id = 5;
    s.hal_arm_state = mf::kHalArmed;
    s.output_state = mi::OutputState::kHolding;
    s.progress_seq = 3;
    const auto out = core.on_status(s, t0);
    EXPECT_EQ(count<mi::Permit>(out), 0U);
    EXPECT_TRUE(core.failed());
    EXPECT_TRUE(has(sink.lines.back(), "\"kind\":\"scenario_failed\""));
  }
}

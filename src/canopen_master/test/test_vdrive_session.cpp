// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <map>
#include <optional>
#include <vector>

#include "bus_loop.hpp"
#include "canopen_codec/codec.hpp"
#include "canopen_master/feedback_join.hpp"
#include "canopen_master/vdrive_session.hpp"
#include "drive_core/commit.hpp"
#include "drive_core/drive.hpp"
#include "hal_contract/records.hpp"
#include "runtime_core/capability.hpp"
#include "runtime_core/time.hpp"

// The vdrive session against six in-memory drive_core::Drive through the test bus loop, in logic
// time.
// Expectations are read from the drives' own state and events and from the frames on the wire,
// decoded here; the session's own view is checked only where it is the subject.
namespace {

namespace cc = canopen_codec;
namespace od = canopen_codec::od;
using canopen_master::FeedbackJoin;
using canopen_master::NodeProfile;
using canopen_master::NodeSample;
using canopen_master::SessionPhase;
using canopen_master::testing::BusLoop;
using canopen_master::testing::DriveRecord;
using canopen_master::testing::Fate;
using canopen_master::testing::kT0;
using canopen_master::testing::kW;
using canopen_master::testing::node_id;
using canopen_master::testing::WireFrame;
using drive_core::Cia402State;
using drive_core::DriveEventKind;
using hal_contract::ApprovedCommand;
using hal_contract::AuthorityId;
using hal_contract::Fault;
using hal_contract::Joints;
using hal_contract::OpState;
using hal_contract::StopStatus;
using runtime_core::Duration;
using runtime_core::microseconds;
using runtime_core::milliseconds;
using runtime_core::MonoTime;

constexpr std::size_t kNodes = canopen_master::kSessionNodes;
constexpr Duration kTBus = canopen_master::kBusPeriod;

const AuthorityId kA{{7}, {11}, {100}};
const AuthorityId kB{{7}, {11}, {101}};
const AuthorityId kC{{7}, {12}, {102}};

// ---- wire decoding (independent of the session) ----

std::optional<std::size_t> node_of(const cc::Frame& f, std::uint16_t base) {
  if (f.cob_id > base && f.cob_id <= base + kNodes) {
    return static_cast<std::size_t>(f.cob_id - base - 1U);
  }
  return std::nullopt;
}

bool is_controlword(const WireFrame& w, std::uint16_t cw, std::optional<std::size_t> node = {}) {
  const std::optional<std::size_t> n = node_of(w.frame, 0x400);
  return w.from_master && n && (!node || *n == *node) && w.frame.dlc == 2 &&
         (w.frame.data[0] | (w.frame.data[1] << 8U)) == cw;
}

bool is_command_pdo(const WireFrame& w) {
  return w.from_master && (node_of(w.frame, 0x200) || node_of(w.frame, 0x300));
}

struct Rpdo1At {
  std::size_t node;
  od::Rpdo1 pdo;
};
std::optional<Rpdo1At> rpdo1(const WireFrame& w) {
  if (!w.from_master) return std::nullopt;
  if (const auto n = node_of(w.frame, 0x200)) {
    if (const auto p = cc::unpack_rpdo1(node_id(*n), w.frame)) return Rpdo1At{*n, *p};
  }
  return std::nullopt;
}
struct Rpdo2At {
  std::size_t node;
  od::Rpdo2 pdo;
};
std::optional<Rpdo2At> rpdo2(const WireFrame& w) {
  if (!w.from_master) return std::nullopt;
  if (const auto n = node_of(w.frame, 0x300)) {
    if (const auto p = cc::unpack_rpdo2(node_id(*n), w.frame)) return Rpdo2At{*n, *p};
  }
  return std::nullopt;
}

struct SdoAt {
  std::size_t node;
  cc::Sdo sdo;
};
std::optional<SdoAt> sdo_request(const WireFrame& w) {
  if (!w.from_master) return std::nullopt;
  if (const auto n = node_of(w.frame, 0x600)) {
    if (const auto s = cc::decode_sdo(node_id(*n), w.frame)) return SdoAt{*n, *s};
  }
  return std::nullopt;
}
std::optional<SdoAt> sdo_response(const WireFrame& w) {
  if (w.from_master) return std::nullopt;
  if (const auto n = node_of(w.frame, 0x580)) {
    if (const auto s = cc::decode_sdo(node_id(*n), w.frame)) return SdoAt{*n, *s};
  }
  return std::nullopt;
}

bool is_nmt(const WireFrame& w, cc::NmtCommand command, std::optional<std::size_t> node = {}) {
  if (!w.from_master || w.frame.cob_id != 0x000) return false;
  const auto m = cc::decode_nmt(w.frame);
  return m && m->command == command && m->target &&
         (!node || m->target->value() == node_id(*node).value());
}

bool is_download(const SdoAt& s, std::uint16_t index, std::optional<std::uint8_t> sub = {}) {
  return s.sdo.type == cc::SdoType::kDownloadRequest && s.sdo.address.index == index &&
         (!sub || s.sdo.address.sub == *sub);
}

std::uint32_t wire_us(MonoTime t) {
  return static_cast<std::uint32_t>(static_cast<std::uint64_t>(t.ns / 1000));
}

// ---- driving the session ----

void bring_up(BusLoop& l) {
  l.power_on();
  l.run(milliseconds(150));  // Past the boot quarantine, so a commit is never refused for it.
  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  ASSERT_EQ(l.activate(), OpState::kSucceeded);
  ASSERT_EQ(l.session.phase(), SessionPhase::kActive);
}

void bring_up_and_arm(BusLoop& l, const AuthorityId& id = kA, Duration hold = milliseconds(800)) {
  bring_up(l);
  ASSERT_EQ(l.arm(id, hold), OpState::kSucceeded) << "INCONCLUSIVE: arm failed";
}

// Approved commands, one W before each SYNC slot (a controller writing just before the bus
// cycle), so each is dispatched at that slot.
struct Ramp {
  AuthorityId id;
  Joints position{};
  Joints step{};
  std::uint64_t seq{0};
  Duration life{milliseconds(48)};
  std::optional<ApprovedCommand> last;

  void offer(BusLoop& l) {
    for (std::size_t i = 0; i < kNodes; ++i) position[i] += step[i];
    const ApprovedCommand c{id, ++seq, position, l.now, l.now + life};
    l.session.offer(c);
    last = c;
  }
};

Ramp ramp_from_here(BusLoop& l, const AuthorityId& id, double velocity) {
  Ramp r;
  r.id = id;
  for (std::size_t i = 0; i < kNodes; ++i) {
    r.position[i] = static_cast<double>(l.drives[i]->joint().position_nrad) * 1e-9;
    r.step[i] = velocity * 0.010;
  }
  return r;
}

void stream(BusLoop& l, Ramp& r, Duration d) {
  const MonoTime end = l.now + d;
  std::optional<MonoTime> last_sync;
  while (l.now < end) {
    l.step();
    if (l.sync_this_step) last_sync = l.now;
    if (last_sync && l.now == *last_sync + kTBus - kW) r.offer(l);
  }
}

std::optional<MonoTime> first_quick_stop(const BusLoop& l, std::size_t node) {
  for (const DriveRecord& r : l.drive_events) {
    if (r.node == node && r.event.kind == DriveEventKind::kQuickStop) return r.event.at;
  }
  return std::nullopt;
}

// ============================ bring-up ============================

TEST(Session, ConfigureProbesIdentityAndTag) {
  BusLoop l;
  l.power_on();
  l.step();
  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  const canopen_master::Identity eds = canopen_master::eds_identity();
  std::array<std::uint32_t, kNodes> boots{};
  for (std::size_t i = 0; i < kNodes; ++i) {
    const canopen_master::NodeView v = l.session.node(i);
    EXPECT_EQ(v.profile, NodeProfile::kVirtual) << i;
    ASSERT_TRUE(v.probe.identity[0] && v.probe.identity[1] && v.probe.identity[2]);
    EXPECT_EQ(*v.probe.identity[0], eds.vendor);
    EXPECT_EQ(*v.probe.identity[1], eds.product);
    EXPECT_EQ(*v.probe.identity[2], eds.revision);
    EXPECT_TRUE(v.probe.identity[3].has_value());
    EXPECT_EQ(v.probe.boot_id, l.drives[i]->issuer().boot_id());
    EXPECT_EQ(v.boot_id, l.drives[i]->issuer().boot_id());
    EXPECT_EQ(v.probe.command_timeout_ms, 30U);
    EXPECT_EQ(v.probe.mode_display, 8U);
    EXPECT_EQ(v.probe.committed_attempt, 0U);
    EXPECT_EQ(v.probe.exec_tag, 0U);  // No tag before a commit.
    boots[i] = *v.boot_id;
    // On the wire: the ten probe uploads, then Reset Communication, then 0x2013 and 0x2016.
    const std::array<std::pair<std::uint16_t, std::uint8_t>, 10> probe{{{0x1000, 0},
                                                                        {0x1018, 1},
                                                                        {0x1018, 2},
                                                                        {0x1018, 3},
                                                                        {0x1018, 4},
                                                                        {0x2013, 0},
                                                                        {0x2014, 0},
                                                                        {0x2016, 0},
                                                                        {0x6061, 0},
                                                                        {0x2012, 0}}};
    std::uint64_t reset_at = 0;
    for (const WireFrame& w : l.wire) {
      if (is_nmt(w, cc::NmtCommand::kResetCommunication, i)) reset_at = w.order;
    }
    ASSERT_NE(reset_at, 0U) << "no Reset Communication to node " << i;
    std::vector<std::pair<std::uint16_t, std::uint8_t>> before, after;
    for (const WireFrame& w : l.wire) {
      const auto s = sdo_request(w);
      if (!s || s->node != i) continue;
      EXPECT_EQ(s->sdo.type, cc::SdoType::kUploadRequest);
      (w.order < reset_at ? before : after).emplace_back(s->sdo.address.index, s->sdo.address.sub);
    }
    EXPECT_EQ(before, std::vector(probe.begin(), probe.end())) << "node " << i;
    const std::vector<std::pair<std::uint16_t, std::uint8_t>> reread{{0x2013, 0}, {0x2016, 0}};
    EXPECT_EQ(after, reread) << "node " << i;
  }
  for (std::size_t i = 0; i < kNodes; ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      EXPECT_NE(boots[i], boots[j]);
      EXPECT_NE(drive_core::exec_tag_start(boots[i]), drive_core::exec_tag_start(boots[j]));
    }
  }
  const runtime_core::DeviceCapabilities caps = l.session.capabilities();
  EXPECT_EQ(caps.device_side_expiry, runtime_core::Support::kSupported);
  EXPECT_EQ(caps.execution_generation, runtime_core::Support::kSupported);
  EXPECT_FALSE(l.session.profile_confirmed());  // Provisional until the first arm (C2).
  EXPECT_FALSE(l.session.inhibited());
}

TEST(Session, GenericNodeConfiguresWithoutExtensionReads) {
  BusLoop l;
  // Node 4 has no 0x2012: it answers the probe's upload with abort 0x06020000 (no object).
  l.intercept[3] = canopen_master::testing::without_object(3, 0x2012);
  l.power_on();
  l.step();
  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  EXPECT_EQ(l.session.node(3).profile, NodeProfile::kGeneric);
  for (std::size_t i : {0U, 1U, 2U, 4U, 5U}) {
    EXPECT_EQ(l.session.node(i).profile, NodeProfile::kVirtual) << i;
  }
  const runtime_core::DeviceCapabilities caps = l.session.capabilities();
  const runtime_core::DeviceCapabilities generic = runtime_core::generic_cia402_profile();
  EXPECT_EQ(caps.device_side_expiry, generic.device_side_expiry);
  EXPECT_EQ(caps.execution_generation, generic.execution_generation);
  EXPECT_EQ(caps.apply_ack, generic.apply_ack);
  EXPECT_EQ(caps.local_stop, generic.local_stop);
  // Node 4: the probe's 0x2012 upload is its last SDO request; no reset, nothing afterwards.
  std::uint64_t probe_tag_at = 0;
  for (const WireFrame& w : l.wire) {
    const auto s = sdo_request(w);
    if (s && s->node == 3 && s->sdo.address.index == 0x2012) probe_tag_at = w.order;
  }
  ASSERT_NE(probe_tag_at, 0U) << "INCONCLUSIVE: the probe never read 0x2012 of node 4";
  for (const WireFrame& w : l.wire) {
    EXPECT_FALSE(is_nmt(w, cc::NmtCommand::kResetCommunication, 3));
    const auto s = sdo_request(w);
    if (s && s->node == 3) {
      EXPECT_LE(w.order, probe_tag_at) << "SDO after the probe";
    }
  }
  EXPECT_FALSE(l.session.inhibited());
}

// Only an answer makes a node generic: a drive without an object aborts the read.
// A probe read that got no answer (a lost frame) says nothing about the node, so configure fails
// instead of confirming its stops later without the drive-flags check of a vdrive (C18).
TEST(Session, UnansweredProbeReadFailsConfigure) {
  BusLoop l;
  bool dropped = false;
  l.filter = [&](const WireFrame& w) {
    const std::optional<SdoAt> s = sdo_response(w);
    if (!dropped && s && s->node == 0 && s->sdo.address.index == 0x2012) {
      dropped = true;
      return Fate::kDrop;
    }
    return Fate::kDeliver;
  };
  l.power_on();
  l.step();
  EXPECT_EQ(l.configure(), OpState::kFailed);
  ASSERT_TRUE(dropped) << "INCONCLUSIVE: no probe answer was lost";
  EXPECT_NE(l.session.node(0).profile, NodeProfile::kGeneric);
  // A configure whose reads are all answered finds the vdrive.
  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.node(i).profile, NodeProfile::kVirtual) << i;
  }
}

TEST(Session, ActivateReachesSwitchedOnWithoutEnable) {
  BusLoop l;
  bring_up(l);
  l.run(milliseconds(100));
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.drives[i]->cia402().state(), Cia402State::kSwitchedOn) << i;
    EXPECT_EQ(l.drives[i]->nmt().state(), cc::NmtState::kOperational) << i;
  }
  for (const WireFrame& w : l.wire) {
    EXPECT_FALSE(is_controlword(w, 0x0F)) << "an enable during activation";
    EXPECT_FALSE(is_command_pdo(w)) << "a command before arming";
  }
  EXPECT_FALSE(l.session.inhibited());
  EXPECT_EQ(l.session.counts().unexpected, 0U);
}

// ============================ arm ============================

TEST(Session, ArmCommitsThenEnablesAfterSecondUpdate) {
  BusLoop l;
  bring_up_and_arm(l);
  std::uint64_t last_commit = 0;
  std::uint64_t first_command = 0;
  std::uint64_t first_enable = 0;
  std::vector<MonoTime> update_slots;  // Slots with RPDOs before the first enable.
  for (const WireFrame& w : l.wire) {
    if (const auto s = sdo_request(w); s && is_download(*s, 0x2011)) last_commit = w.order;
    if (is_command_pdo(w) && first_command == 0) first_command = w.order;
    if (is_controlword(w, 0x0F) && first_enable == 0) first_enable = w.order;
    if (rpdo1(w) && first_enable == 0 && (update_slots.empty() || update_slots.back() != w.at)) {
      update_slots.push_back(w.at);
    }
  }
  ASSERT_NE(last_commit, 0U);
  ASSERT_NE(first_enable, 0U);
  EXPECT_LT(last_commit, first_command) << "a command before every commit was written";
  EXPECT_EQ(update_slots.size(), 2U) << "enable after exactly two stream updates";
  std::size_t enables = 0;
  for (const WireFrame& w : l.wire) {
    if (is_controlword(w, 0x0F)) {
      ++enables;
      EXPECT_EQ(w.at, update_slots.back()) << "enable in the slot of the second update";
    }
  }
  EXPECT_EQ(enables, kNodes);
  EXPECT_EQ(l.session.armed_id(), kA);
  EXPECT_TRUE(l.session.profile_confirmed());
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.drives[i]->cia402().state(), Cia402State::kOperationEnabled) << i;
    EXPECT_EQ(l.session.node(i).armed_tag, l.drives[i]->issuer().current()) << i;
    EXPECT_EQ(l.drives[i]->issuer().generation(), kA.generation.value);
  }
  EXPECT_FALSE(l.session.inhibited());
}

TEST(Session, FirstAttemptAboveObservedCommitted) {
  BusLoop l;
  l.power_on();
  l.run(milliseconds(150));
  // Before this session ever configures, another master committed attempt 7 on node 2.
  const std::size_t n = 1;
  const auto sdo_write = [&](std::uint16_t index, std::uint8_t sub, std::uint32_t value) {
    cc::Sdo s{};
    s.type = cc::SdoType::kDownloadRequest;
    s.address = {index, sub};
    s.size = 4;
    s.value = value;
    const auto r = l.to_drive(n, *cc::encode_sdo(node_id(n), s));
    ASSERT_EQ(r.size(), 1U);
    const auto reply = cc::decode_sdo(node_id(n), r[0]);
    ASSERT_TRUE(reply && reply->type == cc::SdoType::kDownloadResponse) << std::hex << index;
  };
  l.to_drive(n, cc::encode_nmt({cc::NmtCommand::kStart, node_id(n)}));
  l.to_drive(n, cc::pack_rpdo3(node_id(n), {0x06}));
  l.to_drive(n, cc::pack_rpdo3(node_id(n), {0x07}));
  const drive_core::CommitRequest seven{7, 5, 0, 3};
  sdo_write(0x2010, 4, 7);
  sdo_write(0x2010, 1, 5);
  sdo_write(0x2010, 2, 0);
  sdo_write(0x2010, 3, 3);
  sdo_write(0x2011, 0, seven.crc());
  ASSERT_EQ(l.drives[n]->committed_attempt(), 7U) << "INCONCLUSIVE: setup commit failed";

  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  EXPECT_EQ(l.session.node(n).committed_attempt, 7U);
  ASSERT_EQ(l.activate(), OpState::kSucceeded);
  ASSERT_EQ(l.arm(kA, milliseconds(500)), OpState::kSucceeded);
  EXPECT_EQ(l.drives[n]->committed_attempt(), 8U);
  for (const WireFrame& w : l.wire) {
    const auto s = sdo_request(w);
    if (s && is_download(*s, 0x2010, 4)) {
      EXPECT_EQ(s->sdo.value, s->node == n ? 8U : 1U) << "node " << s->node;
    }
  }
}

TEST(Session, ColdStartArmWaitsOutQuarantine) {
  BusLoop l;
  const MonoTime boot = l.now;
  l.power_on();
  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  ASSERT_EQ(l.activate(), OpState::kSucceeded);
  ASSERT_LE(l.now, boot + milliseconds(20)) << "INCONCLUSIVE: bring-up slower than 20 ms";
  l.run(boot + milliseconds(20) - l.now);
  ASSERT_EQ(l.arm(kA, milliseconds(800)), OpState::kSucceeded);
  EXPECT_EQ(l.session.counts().quarantine_retries, kNodes);
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.node(i).commit_retries, 1) << i;
    EXPECT_EQ(l.drives[i]->committed_attempt(), 1U);
  }
  // Per node: the first 0x2011 inside the quarantine is refused, the retry after it succeeds.
  std::array<std::vector<MonoTime>, kNodes> commits;
  for (const WireFrame& w : l.wire) {
    if (const auto s = sdo_request(w); s && is_download(*s, 0x2011))
      commits[s->node].push_back(w.at);
  }
  for (std::size_t i = 0; i < kNodes; ++i) {
    ASSERT_EQ(commits[i].size(), 2U) << i;
    EXPECT_LT(commits[i][0], boot + milliseconds(100));
    EXPECT_GE(commits[i][1], boot + milliseconds(100) + kTBus);
  }
  EXPECT_FALSE(l.session.inhibited());
}

TEST(Session, AttemptIdStrictlyIncreasesAcrossArms) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  ASSERT_EQ(l.arm(kB, milliseconds(800)), OpState::kSucceeded);
  ASSERT_EQ(l.arm(kC, milliseconds(800)), OpState::kSucceeded);
  std::array<std::vector<std::uint32_t>, kNodes> attempts;
  for (const WireFrame& w : l.wire) {
    if (const auto s = sdo_request(w); s && is_download(*s, 0x2010, 4)) {
      attempts[s->node].push_back(s->sdo.value);
    }
  }
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(attempts[i], (std::vector<std::uint32_t>{1, 2, 3})) << i;
    EXPECT_EQ(l.drives[i]->committed_attempt(), 3U);
  }
  EXPECT_EQ(l.session.armed_id(), kC);
  EXPECT_FALSE(l.session.inhibited());
}

TEST(Session, GenerationChangeDisablesBeforeCommit) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 1.0);
  stream(l, r, milliseconds(100));
  ASSERT_EQ(std::abs(l.drives[0]->joint().velocity_nrad_s), drive_core::kVMaxNradS)
      << "INCONCLUSIVE: not moving";
  // Every staging or commit write reaching a drive while any drive is Operation Enabled.
  int violations = 0;
  int commit_writes = 0;
  l.filter = [&](const WireFrame& w) {
    if (const auto s = sdo_request(w); s && (is_download(*s, 0x2010) || is_download(*s, 0x2011))) {
      ++commit_writes;
      for (const auto& d : l.drives) {
        if (d->cia402().state() == Cia402State::kOperationEnabled) ++violations;
      }
    }
    return Fate::kDeliver;
  };
  ASSERT_EQ(l.arm(kB, milliseconds(800)), OpState::kSucceeded);
  EXPECT_EQ(commit_writes, static_cast<int>(5 * kNodes));
  EXPECT_EQ(violations, 0);
  for (const auto& d : l.drives) EXPECT_EQ(d->issuer().generation(), kB.generation.value);
  EXPECT_FALSE(l.session.inhibited());
}

// The hold is each node's actual position, so it is never taken from a stale sample.
// Node 1's TPDOs are lost while its SDO still answers: the arm fails before it sends node 1 a hold
// or Enable Operation.
TEST(Session, ArmDoesNotHoldOnAStaleSample) {
  BusLoop l;
  bring_up(l);
  l.filter = [&](const WireFrame& w) {
    const std::uint16_t c = w.frame.cob_id;
    return !w.from_master && (c == 0x181 || c == 0x281 || c == 0x381) ? Fate::kDrop
                                                                      : Fate::kDeliver;
  };
  l.run(milliseconds(100));
  const std::uint64_t mark = l.wire.back().order;
  EXPECT_EQ(l.arm(kA, milliseconds(800)), OpState::kFailed);
  for (const WireFrame& w : l.wire) {
    if (w.order <= mark) continue;
    EXPECT_FALSE(rpdo1(w) && rpdo1(w)->node == 0) << "a hold was sent to node 1";
    EXPECT_FALSE(is_controlword(w, 0x0F, 0)) << "node 1 was sent Enable Operation";
  }
}

TEST(Session, ArmPhasesAreGroupWide) {
  canopen_master::MasterConfig mc = canopen_master::testing::default_master_config();
  mc.sdo_timeout = milliseconds(5000);  // The op deadline, not the SDO timeout, ends the arm.
  BusLoop l(mc);
  bring_up(l);
  bool arming = false;
  l.filter = [&](const WireFrame& w) {
    // Node 6's commit answers are held past the op deadline.
    return arming && sdo_response(w) && sdo_response(w)->node == 5 ? Fate::kHold : Fate::kDeliver;
  };
  const hal_contract::OpTicket t = l.ticket(hal_contract::kArmTimeout);
  arming = true;
  l.session.arm(t, {kA, l.now + milliseconds(800), t.op_id});
  EXPECT_EQ(l.wait(t.op_id, milliseconds(1200)), OpState::kFailed);
  ASSERT_FALSE(l.held.empty()) << "INCONCLUSIVE: nothing of node 6 was held";
  for (std::size_t i = 0; i < 5; ++i) {
    EXPECT_EQ(l.drives[i]->committed_attempt(), 1U) << "INCONCLUSIVE: node " << i;
  }
  arming = false;
  const std::uint64_t failed_at = l.wire.back().order;
  for (const WireFrame& w : l.held) l.deliver_from_drive(w.frame);
  l.run(milliseconds(200));
  for (const WireFrame& w : l.wire) {
    EXPECT_FALSE(is_controlword(w, 0x0F));
    EXPECT_FALSE(is_command_pdo(w));
    const auto s = sdo_request(w);
    if (w.order > failed_at && s) {
      EXPECT_FALSE(is_download(*s, 0x2010) || is_download(*s, 0x2011)) << "node " << s->node;
    }
  }
  for (const auto& d : l.drives) EXPECT_NE(d->cia402().state(), Cia402State::kOperationEnabled);
  EXPECT_TRUE(l.session.inhibited());
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kArmFailed));
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kNotEnabled) << i;
  }
}

TEST(Session, TimedOutArmNeverEnablesLater) {
  canopen_master::MasterConfig mc = canopen_master::testing::default_master_config();
  mc.sdo_timeout = milliseconds(5000);  // The held answers are still awaited when they arrive.
  BusLoop l(mc);
  bring_up(l);
  bool arming = false;
  l.filter = [&](const WireFrame& w) {
    return arming && sdo_response(w) ? Fate::kHold : Fate::kDeliver;
  };
  const hal_contract::OpTicket t = l.ticket(hal_contract::kArmTimeout);
  arming = true;
  l.session.arm(t, {kA, l.now + milliseconds(800), t.op_id});
  l.step();  // The arm starts; its first SDO requests leave, their answers are held.
  ASSERT_EQ(l.session.op_state(t.op_id), OpState::kPending);
  // The worker sleeps past the deadline; nobody waits for the op.
  l.advance(milliseconds(1100));
  EXPECT_EQ(l.session.op_state(t.op_id), OpState::kFailed);
  ASSERT_FALSE(l.held.empty()) << "INCONCLUSIVE: no SDO answer was held";
  const std::uint64_t failed_at = l.wire.back().order;
  arming = false;
  for (const WireFrame& w : l.held) l.deliver_from_drive(w.frame);
  l.run(milliseconds(300));
  for (const WireFrame& w : l.wire) {
    EXPECT_FALSE(is_controlword(w, 0x0F));
    EXPECT_FALSE(is_command_pdo(w));
    // The timed-out op sends nothing more: no staging or commit request after it failed.
    const auto s = sdo_request(w);
    if (w.order > failed_at && s) {
      EXPECT_FALSE(is_download(*s, 0x2010) || is_download(*s, 0x2011)) << "node " << s->node;
    }
  }
  for (const auto& d : l.drives) {
    EXPECT_NE(d->cia402().state(), Cia402State::kOperationEnabled);
    EXPECT_EQ(d->committed_attempt(), 0U) << "a commit completed after the op failed";
  }
}

TEST(Session, DelayedEnableAfterCancelDoesNotReenable) {
  BusLoop l;
  bring_up(l);
  // Node 1's enable is captured: it never enables, so the arm is never confirmed and fails.
  l.filter = [&](const WireFrame& w) {
    return is_controlword(w, 0x0F, 0) ? Fate::kHold : Fate::kDeliver;
  };
  EXPECT_EQ(l.arm(kA, milliseconds(800)), OpState::kFailed);
  ASSERT_EQ(l.held.size(), 1U) << "INCONCLUSIVE: the enable was not captured";
  ASSERT_EQ(l.drives[1]->nmt().state(), cc::NmtState::kPreOperational) << "no fence";
  // The captured enable arrives after the fence, and a duplicate reaches every other node.
  for (std::size_t i = 0; i < kNodes; ++i) {
    l.deliver_from_master(cc::pack_rpdo3(node_id(i), {0x0F}));
  }
  l.run(milliseconds(100));
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_NE(l.drives[i]->cia402().state(), Cia402State::kOperationEnabled) << i;
    EXPECT_EQ(l.drives[i]->nmt().state(), cc::NmtState::kPreOperational) << i;
    EXPECT_TRUE(l.session.node(i).fenced) << i;
  }
  // Node 1 was sent the enable, so a disabled reading is no proof that it never enabled.
  // Its stop ends unconfirmed rather than never enabled.
  EXPECT_EQ(l.session.feedback().stop[0], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
}

// Nodes 4-6 were sent the enable, so Switched On at rest is no proof that it never took effect:
// a delayed or replayed answer can look the same.
// Their stops end unconfirmed, never as never enabled.
TEST(Session, PartialEnableStopsPerState) {
  BusLoop l;
  bring_up(l);
  // Nodes 4-6 never get their enable: the arm is cancelled with 3 of 6 enabled.
  l.filter = [&](const WireFrame& w) {
    const auto n = node_of(w.frame, 0x400);
    return is_controlword(w, 0x0F) && n && *n >= 3 ? Fate::kDrop : Fate::kDeliver;
  };
  EXPECT_EQ(l.arm(kA, milliseconds(800)), OpState::kFailed);
  for (std::size_t i = 0; i < 3; ++i) {
    ASSERT_TRUE(first_quick_stop(l, i)) << "INCONCLUSIVE: node " << i << " never enabled";
  }
  l.run(milliseconds(300));
  for (std::size_t i = 0; i < kNodes; ++i) {
    const StopStatus s = l.session.feedback().stop[i];
    if (i < 3) {
      EXPECT_EQ(s, StopStatus::kConfirmed) << i;
      EXPECT_EQ(l.drives[i]->cia402().state(), Cia402State::kQuickStopActive) << i;
    } else {
      EXPECT_EQ(s, StopStatus::kUnconfirmed) << i;
      EXPECT_EQ(l.drives[i]->cia402().state(), Cia402State::kSwitchedOn) << i;
    }
  }
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
}

TEST(Session, OldCommandQueuedBeforeRearmIsDiscarded) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.2);
  stream(l, r, milliseconds(60));
  // A command queued in the box, then a re-arm before the next slot.
  Joints odd{};
  odd.fill(0.123456);
  const hal_contract::CommandCounters before = l.session.feedback().counters;
  l.session.offer({kA, r.seq + 1, odd, l.now, l.now + milliseconds(48)});
  ASSERT_EQ(l.arm(kB, milliseconds(800)), OpState::kSucceeded);
  l.run(milliseconds(50));
  // Discarded by the arm: neither dispatched, nor superseded, nor expired in the box later.
  EXPECT_EQ(l.session.feedback().counters.expired_before_dispatch, before.expired_before_dispatch);
  EXPECT_EQ(l.session.feedback().counters.superseded, before.superseded);
  for (const WireFrame& w : l.wire) {
    if (const auto p = rpdo1(w)) {
      EXPECT_NE(p->pdo.target_position, 123456) << "old command sent";
    }
  }
}

TEST(Session, FullLifecycleRaisesNoInhibit) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  l.run(milliseconds(50));
  ASSERT_EQ(l.deactivate(), OpState::kSucceeded);
  ASSERT_EQ(l.activate(), OpState::kSucceeded);
  ASSERT_EQ(l.arm(kB, milliseconds(800)), OpState::kSucceeded);
  l.run(milliseconds(50));
  EXPECT_FALSE(l.session.inhibited());
  EXPECT_EQ(l.session.counts().unexpected, 0U);
  EXPECT_FALSE(l.session.feedback().faults.any());
}

TEST(Session, NeverWritesConstObjects) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.3);
  stream(l, r, milliseconds(50));
  ASSERT_EQ(l.arm(kB, milliseconds(800)), OpState::kSucceeded);
  ASSERT_EQ(l.deactivate(), OpState::kSucceeded);
  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  std::size_t downloads = 0;
  for (const WireFrame& w : l.wire) {
    const auto s = sdo_request(w);
    if (!s || s->sdo.type != cc::SdoType::kDownloadRequest) continue;
    ++downloads;
    const std::uint16_t x = s->sdo.address.index;
    const bool pdo_object = (x >= 0x1400 && x <= 0x1402) || (x >= 0x1600 && x <= 0x1602) ||
                            (x >= 0x1800 && x <= 0x1802) || (x >= 0x1A00 && x <= 0x1A02);
    EXPECT_FALSE(x == 0x1017 || pdo_object) << std::hex << x;
  }
  EXPECT_GT(downloads, 0U) << "INCONCLUSIVE: no SDO download at all";
}

// ============================ inhibit and stops ============================

TEST(Session, InhibitAfterRearmQuickStopsAll) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp ra = ramp_from_here(l, kA, 0.5);
  stream(l, ra, milliseconds(100));
  // The re-arm disables and confirms each stop before its commit (C9 phase 2).
  ASSERT_EQ(l.arm(kB, milliseconds(800)), OpState::kSucceeded);
  Ramp rb = ramp_from_here(l, kB, 1.0);
  stream(l, rb, milliseconds(100));
  for (std::size_t i = 0; i < kNodes; ++i) {
    ASSERT_EQ(l.drives[i]->cia402().state(), Cia402State::kOperationEnabled) << "INCONCLUSIVE";
    ASSERT_EQ(std::abs(l.drives[i]->joint().velocity_nrad_s), drive_core::kVMaxNradS)
        << "INCONCLUSIVE: not moving";
    // A stop of the old arm is not a stop of this one.
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kNone) << i;
  }
  const MonoTime inhibit_at = l.now;
  const std::uint64_t mark = l.wire.back().order;
  l.session.inhibit(l.now);
  l.step();
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kStopping) << i;
  }
  std::array<std::optional<MonoTime>, kNodes> confirmed_at{};
  for (int k = 0; k < 150; ++k) {
    l.step();
    for (std::size_t i = 0; i < kNodes; ++i) {
      if (!confirmed_at[i] && l.session.feedback().stop[i] == StopStatus::kConfirmed) {
        confirmed_at[i] = l.now;
      }
    }
  }
  for (std::size_t i = 0; i < kNodes; ++i) {
    std::optional<MonoTime> qs;
    for (const WireFrame& w : l.wire) {
      if (w.order > mark && is_controlword(w, 0x02, i)) {
        qs = w.at;
        break;
      }
    }
    ASSERT_TRUE(qs) << "no Quick Stop to node " << i;
    EXPECT_LE(*qs - inhibit_at, Duration{2 * kTBus.ns}) << i;
    ASSERT_TRUE(confirmed_at[i]) << i;
    // Fresh evidence only: braking from 1 rad/s takes 0.1 s before any sample is at rest.
    EXPECT_GE(*confirmed_at[i] - inhibit_at, milliseconds(100)) << i;
    EXPECT_EQ(l.drives[i]->cia402().state(), Cia402State::kQuickStopActive) << i;
  }
}

TEST(Session, ConfigureClearsInhibitAfterStop) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.5);
  stream(l, r, milliseconds(100));
  // Approvals stop: every drive stops on its own (timeout or expiry), the session latches.
  ASSERT_TRUE(l.run_until([&] { return l.session.inhibited(); }, milliseconds(200)));
  const std::uint64_t latched_at = l.wire.back().order;
  l.run(milliseconds(250));
  for (std::size_t i = 0; i < kNodes; ++i) {
    ASSERT_EQ(l.drives[i]->cia402().state(), Cia402State::kQuickStopActive) << "INCONCLUSIVE";
    ASSERT_EQ(l.drives[i]->nmt().state(), cc::NmtState::kOperational) << "INCONCLUSIVE";
  }
  // From here the nodes are Operational, in Quick Stop Active, with the old applied_tag, and
  // SDO answers take a W, so TPDOs keep arriving while configure probes.
  l.sdo_round_trip = true;
  // The TPDOs node 1 sent last (Quick Stop Active, old applied_tag), to replay as if they were
  // still in flight when configure takes the node to Pre-operational.
  std::vector<cc::Frame> in_flight;
  for (const WireFrame& w : l.wire) {
    if (!w.from_master &&
        (w.frame.cob_id == 0x181 || w.frame.cob_id == 0x281 || w.frame.cob_id == 0x381)) {
      in_flight.push_back(w.frame);
    }
  }
  ASSERT_GE(in_flight.size(), 3U) << "INCONCLUSIVE";
  in_flight.erase(in_flight.begin(), in_flight.end() - 3);
  const hal_contract::OpTicket t = l.ticket(hal_contract::kConfigureTimeout);
  l.session.configure(t);
  l.step();
  ASSERT_EQ(l.session.op_state(t.op_id), OpState::kPending) << "INCONCLUSIVE: configure ended";
  for (const cc::Frame& f : in_flight) l.deliver_from_drive(f);
  ASSERT_EQ(l.wait(t.op_id, milliseconds(3100)), OpState::kSucceeded)
      << (l.session.op_error(t.op_id) != nullptr ? l.session.op_error(t.op_id) : "");
  EXPECT_FALSE(l.session.inhibited());
  EXPECT_FALSE(l.session.feedback().faults.any());
  EXPECT_EQ(l.session.phase(), SessionPhase::kConfigured);
  l.run(milliseconds(200));
  EXPECT_FALSE(l.session.inhibited());
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.drives[i]->nmt().state(), cc::NmtState::kPreOperational) << i;
    EXPECT_NE(l.drives[i]->cia402().state(), Cia402State::kOperationEnabled) << i;
  }
  // No actuation and no command or enable at any point after the latch.
  for (const DriveRecord& e : l.drive_events) {
    if (e.order > latched_at) {
      EXPECT_NE(e.event.kind, DriveEventKind::kActuated) << e.node;
    }
  }
  for (const WireFrame& w : l.wire) {
    if (w.order > latched_at) {
      EXPECT_FALSE(is_command_pdo(w));
      EXPECT_FALSE(is_controlword(w, 0x0F));
    }
  }
}

// The first Quick Stop to `node` after wire order `mark`.
std::optional<MonoTime> quick_stop_after(const BusLoop& l, std::uint64_t mark, std::size_t node) {
  for (const WireFrame& w : l.wire) {
    if (w.order > mark && is_controlword(w, 0x02, node)) return w.at;
  }
  return std::nullopt;
}

TEST(Session, HeartbeatLossWhileArmedInhibits) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.5);
  stream(l, r, milliseconds(50));
  const std::uint64_t mark = l.wire.back().order;
  l.heartbeat_muted[4] = true;  // Node 5's heartbeat stops; its TPDOs keep coming.
  std::optional<MonoTime> latched;
  const MonoTime end = l.now + milliseconds(500);
  std::optional<MonoTime> last_sync;
  while (l.now < end && !latched) {
    l.step();
    if (l.session.inhibited()) latched = l.now;
    if (l.sync_this_step) last_sync = l.now;
    if (last_sync && l.now == *last_sync + kTBus - kW) r.offer(l);
  }
  ASSERT_TRUE(latched) << "no inhibit on heartbeat loss";
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kNodeLost));
  EXPECT_FALSE(l.session.feedback().faults.has(Fault::kPolicyStop)) << "latched for another cause";
  l.run(milliseconds(250));
  for (std::size_t i = 0; i < kNodes; ++i) {
    const std::optional<MonoTime> qs = quick_stop_after(l, mark, i);
    ASSERT_TRUE(qs) << "no Quick Stop to node " << i;
    EXPECT_LE(*qs - *latched, Duration{2 * kTBus.ns}) << i;
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kConfirmed) << i;
  }
}

TEST(Session, FeedbackAgeWhileArmedInhibits) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.5);
  stream(l, r, milliseconds(50));
  ASSERT_FALSE(l.session.inhibited()) << "INCONCLUSIVE";
  // Node 2's TPDOs stop reaching the master; it keeps running and answering everything else.
  const MonoTime cut = l.now;
  const std::uint64_t mark = l.wire.back().order;
  l.filter = [](const WireFrame& w) {
    const bool tpdo =
        !w.from_master && (node_of(w.frame, 0x180) == 1U || node_of(w.frame, 0x280) == 1U ||
                           node_of(w.frame, 0x380) == 1U);
    return tpdo ? Fate::kDrop : Fate::kDeliver;
  };
  std::optional<MonoTime> latched;
  std::optional<MonoTime> last_sync;
  while (l.now < cut + milliseconds(100) && !latched) {
    l.step();
    if (l.session.inhibited()) latched = l.now;
    if (l.sync_this_step) last_sync = l.now;
    if (last_sync && l.now == *last_sync + kTBus - kW) r.offer(l);
  }
  ASSERT_TRUE(latched) << "no inhibit on stale feedback";
  // Older than max_feedback_age (20 ms) is detected at the first tick past it.
  EXPECT_LE(*latched - cut, canopen_master::testing::plus(milliseconds(20), kTBus));
  EXPECT_GT(*latched - cut, milliseconds(10));
  const hal_contract::FaultSet f = l.session.feedback().faults;
  EXPECT_TRUE(f.has(Fault::kInhibited));
  EXPECT_FALSE(f.has(Fault::kPolicyStop) || f.has(Fault::kDriveFault) || f.has(Fault::kNodeLost))
      << "latched for another cause";
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_TRUE(quick_stop_after(l, mark, i)) << "no Quick Stop to node " << i;
  }
}

TEST(Session, PeerWithoutAppliedTagFailsConfirmation) {
  BusLoop l;
  // Node 4 as a scripted peer: commits like a vdrive but its TPDO3 never reports a tag.
  l.rewrite = [](bool from_master, const cc::Frame& f) -> std::optional<cc::Frame> {
    if (from_master) return std::nullopt;
    return canopen_master::testing::without_applied_tag(3, f);
  };
  bring_up(l);
  const MonoTime posted = l.now;
  EXPECT_EQ(l.arm(kA, milliseconds(800)), OpState::kFailed);
  ASSERT_NE(l.drives[3]->committed_attempt(), 0U) << "INCONCLUSIVE: node 4 never committed";
  // Failed by the 4 x T_bus confirmation window after the enable, not by the 1 s op deadline.
  EXPECT_LT(l.now - posted, milliseconds(200));
  EXPECT_TRUE(l.session.inhibited());
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kArmFailed));
  EXPECT_FALSE(l.session.armed_id());
  EXPECT_FALSE(l.session.profile_confirmed());
  EXPECT_EQ(l.session.capabilities().device_side_expiry, runtime_core::Support::kUnsupported)
      << "the profile drops to generic (C2)";
  l.run(milliseconds(250));
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_TRUE(l.session.node(i).fenced) << i;
    EXPECT_NE(l.drives[i]->cia402().state(), Cia402State::kOperationEnabled) << i;
  }
}

TEST(Session, FailedOpLeavesNoQueuedSdo) {
  BusLoop l;
  l.power_on();
  l.run(milliseconds(150));
  // The boot-ups after configure's Reset Communication are held: their re-reads are queued from
  // event handling, so they would only leave with the master's next call.
  bool configuring = false;
  l.filter = [&](const WireFrame& w) {
    const bool boot_up =
        !w.from_master && node_of(w.frame, 0x700) && w.frame.dlc == 1 && w.frame.data[0] == 0;
    return configuring && boot_up ? Fate::kHold : Fate::kDeliver;
  };
  const hal_contract::OpTicket t = l.ticket(hal_contract::kConfigureTimeout);
  configuring = true;
  l.session.configure(t);
  l.step();
  ASSERT_EQ(l.held.size(), kNodes) << "INCONCLUSIVE: the boot-ups were not held";
  configuring = false;
  // One boot-up arrives: node 1's re-read is queued in the master and not yet on the wire.
  l.deliver_from_drive(l.held.front().frame);
  const std::uint64_t mark = l.wire.back().order;
  l.session.inhibit(l.now);  // The op fails before the master's next call.
  ASSERT_EQ(l.session.op_state(t.op_id), OpState::kFailed);
  l.run(milliseconds(50));
  for (const WireFrame& w : l.wire) {
    if (w.order > mark) {
      EXPECT_FALSE(sdo_request(w)) << "an SDO request of the failed op left";
    }
  }
}

TEST(Session, RefusesUnrepresentableTargets) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.2);
  stream(l, r, milliseconds(40));
  const std::uint64_t mark = l.wire.back().order;
  Joints bad = r.position;
  for (const double v : {std::nan(""), HUGE_VAL, 3000.0, -2148.0}) {
    bad[2] = v;  // 3000 rad and -2148 rad do not fit int32 urad.
    l.session.offer({kA, r.seq + 1, bad, l.now, l.now + milliseconds(48)});
  }
  EXPECT_EQ(l.session.counts().refused, 4U);
  l.run(milliseconds(20));
  for (const WireFrame& w : l.wire) {
    if (const auto p = rpdo1(w); p && w.order > mark && p->node == 2) {
      // Only the last good command repeats: no refused, zeroed or clamped target.
      EXPECT_EQ(p->pdo.target_position, std::lround(r.position[2] * 1e6));
    }
  }
}

TEST(Session, ForeignAppliedTagInhibits) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  ASSERT_FALSE(l.session.inhibited()) << "INCONCLUSIVE";
  // Node 2 reports a sample whose applied_tag is neither its pending nor its armed tag.
  const std::uint16_t armed = l.drives[1]->issuer().current();
  const std::uint16_t seq = static_cast<std::uint16_t>(l.session.join().node(1)->sample_seq + 1);
  l.deliver_from_drive(cc::pack_tpdo1(node_id(1), {0x1237, 0, seq}));
  l.deliver_from_drive(cc::pack_tpdo2(node_id(1), {0, seq, 0}));
  l.deliver_from_drive(
      cc::pack_tpdo3(node_id(1), {wire_us(l.now), seq, static_cast<std::uint16_t>(armed + 1)}));
  EXPECT_TRUE(l.session.inhibited());
  l.run(milliseconds(250));
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kConfirmed) << i;
  }
}

TEST(Session, OneNodeStopInhibitsGroup) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.5);
  stream(l, r, milliseconds(100));
  l.filter = [](const WireFrame& w) {
    return w.from_master && w.frame.cob_id == 0x303 ? Fate::kDrop : Fate::kDeliver;
  };
  stream(l, r, milliseconds(400));
  const std::optional<MonoTime> stop3 = first_quick_stop(l, 2);
  ASSERT_TRUE(stop3) << "INCONCLUSIVE: node 3 never stopped";
  for (const DriveRecord& e : l.drive_events) {
    if (e.node == 2 && e.event.kind == DriveEventKind::kQuickStop) {
      EXPECT_EQ(e.event.reason, drive_core::QuickStopReason::kTimeout);  // Its own local stop.
      break;
    }
  }
  std::uint64_t last_quick_stop = 0;
  for (std::size_t i : {0U, 1U, 3U, 4U, 5U}) {
    std::optional<WireFrame> qs;
    for (const WireFrame& w : l.wire) {
      if (is_controlword(w, 0x02, i)) {
        qs = w;
        break;
      }
    }
    ASSERT_TRUE(qs) << "no Quick Stop to node " << i;
    EXPECT_LE(qs->at - *stop3, Duration{2 * kTBus.ns}) << i;
    last_quick_stop = std::max(last_quick_stop, qs->order);
  }
  for (const DriveRecord& e : l.drive_events) {
    if (e.order > last_quick_stop) {
      EXPECT_NE(e.event.kind, DriveEventKind::kActuated) << e.node;
    }
  }
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kConfirmed) << i;
  }
  EXPECT_TRUE(l.session.inhibited());
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kPolicyStop));
}

TEST(Session, FollowingErrorOnMovingAxisInhibitsGroup) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 1.0);
  stream(l, r, milliseconds(100));
  ASSERT_EQ(std::abs(l.drives[1]->joint().velocity_nrad_s), drive_core::kVMaxNradS)
      << "INCONCLUSIVE: not moving";
  l.inject_fault(1, drive_core::kErrorFollowing);
  ASSERT_EQ(l.drives[1]->cia402().state(), Cia402State::kFaultReactionActive);
  stream(l, r, milliseconds(400));
  // The first observation: the EMCY, or a TPDO1 reporting Fault Reaction Active.
  std::optional<MonoTime> seen;
  for (const WireFrame& w : l.wire) {
    if (!w.from_master && (w.frame.cob_id == 0x082 || w.frame.cob_id == 0x182)) {
      if (w.frame.cob_id == 0x082 ||
          (w.frame.data[0] & 0x4FU) == 0x0FU) {  // statusword Fault Reaction Active
        seen = w.at;
        break;
      }
    }
  }
  ASSERT_TRUE(seen) << "INCONCLUSIVE: the fault was never observable";
  for (std::size_t i : {0U, 2U, 3U, 4U, 5U}) {
    std::optional<MonoTime> qs;
    for (const WireFrame& w : l.wire) {
      if (is_controlword(w, 0x02, i)) {
        qs = w.at;
        break;
      }
    }
    ASSERT_TRUE(qs) << i;
    EXPECT_LE(*qs - *seen, Duration{2 * kTBus.ns}) << i;
  }
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kConfirmed) << i;
  }
  EXPECT_EQ(l.drives[1]->cia402().state(), Cia402State::kFault);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kDriveFault));
}

TEST(Session, LowSpeedTorqueLossIsUnconfirmed) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  // Node 4 creeps: 10 urad per command, i.e. 0.005 rad/s for the W after each actuation.
  Ramp r = ramp_from_here(l, kA, 0.0);
  r.step[3] = 10e-6;
  bool injected = false;
  const MonoTime end = l.now + milliseconds(300);
  while (l.now < end && !injected) {
    l.step();
    if (l.drives[3]->joint().velocity_nrad_s == 5'000'000) {
      l.inject_torque_loss(3);
      injected = true;
    } else if (l.sync_this_step) {
      r.offer(l);
    }
  }
  ASSERT_TRUE(injected) << "INCONCLUSIVE: node 4 never moved at 0.005 rad/s";
  bool ever_confirmed = false;
  for (int k = 0; k < 200; ++k) {
    l.step();
    ever_confirmed = ever_confirmed || l.session.feedback().stop[3] == StopStatus::kConfirmed;
  }
  EXPECT_LT(std::abs(l.drives[3]->joint().velocity_nrad_s), 10'000'000) << "below rest speed";
  EXPECT_FALSE(ever_confirmed);
  EXPECT_EQ(l.session.feedback().stop[3], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
}

TEST(Session, StopConfirmationWithinDerivedDeadline) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 1.0);
  stream(l, r, milliseconds(200));
  for (const auto& d : l.drives) {
    ASSERT_EQ(std::abs(d->joint().velocity_nrad_s), drive_core::kVMaxNradS) << "INCONCLUSIVE";
  }
  // Worst SYNC phase: the inhibit comes right after a SYNC was sampled.
  l.to_next_sync();
  r.offer(l);
  const MonoTime inhibit_at = l.now;
  l.session.inhibit(l.now);
  std::array<std::optional<MonoTime>, kNodes> confirmed_at{};
  for (int k = 0; k < 150; ++k) {
    l.step();
    for (std::size_t i = 0; i < kNodes; ++i) {
      if (!confirmed_at[i] && l.session.feedback().stop[i] == StopStatus::kConfirmed) {
        confirmed_at[i] = l.now;
      }
    }
  }
  for (std::size_t i = 0; i < kNodes; ++i) {
    ASSERT_TRUE(confirmed_at[i]) << i;
    EXPECT_LE(*confirmed_at[i] - inhibit_at, canopen_master::kStopConfirmDeadline) << i;
  }
}

TEST(Session, DeactivateConfirmsStopBeforePreop) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.5);
  stream(l, r, milliseconds(100));
  std::optional<std::array<StopStatus, kNodes>> at_preop;
  std::uint64_t preop_order = 0;
  l.filter = [&](const WireFrame& w) {
    if (!at_preop && is_nmt(w, cc::NmtCommand::kEnterPreOperational)) {
      at_preop = l.session.feedback().stop;
      preop_order = w.order;
    }
    return Fate::kDeliver;
  };
  const std::uint64_t start_order = l.wire.back().order;
  ASSERT_EQ(l.deactivate(), OpState::kSucceeded);
  l.run(milliseconds(50));
  ASSERT_TRUE(at_preop) << "no Enter Pre-operational";
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ((*at_preop)[i], StopStatus::kConfirmed) << i;
    EXPECT_EQ(l.drives[i]->cia402().state(), Cia402State::kSwitchedOn) << i;
    EXPECT_EQ(l.drives[i]->nmt().state(), cc::NmtState::kPreOperational) << i;
  }
  // TPDO1 kept flowing from every node until then: braking from 0.5 rad/s plus 5 rest samples.
  std::array<int, kNodes> tpdos{};
  for (const WireFrame& w : l.wire) {
    const auto n = node_of(w.frame, 0x180);
    if (!w.from_master && n && w.order > start_order) {
      EXPECT_LT(w.order, preop_order) << "a TPDO after Pre-operational";
      ++tpdos[*n];
    }
  }
  for (std::size_t i = 0; i < kNodes; ++i) EXPECT_GE(tpdos[i], 5 + 5) << i;
  EXPECT_FALSE(l.session.inhibited());
}

// The Enter Pre-operational of deactivate is lost: node 1 stays Operational, where an RPDO3 can
// still reach it.
// Its heartbeat keeps saying so, which latches the inhibit although the state never changes.
TEST(Session, NodeLeftOperationalAfterDeactivateLatches) {
  BusLoop l;
  bring_up_and_arm(l);
  l.filter = [&](const WireFrame& w) {
    return is_nmt(w, cc::NmtCommand::kEnterPreOperational, 0) ? Fate::kDrop : Fate::kDeliver;
  };
  ASSERT_EQ(l.deactivate(), OpState::kSucceeded) << "INCONCLUSIVE: deactivate failed";
  ASSERT_FALSE(l.session.inhibited()) << "INCONCLUSIVE: inhibited before any heartbeat";
  l.run(milliseconds(300));  // Three heartbeats.
  ASSERT_EQ(l.drives[0]->nmt().state(), cc::NmtState::kOperational)
      << "INCONCLUSIVE: the command was not lost";
  EXPECT_TRUE(l.session.inhibited());
}

// ============================ command stream ============================

TEST(Session, DispatchMarginBoundary) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  const Duration margin =
      canopen_master::testing::plus(canopen_master::testing::plus(kTBus, kW), milliseconds(1));
  std::uint64_t seq = 0;
  // Offers right after a SYNC: dispatched at the next slot, whose next SYNC is two T_bus away.
  const auto offer = [&](double target, MonoTime until) {
    Joints p{};
    p.fill(target);
    l.session.offer({kA, ++seq, p, l.now, until});
  };
  const auto sent_at = [&](MonoTime slot, std::int32_t target) {
    for (const WireFrame& w : l.wire) {
      if (const auto r1 = rpdo1(w); r1 && w.at == slot && r1->pdo.target_position == target) {
        return true;
      }
    }
    return false;
  };
  // A sent case command closes soon after its actuation and the drive stops, so the cases that
  // must not be sent come first, each followed by a long-lived command that keeps it running.
  struct Case {
    double target;
    Duration beyond;  // Past next SYNC + W + 1 ms.
    bool sent;
  };
  const std::array<Case, 4> cases{{{0.002, Duration{0}, false},
                                   {0.003, microseconds(-1), false},
                                   {0.004, Duration{999}, false},  // Floors to the margin.
                                   {0.001, microseconds(1), true}}};
  double keep = 0.0;
  for (const Case& c : cases) {
    l.to_next_sync();
    const MonoTime slot = l.now + kTBus;
    const MonoTime until = slot + margin + c.beyond;
    EXPECT_EQ(l.session.can_apply(until, l.now), c.sent) << c.target;
    offer(c.target, until);
    l.to_next_sync();
    ASSERT_EQ(l.now, slot);
    EXPECT_EQ(sent_at(slot, static_cast<std::int32_t>(std::lround(c.target * 1e6))), c.sent)
        << c.target;
    if (!c.sent) {
      keep += 1e-4;
      offer(keep, l.now + milliseconds(48));
    }
  }
  EXPECT_EQ(l.session.feedback().counters.expired_before_dispatch, 3U);
  EXPECT_FALSE(l.session.inhibited()) << "INCONCLUSIVE: the keep-alive commands did not hold";
}

TEST(Session, CommandValidityNeverExceedsApproval) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.3);
  std::map<std::int32_t, MonoTime> until_of_target;  // node 0 target -> approval valid_until
  const MonoTime end = l.now + milliseconds(300);
  int k = 0;
  const std::uint64_t start_order = l.wire.back().order;
  std::optional<MonoTime> last_sync;
  while (l.now < end) {
    l.step();
    if (l.sync_this_step) last_sync = l.now;
    if (!last_sync || l.now != *last_sync + kTBus - kW) continue;
    // 24..48 ms: each still open when the next one is actuated, so the drives keep running.
    r.life = milliseconds(24 + (k++ * 7) % 25);
    r.offer(l);
    until_of_target[static_cast<std::int32_t>(std::lround(r.position[0] * 1e6))] =
        r.last->valid_until;
  }
  std::map<std::uint16_t, std::int32_t> target_of_seq;
  std::size_t checked = 0;
  for (const WireFrame& w : l.wire) {
    if (w.order <= start_order) continue;
    if (const auto a = rpdo1(w); a && a->node == 0)
      target_of_seq[a->pdo.command_seq] = a->pdo.target_position;
    if (const auto b = rpdo2(w); b && b->node == 0) {
      const auto t = target_of_seq.find(b->pdo.command_seq);
      ASSERT_NE(t, target_of_seq.end());
      const auto u = until_of_target.find(t->second);
      if (u == until_of_target.end()) continue;  // A hold command.
      EXPECT_LE(b->pdo.valid_until_us, wire_us(u->second));
      ++checked;
    }
  }
  EXPECT_GT(checked, 10U) << "INCONCLUSIVE: few approved commands dispatched";
}

TEST(Session, NoNewDeadlineWithoutNewApproval) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.3);
  stream(l, r, milliseconds(100));
  const ApprovedCommand last = *r.last;
  const std::uint64_t stop_order = l.wire.back().order;
  l.run(milliseconds(100));  // Approvals stop.
  std::optional<od::Rpdo2> first;
  std::optional<od::Rpdo1> first1;
  std::size_t repeats = 0;
  for (const WireFrame& w : l.wire) {
    if (w.order <= stop_order) continue;
    if (const auto a = rpdo1(w); a && a->node == 0) {
      if (!first1) first1 = a->pdo;
      EXPECT_EQ(a->pdo.command_seq, first1->command_seq);
      EXPECT_EQ(a->pdo.target_position, first1->target_position);
    }
    if (const auto b = rpdo2(w); b && b->node == 0) {
      if (!first) first = b->pdo;
      EXPECT_EQ(b->pdo.command_seq, first->command_seq) << "a new seq without an approval";
      EXPECT_EQ(b->pdo.valid_until_us, first->valid_until_us) << "a new deadline";
      // None once less than T_bus remains.
      EXPECT_GT(static_cast<std::int64_t>(b->pdo.valid_until_us) - wire_us(w.at), kTBus.ns / 1000);
      ++repeats;
    }
  }
  ASSERT_TRUE(first1) << "INCONCLUSIVE: nothing after the last approval";
  EXPECT_EQ(first1->target_position,
            static_cast<std::int32_t>(std::lround(last.position[0] * 1e6)));
  EXPECT_EQ(first->valid_until_us, wire_us(last.valid_until));
  EXPECT_GE(repeats, 2U) << "INCONCLUSIVE: no repeat";
}

TEST(Session, DriveStopsAfterApprovalsStop) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  Ramp r = ramp_from_here(l, kA, 0.3);
  stream(l, r, milliseconds(100));
  const MonoTime stopped = l.now;
  l.run(milliseconds(200));
  for (std::size_t i = 0; i < kNodes; ++i) {
    std::optional<drive_core::DriveEvent> qs;
    for (const DriveRecord& e : l.drive_events) {
      if (e.node == i && e.event.kind == DriveEventKind::kQuickStop && e.event.at > stopped) {
        qs = e.event;
        break;
      }
    }
    ASSERT_TRUE(qs) << "node " << i << " kept going";
    EXPECT_TRUE(qs->reason == drive_core::QuickStopReason::kExpiry ||
                qs->reason == drive_core::QuickStopReason::kTimeout)
        << i;
    EXPECT_EQ(l.drives[i]->cia402().state(), Cia402State::kQuickStopActive) << i;
  }
}

// ============================ feedback join ============================

constexpr Duration kSkew{12'000'000};  // T_bus + W

void feed(FeedbackJoin& j, std::size_t node, std::uint16_t seq, MonoTime sampled, MonoTime rx,
          std::int32_t position = 0) {
  j.on_tpdo(node, od::Tpdo1{0x0237, position, seq}, rx);
  j.on_tpdo(node, od::Tpdo2{0, seq, 0}, rx);
  j.on_tpdo(node, od::Tpdo3{wire_us(sampled), seq, 0}, rx);
}

TEST(FeedbackJoin, IncompleteSampleIsNotPublished) {
  FeedbackJoin j(kSkew);
  const MonoTime t = kT0;
  for (std::size_t n = 1; n < kNodes; ++n) feed(j, n, 1, t, t);
  EXPECT_FALSE(j.on_tpdo(0, od::Tpdo1{0x0237, 5, 1}, t));
  EXPECT_FALSE(j.on_tpdo(0, od::Tpdo2{0, 1, 0}, t));
  EXPECT_FALSE(j.node(0));
  EXPECT_FALSE(j.latest()) << "a node with two of three TPDOs";
  EXPECT_TRUE(j.on_tpdo(0, od::Tpdo3{wire_us(t), 1, 0}, t));
  EXPECT_TRUE(j.latest());
}

TEST(FeedbackJoin, StaggeredStartsJoinPerNode) {
  FeedbackJoin j(kSkew);
  const MonoTime t = kT0;
  // Each node started on a different SYNC: its sample_seq differs from the others'.
  for (std::size_t n = 0; n < kNodes; ++n) {
    feed(j, n, static_cast<std::uint16_t>(100 + 37 * n), t, t, static_cast<std::int32_t>(n * 1000));
  }
  const auto f = j.latest();
  ASSERT_TRUE(f);
  for (std::size_t n = 0; n < kNodes; ++n) {
    EXPECT_DOUBLE_EQ(f->position[n], static_cast<double>(n) * 1e-3);
    EXPECT_EQ(j.node(n)->sample_seq, 100 + 37 * n);
  }
}

TEST(FeedbackJoin, SkewedSnapshotIsStale) {
  FeedbackJoin j(kSkew);
  const MonoTime t = kT0 + milliseconds(100);
  for (std::size_t n = 0; n < kNodes; ++n) feed(j, n, 1, t, t);
  ASSERT_FALSE(j.latest()->skewed);
  feed(j, 4, 2, t - kSkew, t);  // Exactly T_bus + W apart: not skewed.
  ASSERT_TRUE(j.latest());
  EXPECT_FALSE(j.latest()->skewed);
  feed(j, 4, 3, t - kSkew - microseconds(1), t);
  ASSERT_TRUE(j.latest());
  EXPECT_TRUE(j.latest()->skewed);
}

TEST(FeedbackJoin, BootUpResetsNodeJoin) {
  FeedbackJoin j(kSkew);
  const MonoTime t = kT0;
  for (std::size_t n = 0; n < kNodes; ++n) feed(j, n, 50, t, t);
  j.on_tpdo(2, od::Tpdo1{0x0237, 1, 51}, t);  // A partial of the old boot.
  ASSERT_TRUE(j.latest());
  j.on_boot(2);
  EXPECT_FALSE(j.node(2));
  EXPECT_FALSE(j.latest());
  // The partial does not complete with the new boot's TPDOs; seqs start over after the boot.
  EXPECT_FALSE(j.on_tpdo(2, od::Tpdo2{0, 51, 0}, t));
  EXPECT_FALSE(j.on_tpdo(2, od::Tpdo3{wire_us(t), 51, 0}, t)) << "joined across a boot-up";
  feed(j, 2, 1, t, t);
  ASSERT_TRUE(j.node(2));
  EXPECT_EQ(j.node(2)->sample_seq, 1);
  EXPECT_TRUE(j.latest());
}

// A sample that lost its TPDO1 must not wait for the 16-bit sample_seq to come round again.
// After the wrap, a new TPDO1 of the same seq would complete it with the old TPDO2 and TPDO3.
TEST(FeedbackJoin, PartialDoesNotSurviveTheSeqWrap) {
  FeedbackJoin j(kSkew);
  MonoTime t = kT0;
  j.on_tpdo(0, od::Tpdo2{111, 1, 0}, t);  // Seq 1: its TPDO1 is lost.
  j.on_tpdo(0, od::Tpdo3{wire_us(t), 1, 0x0AAA}, t);
  for (std::uint32_t k = 2; k <= 0x10000; ++k) {
    t = t + kTBus;
    feed(j, 0, static_cast<std::uint16_t>(k), t, t);
  }
  t = t + kTBus;
  // Seq 1 again, a whole wrap later: its TPDO1 arrives first.
  EXPECT_FALSE(j.on_tpdo(0, od::Tpdo1{0x0237, 777, 1}, t))
      << "completed with a partial of the previous wrap";
  j.on_tpdo(0, od::Tpdo2{0, 1, 0}, t);
  const auto s = j.on_tpdo(0, od::Tpdo3{wire_us(t), 1, 0}, t);
  ASSERT_TRUE(s);
  EXPECT_EQ(s->velocity_urad_s, 0);
  EXPECT_EQ(s->applied_tag, 0);
  EXPECT_EQ(s->sampled_at, t);
}

TEST(FeedbackJoin, ReorderedTpdosJoin) {
  FeedbackJoin j(kSkew);
  const MonoTime t = kT0;
  // Node 0: seq 8 and 9 interleaved and reversed.
  EXPECT_FALSE(j.on_tpdo(0, od::Tpdo3{wire_us(t + milliseconds(10)), 9, 4}, t));
  EXPECT_FALSE(j.on_tpdo(0, od::Tpdo2{-20, 8, 3}, t));
  EXPECT_FALSE(j.on_tpdo(0, od::Tpdo1{0x0237, 900, 9}, t));
  EXPECT_FALSE(j.on_tpdo(0, od::Tpdo3{wire_us(t), 8, 4}, t));
  const auto s8 = j.on_tpdo(0, od::Tpdo1{0x0237, 800, 8}, t);
  ASSERT_TRUE(s8);
  EXPECT_EQ(s8->position_urad, 800);
  EXPECT_EQ(s8->velocity_urad_s, -20);
  EXPECT_EQ(s8->applied_seq, 3);
  const auto s9 = j.on_tpdo(0, od::Tpdo2{-10, 9, 5}, t + milliseconds(10));
  ASSERT_TRUE(s9);
  EXPECT_EQ(s9->position_urad, 900);
  EXPECT_EQ(s9->velocity_urad_s, -10);
  EXPECT_EQ(s9->applied_tag, 4);
  EXPECT_EQ(s9->sampled_at, t + milliseconds(10));
  EXPECT_EQ(j.node(0)->sample_seq, 9);
}

TEST(FeedbackJoin, SampleTimeUnwrapsAcrossWrap) {
  // A host time just past a 2^32 us boundary; the sample was taken just before it.
  const std::int64_t wrap_us = std::int64_t{1} << 33;  // 2 x 2^32 us
  const MonoTime rx{(wrap_us + 300) * 1000};
  const MonoTime sampled{(wrap_us - 700) * 1000};
  EXPECT_EQ(canopen_master::unwrap_us(static_cast<std::uint32_t>(wrap_us - 700), rx), sampled);
  EXPECT_GT(wire_us(sampled), wire_us(rx)) << "INCONCLUSIVE: the stamps did not wrap";
  FeedbackJoin j(kSkew);
  for (std::size_t n = 0; n < kNodes; ++n) feed(j, n, 1, sampled, rx);
  ASSERT_TRUE(j.latest());
  EXPECT_EQ(j.latest()->sampled_at, sampled);
  // And a stamp slightly ahead of the reference is not taken as 71 minutes old.
  EXPECT_EQ(canopen_master::unwrap_us(wire_us(rx + microseconds(5)), rx), rx + microseconds(5));
}

TEST(FeedbackJoin, MidBurstAfterLateSyncIsNotSkewed) {
  FeedbackJoin j(kSkew);
  const MonoTime t0 = kT0 + milliseconds(500);
  for (std::size_t n = 0; n < kNodes; ++n) {
    feed(j, n, 1, t0, t0, static_cast<std::int32_t>(100 + n));
  }
  // The next SYNC comes one worker tick late plus jitter (13 ms), and only nodes 1-3 have
  // answered it when the snapshot is read.
  const MonoTime t1 = t0 + milliseconds(13);
  for (std::size_t n = 0; n < 3; ++n) {
    feed(j, n, 2, t1, t1, static_cast<std::int32_t>(200 + n));
  }
  const auto f = j.latest();
  ASSERT_TRUE(f);
  EXPECT_FALSE(f->skewed) << "a healthy burst read mid-way is not skew";
  EXPECT_EQ(f->sampled_at, t0);
  for (std::size_t n = 0; n < kNodes; ++n) {
    // Every node from the previous SYNC's set, the early ones included.
    EXPECT_EQ(f->node_sampled_at[n], t0) << n;
    EXPECT_DOUBLE_EQ(f->position[n], static_cast<double>(100 + n) * 1e-6) << n;
  }
  // The burst completes: the snapshot moves to the new SYNC as one set.
  for (std::size_t n = 3; n < kNodes; ++n) {
    feed(j, n, 2, t1, t1, static_cast<std::int32_t>(200 + n));
  }
  ASSERT_TRUE(j.latest());
  EXPECT_FALSE(j.latest()->skewed);
  EXPECT_EQ(j.latest()->sampled_at, t1);
  EXPECT_DOUBLE_EQ(j.latest()->position[0], 200e-6);
}

TEST(FeedbackJoin, LaggingNodeIsStillSkewedOrStale) {
  const MonoTime t0 = kT0 + milliseconds(500);
  // (a) Node 6 lags three SYNCs: the aligned set is the old one, so its age shows the lag.
  {
    FeedbackJoin j(kSkew);
    for (std::uint16_t k = 0; k < 4; ++k) {
      const MonoTime t = t0 + milliseconds(10 * k);
      for (std::size_t n = 0; n < kNodes; ++n) {
        if (n != 5 || k == 0) feed(j, n, static_cast<std::uint16_t>(k + 1), t, t);
      }
    }
    ASSERT_TRUE(j.latest());
    EXPECT_EQ(j.latest()->sampled_at, t0) << "the snapshot is as old as its oldest node";
  }
  // (b) Node 6 lags further than the others' history reaches: the set cannot be aligned.
  {
    FeedbackJoin j(kSkew);
    for (std::uint16_t k = 0; k < 8; ++k) {
      const MonoTime t = t0 + milliseconds(10 * k);
      for (std::size_t n = 0; n < kNodes; ++n) {
        if (n != 5 || k == 0) feed(j, n, static_cast<std::uint16_t>(k + 1), t, t);
      }
    }
    ASSERT_TRUE(j.latest());
    EXPECT_TRUE(j.latest()->skewed);
    EXPECT_EQ(j.latest()->sampled_at, t0);
  }
}

TEST(FeedbackJoin, OldestSourceTimeIsSnapshotTime) {
  FeedbackJoin j(kSkew);
  const MonoTime rx = kT0 + milliseconds(500);
  for (std::size_t n = 0; n < kNodes; ++n) {
    feed(j, n, 1, rx - milliseconds(static_cast<std::int64_t>(n == 3 ? 9 : 2)), rx);
  }
  const auto f = j.latest();
  ASSERT_TRUE(f);
  EXPECT_EQ(f->sampled_at, rx - milliseconds(9)) << "the oldest source time, never rx";
  EXPECT_EQ(f->node_sampled_at[3], rx - milliseconds(9));
  EXPECT_EQ(f->node_sampled_at[0], rx - milliseconds(2));
  EXPECT_FALSE(f->skewed);
}

// An armed node that reboots on its own loses power while it may still be moving.
// Its stop is not proven, so it must not read as never enabled, and deactivate must not succeed.
TEST(Session, RebootWhileMovingLeavesTheStopUnconfirmed) {
  BusLoop l;
  bring_up_and_arm(l);
  Ramp r = ramp_from_here(l, kA, 1.0);
  stream(l, r, milliseconds(300));
  ASSERT_GT(l.drives[0]->joint().velocity_nrad_s, 500'000'000)
      << "INCONCLUSIVE: node 1 is not moving";
  for (const cc::Frame& f :
       l.to_drive(0, cc::encode_nmt({cc::NmtCommand::kResetNode, node_id(0)}))) {
    l.deliver_from_drive(f);
  }
  l.step();
  ASSERT_TRUE(l.session.inhibited()) << "INCONCLUSIVE: the reboot did not latch";
  ASSERT_GT(l.drives[0]->joint().velocity_nrad_s, 500'000'000)
      << "INCONCLUSIVE: node 1 stopped at once";
  EXPECT_EQ(l.session.feedback().stop[0], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
  l.run(milliseconds(300));
  EXPECT_EQ(l.deactivate(), OpState::kFailed);
  EXPECT_NE(l.session.feedback().stop[0], StopStatus::kNotEnabled);
}

// A rearm confirms the stop of its disable stage and then enables the nodes again.
// That confirmed stop belongs to the earlier enable, so a reboot while moving after the rearm
// must still leave the stop unconfirmed, and deactivate must not succeed.
TEST(Session, RebootAfterRearmDoesNotKeepTheDisableStop) {
  BusLoop l;
  bring_up_and_arm(l, kA);
  ASSERT_EQ(l.arm(kB, milliseconds(800)), OpState::kSucceeded) << "INCONCLUSIVE: rearm failed";
  Ramp r = ramp_from_here(l, kB, 1.0);
  stream(l, r, milliseconds(300));
  ASSERT_GT(l.drives[0]->joint().velocity_nrad_s, 500'000'000)
      << "INCONCLUSIVE: node 1 is not moving";
  for (const cc::Frame& f :
       l.to_drive(0, cc::encode_nmt({cc::NmtCommand::kResetNode, node_id(0)}))) {
    l.deliver_from_drive(f);
  }
  l.step();
  ASSERT_TRUE(l.session.inhibited()) << "INCONCLUSIVE: the reboot did not latch";
  EXPECT_EQ(l.session.feedback().stop[0], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
  l.run(milliseconds(300));
  EXPECT_EQ(l.deactivate(), OpState::kFailed);
}

// The enable of an earlier arm does not carry over: after deactivate and a new activate, a latch
// before the next arm finds nodes that were never enabled in it.
TEST(Session, AnEarlierArmIsForgottenOnActivate) {
  BusLoop l;
  bring_up_and_arm(l);
  ASSERT_EQ(l.deactivate(), OpState::kSucceeded) << "INCONCLUSIVE: deactivate failed";
  ASSERT_EQ(l.activate(), OpState::kSucceeded) << "INCONCLUSIVE: activate failed";
  l.session.inhibit(l.now);
  l.step();
  for (std::size_t i = 0; i < kNodes; ++i) {
    EXPECT_EQ(l.session.feedback().stop[i], StopStatus::kNotEnabled) << i;
  }
  EXPECT_FALSE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
}

// Starts an arm and steps until node 1 has been sent Enable Operation.
// Returns the arm's op id.
std::uint64_t arm_until_enable_sent(BusLoop& l) {
  const hal_contract::OpTicket t = l.ticket(hal_contract::kArmTimeout);
  l.session.arm(t, {kA, l.now + milliseconds(800), t.op_id});
  const bool sent = l.run_until(
      [&] {
        return std::any_of(l.wire.begin(), l.wire.end(),
                           [](const WireFrame& w) { return is_controlword(w, 0x0F, 0); });
      },
      milliseconds(800));
  EXPECT_TRUE(sent) << "INCONCLUSIVE: no enable was sent to node 1";
  return t.op_id;
}

// The node lost power after Enable Operation reached it, so it may have been moving.
// Its stop is not proven, so it must not read as never enabled, and deactivate must not succeed.
void expect_reboot_leaves_the_stop_unconfirmed(BusLoop& l, std::uint64_t arm) {
  l.step();
  ASSERT_TRUE(l.session.inhibited()) << "INCONCLUSIVE: the reboot did not latch";
  EXPECT_EQ(l.session.op_state(arm), OpState::kFailed);
  l.run(milliseconds(300));
  EXPECT_EQ(l.session.feedback().stop[0], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
  EXPECT_EQ(l.deactivate(), OpState::kFailed);
  EXPECT_NE(l.session.feedback().stop[0], StopStatus::kNotEnabled);
}

// A reboot during the arm, after the enable was sent, cancels the arm and fences the node.
// The poll then finds it disabled, which after its own reboot is no evidence of a stop.
TEST(Session, RebootDuringArmAfterEnableLeavesTheStopUnconfirmed) {
  BusLoop l;
  bring_up(l);
  const std::uint64_t arm = arm_until_enable_sent(l);
  ASSERT_EQ(l.session.op_state(arm), OpState::kPending) << "INCONCLUSIVE: the arm already ended";
  ASSERT_EQ(l.drives[0]->cia402().state(), Cia402State::kOperationEnabled)
      << "INCONCLUSIVE: node 1 was not enabled";
  for (const cc::Frame& f :
       l.to_drive(0, cc::encode_nmt({cc::NmtCommand::kResetNode, node_id(0)}))) {
    l.deliver_from_drive(f);
  }
  expect_reboot_leaves_the_stop_unconfirmed(l, arm);
}

// The same reboot with its boot-up frame lost: the session only sees the node's heartbeat in
// Pre-operational.
TEST(Session, RebootDuringArmWithItsBootUpLostLeavesTheStopUnconfirmed) {
  BusLoop l;
  bring_up(l);
  const std::uint64_t arm = arm_until_enable_sent(l);
  ASSERT_EQ(l.session.op_state(arm), OpState::kPending) << "INCONCLUSIVE: the arm already ended";
  ASSERT_EQ(l.drives[0]->cia402().state(), Cia402State::kOperationEnabled)
      << "INCONCLUSIVE: node 1 was not enabled";
  l.to_drive(0, cc::encode_nmt({cc::NmtCommand::kResetNode, node_id(0)}));  // Boot-up dropped.
  ASSERT_TRUE(l.run_until([&] { return l.session.inhibited(); }, milliseconds(300)))
      << "INCONCLUSIVE: the lost reboot was never noticed";
  expect_reboot_leaves_the_stop_unconfirmed(l, arm);
}

// The fence of a cancelled arm is lost: node 1 stays Operational, so a held 0x0F can still enable
// it.
// Switched On at rest is then no proof that nothing is left to stop, so the stop ends unconfirmed
// and deactivate does not succeed after the held enable arrives.
TEST(Session, LostFenceLeavesTheStopUnconfirmed) {
  BusLoop l;
  bring_up(l);
  l.filter = [&](const WireFrame& w) {
    if (is_nmt(w, cc::NmtCommand::kEnterPreOperational, 0)) return Fate::kDrop;
    return is_controlword(w, 0x0F, 0) ? Fate::kHold : Fate::kDeliver;
  };
  EXPECT_EQ(l.arm(kA, milliseconds(800)), OpState::kFailed);
  ASSERT_EQ(l.held.size(), 1U) << "INCONCLUSIVE: the enable was not captured";
  ASSERT_EQ(l.drives[0]->nmt().state(), cc::NmtState::kOperational)
      << "INCONCLUSIVE: the fence was not lost";
  ASSERT_TRUE(l.run_until([&] { return l.session.feedback().stop[0] != StopStatus::kStopping; },
                          milliseconds(300)))
      << "INCONCLUSIVE: the stop of node 1 never ended";
  EXPECT_EQ(l.session.feedback().stop[0], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
  l.filter = nullptr;
  l.deliver_from_master(l.held.front().frame);
  l.step();
  ASSERT_EQ(l.drives[0]->cia402().state(), Cia402State::kOperationEnabled)
      << "INCONCLUSIVE: the held enable did not take effect";
  EXPECT_EQ(l.deactivate(), OpState::kFailed);
}

bool is_heartbeat(const WireFrame& w, std::size_t node) {
  return !w.from_master && node_of(w.frame, 0x700) == node;
}

bool is_statusword_answer(const WireFrame& w, std::size_t node) {
  const std::optional<SdoAt> s = sdo_response(w);
  return s && s->node == node && s->sdo.type == cc::SdoType::kUploadResponse &&
         s->sdo.address.index == 0x6041;
}

// The master still holds node 1's Pre-operational heartbeat from before activate: every later
// Operational one is lost, and so is the fence.
// Node 1 was sent the enable, so no heartbeat makes Switched On at rest a proof of never enabled.
// The stop ends unconfirmed and deactivate does not succeed after the held enable arrives.
TEST(Session, StaleHeartbeatWithALostFenceEndsUnconfirmed) {
  canopen_master::MasterConfig mc = canopen_master::testing::default_master_config();
  mc.heartbeat_timeout = milliseconds(5000);  // The lost heartbeats do not end the session.
  BusLoop l(mc);
  l.power_on();
  l.run(milliseconds(150));
  ASSERT_EQ(l.configure(), OpState::kSucceeded);
  ASSERT_TRUE(
      l.run_until([&] { return l.master.nmt_state(node_id(0)) == cc::NmtState::kPreOperational; },
                  milliseconds(150)))
      << "INCONCLUSIVE: no Pre-operational heartbeat before activate";
  bool arming = false;
  l.filter = [&](const WireFrame& w) {
    if (is_heartbeat(w, 0)) return Fate::kDrop;
    if (arming && is_nmt(w, cc::NmtCommand::kEnterPreOperational, 0)) return Fate::kDrop;
    return is_controlword(w, 0x0F, 0) ? Fate::kHold : Fate::kDeliver;
  };
  ASSERT_EQ(l.activate(), OpState::kSucceeded);
  arming = true;
  EXPECT_EQ(l.arm(kA, milliseconds(800)), OpState::kFailed);
  ASSERT_EQ(l.held.size(), 1U) << "INCONCLUSIVE: the enable was not captured";
  ASSERT_EQ(l.drives[0]->nmt().state(), cc::NmtState::kOperational)
      << "INCONCLUSIVE: the fence was not lost";
  ASSERT_EQ(l.master.nmt_state(node_id(0)), cc::NmtState::kPreOperational)
      << "INCONCLUSIVE: the master's heartbeat state is not stale";
  ASSERT_TRUE(l.run_until([&] { return l.session.feedback().stop[0] != StopStatus::kStopping; },
                          milliseconds(300)))
      << "INCONCLUSIVE: the stop of node 1 never ended";
  EXPECT_EQ(l.session.feedback().stop[0], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
  l.filter = nullptr;
  l.deliver_from_master(l.held.front().frame);
  l.step();
  ASSERT_EQ(l.drives[0]->cia402().state(), Cia402State::kOperationEnabled)
      << "INCONCLUSIVE: the held enable did not take effect";
  EXPECT_EQ(l.deactivate(), OpState::kFailed);
}

// Node 1's first poll reads Switched On, but that answer is held while the delayed 0x0F enables
// the node and the fence then takes effect.
// The stale answer arrives after the heartbeat that shows the fence.
// Node 1 was sent the enable, so Switched On proves nothing and the stop ends unconfirmed.
TEST(Session, StaleSwitchedOnAnswerAfterTheFenceEndsUnconfirmed) {
  canopen_master::MasterConfig mc = canopen_master::testing::default_master_config();
  mc.sdo_timeout = milliseconds(1000);  // The held answer is still awaited when it arrives.
  BusLoop l(mc);
  bring_up(l);
  bool held_answer = false;
  l.filter = [&](const WireFrame& w) {
    if (is_controlword(w, 0x0F, 0) || is_nmt(w, cc::NmtCommand::kEnterPreOperational, 0)) {
      return Fate::kHold;
    }
    if (!held_answer && is_statusword_answer(w, 0)) {
      held_answer = true;
      return Fate::kHold;
    }
    return Fate::kDeliver;
  };
  EXPECT_EQ(l.arm(kA, milliseconds(800)), OpState::kFailed);
  ASSERT_TRUE(l.run_until([&] { return held_answer; }, milliseconds(50)))
      << "INCONCLUSIVE: no statusword answer of node 1 was held";
  ASSERT_EQ(l.held.size(), 3U) << "INCONCLUSIVE: the enable, fence and answer were not all held";
  l.filter = nullptr;
  l.deliver_from_master(l.held[0].frame);  // The delayed 0x0F, before the fence.
  ASSERT_EQ(l.drives[0]->cia402().state(), Cia402State::kOperationEnabled)
      << "INCONCLUSIVE: the held enable did not take effect";
  l.deliver_from_master(l.held[1].frame);  // The fence.
  ASSERT_TRUE(
      l.run_until([&] { return l.master.nmt_state(node_id(0)) == cc::NmtState::kPreOperational; },
                  milliseconds(150)))
      << "INCONCLUSIVE: no heartbeat showed the fence";
  ASSERT_EQ(l.session.feedback().stop[0], StopStatus::kStopping)
      << "INCONCLUSIVE: the stop ended before the held answer";
  l.deliver_from_drive(l.held[2].frame);  // Switched On, read before the fence.
  l.run(milliseconds(300));
  EXPECT_EQ(l.session.feedback().stop[0], StopStatus::kUnconfirmed);
  EXPECT_TRUE(l.session.feedback().faults.has(Fault::kStopUnconfirmed));
}

// Node 1 is confirmed by the first arm and then disabled before the others confirm, so the arm
// succeeds while node 1's latest sample shows Switched On.
// A rearm started before node 1's next sample must still confirm node 1's stop before it forgets
// that enable: Switched On after an enable proves nothing about the node's motion.
// Without that, an inhibit at the commit reports node 1 as never enabled, and deactivate succeeds
// with no stop confirmation for it.
TEST(Session, RearmConfirmsTheStopOfANodeEnabledByTheEarlierArm) {
  BusLoop l;
  bring_up(l);
  bool drop_others = true;
  l.filter = [&](const WireFrame& w) {
    bool other_tpdo = false;
    for (const std::uint16_t base : std::array<std::uint16_t, 3>{0x180, 0x280, 0x380}) {
      const std::optional<std::size_t> n = node_of(w.frame, base);
      other_tpdo = other_tpdo || (!w.from_master && n && *n != 0);
    }
    return drop_others && other_tpdo ? Fate::kDrop : Fate::kDeliver;
  };
  const hal_contract::OpTicket t = l.ticket(hal_contract::kArmTimeout);
  l.session.arm(t, {kA, l.now + milliseconds(800), t.op_id});
  ASSERT_TRUE(
      l.run_until([&] { return l.session.node(0).armed_tag.has_value(); }, milliseconds(500)))
      << "INCONCLUSIVE: node 1 never reported the armed tag";
  drop_others = false;
  l.deliver_from_master(cc::pack_rpdo3(node_id(0), od::Rpdo3{0x07}));  // Disable Operation.
  l.to_next_sync();
  ASSERT_EQ(l.session.op_state(t.op_id), OpState::kSucceeded) << "INCONCLUSIVE: the arm failed";
  ASSERT_FALSE(l.session.inhibited()) << "INCONCLUSIVE: inhibited before the rearm";
  ASSERT_EQ(l.drives[0]->cia402().state(), Cia402State::kSwitchedOn)
      << "INCONCLUSIVE: node 1 was not disabled";
  const std::uint64_t mark = l.wire.back().order;
  const hal_contract::OpTicket t2 = l.ticket(hal_contract::kArmTimeout);
  l.session.arm(t2, {kB, l.now + milliseconds(800), t2.op_id});
  ASSERT_TRUE(l.run_until(
      [&] {
        return std::any_of(l.wire.begin(), l.wire.end(), [&](const WireFrame& w) {
          const std::optional<SdoAt> s = sdo_request(w);
          return w.order > mark && s && is_download(*s, 0x2010);
        });
      },
      milliseconds(300)))
      << "INCONCLUSIVE: the rearm never reached its commit";
  // The commit starts only once every disable stop is confirmed, and node 1's confirmation reads
  // its drive flags (C18).
  std::uint64_t commit_at = 0;
  bool flags_read0 = false;
  for (const WireFrame& w : l.wire) {
    const std::optional<SdoAt> s = sdo_request(w);
    if (w.order <= mark || !s || commit_at != 0) continue;
    if (is_download(*s, 0x2010)) commit_at = w.order;
    flags_read0 = flags_read0 || (s->node == 0 && s->sdo.type == cc::SdoType::kUploadRequest &&
                                  s->sdo.address.index == 0x2030 && s->sdo.address.sub == 5);
  }
  EXPECT_TRUE(flags_read0) << "the rearm committed without confirming the stop of node 1";
  l.session.inhibit(l.now);
  l.step();
  if (l.deactivate() == OpState::kSucceeded) {
    EXPECT_TRUE(flags_read0) << "deactivate succeeded without a stop confirmation for node 1";
  }
}

}  // namespace

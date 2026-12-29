// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "manager_ipc/codec.hpp"

namespace mi = manager_ipc;
namespace rc = runtime_core;

namespace {

const mi::AuthorityId kId{rc::ManagerInstance{0x1122334455667788}, rc::SessionId{2},
                          rc::Generation{3}};

mi::Header header(std::uint64_t seq) {
  return mi::Header{mi::Kind::kHello, 0xA1, 0xB2, seq, 0, 0xC3};
}

mi::Trajectory trajectory() {
  mi::Trajectory t;
  t.id = kId;
  t.trajectory_id = 41;
  t.request_seq = 42;
  t.origin = 7;
  t.count = 512;
  t.accept_by_ns = -5;
  t.end_limit_ns = 1'000'000'000;
  t.period_ns = 10'000'000;
  for (std::size_t i = 0; i < mi::kMaxPoints; ++i) {
    for (std::size_t j = 0; j < mi::kJoints; ++j) {
      t.points[i][j] = static_cast<double>(i) * 0.001 - static_cast<double>(j);
    }
  }
  return t;
}

mi::Status status() {
  mi::Status s;
  s.controller_ns = -1;
  s.adopted = kId;
  s.forwarded_request_id = 2;
  s.manager_request_id = 3;
  s.progress_seq = 4;
  s.trajectory_id = 5;
  s.measured = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  s.output = {-0.1, -0.2, -0.3, -0.4, -0.5, -0.6};
  s.hal_armed_request_id = 6;
  s.hal_applied_seq = 7;
  s.hal_sampled_ns = 8;
  s.rejected = 9;
  s.last_reject_msg_seq = 10;
  s.torn_writes = 11;
  s.status_overwrites = 12;
  s.refused_connections = 13;
  s.link_drops = 14;
  s.trace_drops = 15;
  s.hal_eval_gaps = 20;
  s.hal_sends_after_foreign = 21;
  s.hal_refusals_foreign = 22;
  s.hal_evals_unattributed = 23;
  s.point_index = 16;
  s.hal_faults = 0x80000001;
  s.origin = 17;
  s.last_reject = 18;
  s.output_state = mi::OutputState::kEndLimitExceeded;
  s.hal_verdict = 19;
  s.hal_arm_state = 2;
  s.goal_reached = true;
  s.hal_stop = {0, 1, 2, 3, 4, 0};
  s.hal_eval_ok = true;
  return s;
}

std::vector<mi::ManagerMessage> every_manager_kind() {
  return {mi::Hello{}, mi::Arm{kId, 123456789, 99}, mi::Permit{kId, -42}, mi::Revoke{},
          trajectory()};
}

void put_u32(std::vector<std::uint8_t>& b, std::size_t at, std::uint32_t v) {
  for (std::size_t i = 0; i < 4; ++i) b[at + i] = static_cast<std::uint8_t>(v >> (8 * i));
}

void put_u16(std::vector<std::uint8_t>& b, std::size_t at, std::uint16_t v) {
  b[at] = static_cast<std::uint8_t>(v);
  b[at + 1] = static_cast<std::uint8_t>(v >> 8);
}

}  // namespace

TEST(Codec, RoundTripsEveryKind) {
  std::uint64_t seq = 0;
  for (const auto& message : every_manager_kind()) {
    const auto bytes = mi::encode(header(seq), message);
    const auto decoded = mi::decode(bytes);
    ASSERT_TRUE(decoded.ok()) << mi::to_string(decoded.error) << " index " << message.index();
    EXPECT_EQ(decoded.message, message);
    EXPECT_EQ(decoded.header.manager, 0xA1u);
    EXPECT_EQ(decoded.header.link_session, 0xB2u);
    EXPECT_EQ(decoded.header.msg_seq, seq);
    EXPECT_EQ(decoded.header.sent_ns, 0xC3u);
    EXPECT_EQ(decoded.header.payload_len + mi::kHeaderSize, bytes.size());
    EXPECT_EQ(static_cast<std::size_t>(decoded.header.kind) - 1, message.index());
    ++seq;
  }
  const auto bytes = mi::encode(header(1), status());
  ASSERT_EQ(bytes.size(), mi::kHeaderSize + mi::kStatusPayload);
  const auto decoded = mi::decode_status(bytes);
  ASSERT_TRUE(decoded.ok()) << mi::to_string(decoded.error);
  EXPECT_EQ(decoded.status, status());
  EXPECT_EQ(decoded.header.kind, mi::Kind::kStatus);
}

// The codec carries bit patterns: a NaN or a negative zero reaches admission unchanged.
TEST(Codec, RoundTripsNonFiniteBitPatterns) {
  auto t = trajectory();
  t.points[3][2] = std::numeric_limits<double>::quiet_NaN();
  t.points[4][0] = -0.0;
  t.points[5][5] = -std::numeric_limits<double>::infinity();
  const auto decoded = mi::decode(mi::encode(header(1), t));
  ASSERT_TRUE(decoded.ok());
  const auto& out = std::get<mi::Trajectory>(decoded.message);
  for (std::size_t i = 0; i < mi::kMaxPoints; ++i) {
    for (std::size_t j = 0; j < mi::kJoints; ++j) {
      ASSERT_EQ(std::bit_cast<std::uint64_t>(out.points[i][j]),
                std::bit_cast<std::uint64_t>(t.points[i][j]));
    }
  }
}

// Hand-written bytes of one Permit, independent of the encoder.
TEST(Codec, GoldenHeaderBytes) {
  const mi::Header h{
      mi::Kind::kHello,  0x0102030405060708, 0x1112131415161718, 0x2122232425262728, 0,
      0x3132333435363738};
  const mi::Permit p{
      mi::AuthorityId{rc::ManagerInstance{0x4142434445464748}, rc::SessionId{0x5152535455565758},
                      rc::Generation{0x6162636465666768}},
      -2};
  const std::vector<std::uint8_t> golden = {
      0x52, 0x4D, 0x49, 0x50,                          // magic 0x50494D52
      0x02, 0x00,                                      // version 2
      0x03, 0x00,                                      // kind kPermit
      0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01,  // manager
      0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11,  // link_session
      0x28, 0x27, 0x26, 0x25, 0x24, 0x23, 0x22, 0x21,  // msg_seq
      0x20, 0x00, 0x00, 0x00,                          // payload_len 32
      0x00, 0x00, 0x00, 0x00,                          // reserved
      0x38, 0x37, 0x36, 0x35, 0x34, 0x33, 0x32, 0x31,  // sent_ns
      0x48, 0x47, 0x46, 0x45, 0x44, 0x43, 0x42, 0x41,  // id.manager
      0x58, 0x57, 0x56, 0x55, 0x54, 0x53, 0x52, 0x51,  // id.session
      0x68, 0x67, 0x66, 0x65, 0x64, 0x63, 0x62, 0x61,  // id.generation
      0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,  // expires_ns -2
  };
  EXPECT_EQ(mi::encode(h, p), golden);
  const auto decoded = mi::decode(golden);
  ASSERT_TRUE(decoded.ok()) << mi::to_string(decoded.error);
  EXPECT_EQ(decoded.header.kind, mi::Kind::kPermit);
  EXPECT_EQ(decoded.header.manager, h.manager);
  EXPECT_EQ(decoded.header.link_session, h.link_session);
  EXPECT_EQ(decoded.header.msg_seq, h.msg_seq);
  EXPECT_EQ(decoded.header.sent_ns, h.sent_ns);
  EXPECT_EQ(std::get<mi::Permit>(decoded.message), p);
}

TEST(Codec, WrongSizeRefused) {
  for (const auto& message : every_manager_kind()) {
    const auto bytes = mi::encode(header(1), message);
    auto longer = bytes;
    longer.push_back(0);
    EXPECT_EQ(mi::decode(longer).error, mi::DecodeError::kSize) << message.index();
    if (bytes.size() > mi::kHeaderSize) {
      const std::vector<std::uint8_t> shorter(bytes.begin(), bytes.end() - 1);
      EXPECT_EQ(mi::decode(shorter).error, mi::DecodeError::kSize) << message.index();
    }
  }
  // Hello and Revoke are a bare header: one byte less is a partial header.
  const auto hello = mi::encode(header(0), mi::Hello{});
  EXPECT_EQ(mi::decode(std::span(hello).first(mi::kHeaderSize - 1)).error, mi::DecodeError::kSize);
  EXPECT_EQ(mi::decode(std::span<const std::uint8_t>{}).error, mi::DecodeError::kSize);
  auto s = mi::encode(header(1), status());
  s.push_back(0);
  EXPECT_EQ(mi::decode_status(s).error, mi::DecodeError::kSize);
  s.pop_back();
  s.pop_back();
  EXPECT_EQ(mi::decode_status(s).error, mi::DecodeError::kSize);
}

TEST(Codec, PayloadLenMismatchRefused) {
  for (const auto& message : every_manager_kind()) {
    auto bytes = mi::encode(header(1), message);
    const auto len = static_cast<std::uint32_t>(bytes.size() - mi::kHeaderSize);
    put_u32(bytes, 32, len + 1);
    EXPECT_EQ(mi::decode(bytes).error, mi::DecodeError::kPayloadLen) << message.index();
  }
}

TEST(Codec, WrongMagicVersionKindReservedRefused) {
  const auto good = mi::encode(header(1), mi::Permit{kId, 5});
  ASSERT_TRUE(mi::decode(good).ok());

  auto b = good;
  b[0] ^= 0x01;
  EXPECT_EQ(mi::decode(b).error, mi::DecodeError::kMagic);

  b = good;
  put_u16(b, 4, 3);
  EXPECT_EQ(mi::decode(b).error, mi::DecodeError::kVersion);
  put_u16(b, 4, 1);
  EXPECT_EQ(mi::decode(b).error, mi::DecodeError::kVersion);
  put_u16(b, 4, 0);
  EXPECT_EQ(mi::decode(b).error, mi::DecodeError::kVersion);

  for (std::uint16_t kind : {std::uint16_t{0}, std::uint16_t{7}, std::uint16_t{0xFFFF}}) {
    b = good;
    put_u16(b, 6, kind);
    EXPECT_EQ(mi::decode(b).error, mi::DecodeError::kKind) << kind;
  }

  b = good;
  b[39] = 0x80;
  EXPECT_EQ(mi::decode(b).error, mi::DecodeError::kReserved);

  // A Status is not a manager message, and a manager message is not a Status.
  const auto s = mi::encode(header(1), status());
  EXPECT_EQ(mi::decode(s).error, mi::DecodeError::kKind);
  EXPECT_EQ(mi::decode_status(good).error, mi::DecodeError::kKind);

  // The reserved field inside a Trajectory payload, and the trailing Status byte.
  auto t = mi::encode(header(1), trajectory());
  put_u16(t, mi::kHeaderSize + 42, 1);
  EXPECT_EQ(mi::decode(t).error, mi::DecodeError::kReserved);
  auto sr = s;
  sr.back() = 1;
  EXPECT_EQ(mi::decode_status(sr).error, mi::DecodeError::kReserved);

  // The header is still reported, so the refusal names its msg_seq.
  b = good;
  b[0] ^= 0x01;
  EXPECT_EQ(mi::decode(b).header.msg_seq, 1u);
}

TEST(Codec, CountAbove512Refused) {
  auto t = trajectory();
  t.count = 512;
  EXPECT_TRUE(mi::decode(mi::encode(header(1), t)).ok());
  t.count = 0;
  EXPECT_TRUE(mi::decode(mi::encode(header(1), t)).ok());
  for (std::uint32_t count : {513u, 0xFFFFFFFFu}) {
    t.count = count;
    EXPECT_EQ(mi::decode(mi::encode(header(1), t)).error, mi::DecodeError::kCount) << count;
  }
}

TEST(Codec, StatusEnumOutOfRangeRefused) {
  const auto good = mi::encode(header(1), status());
  ASSERT_TRUE(mi::decode_status(good).ok());
  // output_state, then hal_verdict, hal_arm_state, goal_reached, at payload offsets 284..287;
  // hal_eval_ok at 294, after the six stop bytes.
  auto b = good;
  b[mi::kHeaderSize + 284] = 6;
  EXPECT_EQ(mi::decode_status(b).error, mi::DecodeError::kValue);
  b = good;
  b[mi::kHeaderSize + 287] = 2;
  EXPECT_EQ(mi::decode_status(b).error, mi::DecodeError::kValue);
  b = good;
  b[mi::kHeaderSize + 294] = 2;
  EXPECT_EQ(mi::decode_status(b).error, mi::DecodeError::kValue);
}

// The three HAL evidence counters follow hal_eval_gaps (payload offset 240), little-endian.
TEST(Codec, StatusEvidenceCountersAtTheirOffsets) {
  const auto b = mi::encode(header(1), status());
  auto u64_at = [&](std::size_t at) {
    std::uint64_t v = 0;
    for (std::size_t i = 0; i < 8; ++i) {
      v |= static_cast<std::uint64_t>(b[mi::kHeaderSize + at + i]) << (8 * i);
    }
    return v;
  };
  EXPECT_EQ(u64_at(240), 20u) << "hal_eval_gaps";
  EXPECT_EQ(u64_at(248), 21u) << "hal_sends_after_foreign";
  EXPECT_EQ(u64_at(256), 22u) << "hal_refusals_foreign";
  EXPECT_EQ(u64_at(264), 23u) << "hal_evals_unattributed";
}

// Version 2 is the status of 296 bytes; a version-1 peer sends the 272-byte one.
// Its Hello is refused on the version, before any payload size, so the link drops with
// decode_version on the first datagram instead of a payload-length error on the first status.
TEST(Codec, PreviousVersionRefusedAtHello) {
  const auto hello = mi::encode(header(1), mi::Hello{});
  ASSERT_GE(hello.size(), 6u);
  EXPECT_EQ(hello[4] | (hello[5] << 8), 2) << "the encoder writes version 2";
  auto old_hello = hello;
  put_u16(old_hello, 4, 1);
  EXPECT_EQ(mi::decode(old_hello).error, mi::DecodeError::kVersion);
  EXPECT_STREQ(mi::to_string(mi::decode(old_hello).error), "version");
  auto old_status = mi::encode(header(2), status());
  old_status.resize(mi::kHeaderSize + 272);
  put_u16(old_status, 4, 1);
  put_u32(old_status, 32, 272);
  EXPECT_EQ(mi::decode_status(old_status).error, mi::DecodeError::kVersion);
}

TEST(Codec, PayloadSizes) {
  EXPECT_EQ(mi::payload_size(mi::Kind::kHello), 0u);
  EXPECT_EQ(mi::payload_size(mi::Kind::kArm), 40u);
  EXPECT_EQ(mi::payload_size(mi::Kind::kPermit), 32u);
  EXPECT_EQ(mi::payload_size(mi::Kind::kRevoke), 0u);
  EXPECT_EQ(mi::payload_size(mi::Kind::kTrajectory), 24648u);
  EXPECT_EQ(mi::payload_size(mi::Kind::kStatus), 296u);
  EXPECT_FALSE(mi::payload_size(static_cast<mi::Kind>(0)).has_value());
  EXPECT_EQ(mi::kMaxDatagram, 24696u);
}

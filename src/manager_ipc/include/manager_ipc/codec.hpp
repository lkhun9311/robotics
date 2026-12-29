// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "manager_ipc/messages.hpp"

namespace manager_ipc {

enum class DecodeError : std::uint8_t {
  kNone,
  kSize,        // shorter than a header, or not exactly header + the kind's payload
  kMagic,       // magic is not 0x50494D52
  kVersion,     // version is not kVersion
  kKind,        // unknown kind, or a kind this decoder does not take
  kReserved,    // a reserved field is not 0
  kCount,       // Trajectory.count above 512
  kPayloadLen,  // header payload_len differs from the kind's fixed payload size
  kValue,       // a Status enum or flag outside its range
};

const char* to_string(DecodeError error);

// The fixed payload size of `kind`, or nothing for an unknown kind.
std::optional<std::size_t> payload_size(Kind kind);

// The header fields are filled whenever the datagram holds a whole header, also on an error, so a
// refusal can name the attempt by its link_session and msg_seq.
struct DecodeResult {
  DecodeError error{DecodeError::kNone};
  Header header{};
  ManagerMessage message{};
  bool ok() const { return error == DecodeError::kNone; }
};

struct StatusDecodeResult {
  DecodeError error{DecodeError::kNone};
  Header header{};
  Status status{};
  bool ok() const { return error == DecodeError::kNone; }
};

// Writes magic, version and reserved 0, and takes kind and payload_len from the message.
// `header.kind` and `header.payload_len` are ignored.
std::vector<std::uint8_t> encode(const Header& header, const ManagerMessage& message);
std::vector<std::uint8_t> encode(const Header& header, const Status& status);

// Manager to controller kinds only: a Status datagram is kKind here.
DecodeResult decode(std::span<const std::uint8_t> datagram);

// Status only: every other kind is kKind here.
StatusDecodeResult decode_status(std::span<const std::uint8_t> datagram);

}  // namespace manager_ipc

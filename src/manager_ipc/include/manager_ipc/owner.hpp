// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <sys/types.h>

#include <atomic>
#include <cstdint>

namespace manager_ipc {

enum class AcceptResult : std::uint8_t { kOwn, kRefuseBusy, kRefuseUid };

const char* to_string(AcceptResult result);

// One owner per link (D2): the first connection from the allowed uid owns it until it closes.
// Owning and closing each advance the epoch; a refused connection changes nothing of the owner.
// on_accept and on_close are called from one thread (the I/O thread).
// epoch() may be read from any thread: it is published with release and read with acquire.
class LinkOwner {
 public:
  explicit LinkOwner(uid_t allowed_uid) : allowed_uid_(allowed_uid) {}

  // `peer_uid` is the connecting peer's SO_PEERCRED uid.
  AcceptResult on_accept(uid_t peer_uid);

  // Called before the owning socket is closed, so every record received under the old owner
  // already carries an older epoch than the one observed afterwards.
  // Does nothing when no connection owns the link.
  void on_close();

  bool owned() const { return owned_; }
  std::uint64_t epoch() const { return epoch_.load(std::memory_order_acquire); }

 private:
  uid_t allowed_uid_;
  bool owned_{false};
  std::atomic<std::uint64_t> epoch_{0};
};

}  // namespace manager_ipc

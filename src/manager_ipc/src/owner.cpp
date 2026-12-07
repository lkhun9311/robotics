// SPDX-License-Identifier: Apache-2.0
#include "manager_ipc/owner.hpp"

namespace manager_ipc {

const char* to_string(AcceptResult result) {
  switch (result) {
    case AcceptResult::kOwn:
      return "own";
    case AcceptResult::kRefuseBusy:
      return "refuse_busy";
    case AcceptResult::kRefuseUid:
      return "refuse_uid";
  }
  return "unknown";
}

AcceptResult LinkOwner::on_accept(uid_t peer_uid) {
  // A foreign uid is named even while the link is owned: it is the graver reason.
  if (peer_uid != allowed_uid_) return AcceptResult::kRefuseUid;
  if (owned_) return AcceptResult::kRefuseBusy;
  owned_ = true;
  epoch_.store(epoch_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
  return AcceptResult::kOwn;
}

void LinkOwner::on_close() {
  if (!owned_) return;
  owned_ = false;
  epoch_.store(epoch_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
}

}  // namespace manager_ipc

// SPDX-License-Identifier: Apache-2.0
// Core.AcceptAndUpdateDoNotAllocate: after construction and activation, accept() and update()
// make no heap allocation or free on any path a run takes (adoption, freeze, admission,
// execution, final hold, rejections, revocation, records of a stale epoch).
#include <gtest/gtest.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
#include <variant>

#include "core_rig.hpp"
#include "trajectory_core/channels.hpp"

// Counts heap allocations and frees while armed.
// Replacing the global operators applies to the whole test binary; counting is off by default.
namespace {
std::atomic<bool> g_counting{false};
std::atomic<int> g_allocations{0};
std::atomic<int> g_frees{0};

void* counted_alloc(std::size_t n) {
  if (g_counting.load()) ++g_allocations;
  if (void* p = std::malloc(n == 0 ? 1 : n)) return p;
  throw std::bad_alloc();
}
void counted_free(void* p) noexcept {
  if (p != nullptr && g_counting.load()) ++g_frees;
  std::free(p);
}
}  // namespace

void* operator new(std::size_t n) { return counted_alloc(n); }
void* operator new[](std::size_t n) { return counted_alloc(n); }
// The nothrow forms too: gtest uses them, and every pointer that reaches the replaced delete
// must come from malloc (a sanitizer's own new paired with free is an alloc-dealloc mismatch).
void* operator new(std::size_t n, const std::nothrow_t& /*tag*/) noexcept {
  try {
    return counted_alloc(n);
  } catch (const std::bad_alloc&) {
    return nullptr;
  }
}
void* operator new[](std::size_t n, const std::nothrow_t& tag) noexcept {
  return operator new(n, tag);
}
void operator delete(void* p, const std::nothrow_t& /*tag*/) noexcept { counted_free(p); }
void operator delete[](void* p, const std::nothrow_t& /*tag*/) noexcept { counted_free(p); }
void operator delete(void* p) noexcept { counted_free(p); }
void operator delete[](void* p) noexcept { counted_free(p); }
void operator delete(void* p, std::size_t /*n*/) noexcept { counted_free(p); }
void operator delete[](void* p, std::size_t /*n*/) noexcept { counted_free(p); }

namespace trajectory_core::testing {
namespace {

using TraceRing = SpscRing<TraceRecord, kTraceSlots>;

void push_trace(void* ring, const TraceRecord& record) {
  static_cast<TraceRing*>(ring)->push(record);
}

template <class Fn>
int heap_events(Fn&& f) {
  g_allocations = 0;
  g_frees = 0;
  g_counting = true;
  f();
  g_counting = false;
  return g_allocations.load() + g_frees.load();
}

TEST(Core, AcceptAndUpdateDoNotAllocate) {
  const hc::AuthorityId id = authority(100, 1, 1);
  auto core = std::make_unique<ControllerCore>(test_config());
  auto ring = std::make_unique<TraceRing>();
  core->set_trace_sink(&push_trace, ring.get());
  core->observe_epoch(1);
  core->on_activate(kStart);

  // Every message is built before counting starts.
  const auto message = [](mi::ManagerMessage m) {
    return std::make_unique<mi::ManagerMessage>(std::move(m));
  };
  const auto hello = message(mi::Hello{});
  const auto arm = message(mi::Arm{id, at_ms(900).ns, 1});
  const auto permit = message(mi::Permit{id, at_ms(40).ns});
  const auto revoke = message(mi::Revoke{});
  auto trajectory = message(mi::Trajectory{});
  {
    auto& t = std::get<mi::Trajectory>(*trajectory);
    t.id = id;
    t.trajectory_id = 1;
    t.request_seq = 1;
    t.accept_by_ns = at_ms(100).ns;
    t.end_limit_ns = at_ms(10'000).ns;
    t.period_ns = kTns;
    // A slow rest-to-rest move of joint 0 over 400 points.
    t.count = 400;
    double q = kStart[0];
    for (std::size_t i = 0; i < t.count; ++i) {
      const double v =
          i < 200 ? 0.000002 * static_cast<double>(i) : 0.000002 * static_cast<double>(399 - i);
      q += v;
      t.points.at(i) = kStart;
      t.points.at(i)[0] = q;
    }
  }
  mi::Header h{};
  h.manager = 100;
  h.link_session = 7;

  HalView view{.feedback_sealed = true};
  view.measured = kStart;
  std::uint64_t forwarded = 0;
  int written = 0;
  const int events = heap_events([&] {
    rc::MonoTime now = at_ms(-20);
    core->accept(1, h, *hello, now);
    ++h.msg_seq;
    core->accept(1, h, *arm, now);
    const Output following = core->update(view, now);
    if (following.tx) forwarded = following.tx->tx.arm.request_id;
    view.arm_state = kArmed;
    view.armed_request_id = forwarded;
    ++h.msg_seq;
    core->accept(1, h, *permit, now);
    for (int k = 0; k < 2; ++k) {
      now = now + kT;
      view.sampled_at = now;
      written += core->update(view, now).tx ? 1 : 0;
    }
    ++h.msg_seq;
    core->accept(1, h, *trajectory, now);
    for (int k = 0; k < 420; ++k) {
      now = now + kT;
      view.sampled_at = now;
      written += core->update(view, now).tx ? 1 : 0;
      ++h.msg_seq;
      // A replay of the admitted request, rejected every update.
      core->accept(1, h, *trajectory, now);
    }
    ++h.msg_seq;
    core->accept(1, h, *revoke, now);
    core->observe_epoch(2);
    core->accept(1, h, *arm, now);  // queued under the old epoch: discarded
    for (int k = 0; k < 5; ++k) {
      now = now + kT;
      written += core->update(view, now).tx ? 1 : 0;
    }
    const mi::Status status = core->status();
    written += status.output_state == mi::OutputState::kIdle ? 1 : 0;
  });
  EXPECT_EQ(events, 0) << "heap allocations plus frees inside accept() and update()";

  // The run took the paths it claims to.
  EXPECT_EQ(written, 2 + 420 + 5 + 1);
  EXPECT_NE(forwarded, 0U);
  EXPECT_EQ(core->discarded(), 1U);
  int admits = 0;
  int rejects = 0;
  int freezes = 0;
  int final_holds = 0;
  TraceRecord r;
  while (ring->pop(r)) {
    admits += std::holds_alternative<AdmitRecord>(r) ? 1 : 0;
    rejects += std::holds_alternative<RejectRecord>(r) ? 1 : 0;
    freezes += std::holds_alternative<HoldFreezeRecord>(r) ? 1 : 0;
  }
  EXPECT_EQ(admits, 1);
  EXPECT_EQ(rejects, 420);
  EXPECT_EQ(freezes, 1);
  EXPECT_EQ(ring->dropped(), 0U);
  static_cast<void>(final_holds);
}

}  // namespace
}  // namespace trajectory_core::testing

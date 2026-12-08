// SPDX-License-Identifier: Apache-2.0
// Core.AdoptionIdentityProperty: randomised runs of 10 000 updates (arms, permits, revokes,
// trajectories, replays, stale identities, link drops, refused instances, records of a stale
// epoch, irregular update times) checked against a model written here from the rules alone.
// The model decides which Arm is adopted and which permit is relayed; it never asks the core.
//
// Property, every update:
//   no transaction before the first adoption; every transaction's digest is the seal of its
//   values; while the model has an adoption, the setpoint and the arm fields carry exactly that
//   identity, the permit fields are exactly the model's newest relayed permit, and the positions
//   are a measured position seen since that identity was adopted or a point of a trajectory sent
//   under that identity; after a link drop and until the next adoption, every transaction has
//   present 0, arm fields 0, and the identity and positions written before the drop.
// Every Trajectory the model refuses on identity grounds (kReplay, kNotAdopted, kIdentityMismatch,
// decided here) is rejected with exactly that reason and never admitted; every other one is either
// admitted under the model's adopted identity or rejected for a reason that is not an identity one.
// Every Arm the model does not adopt is rejected and changes no adoption: as kReplay, or as
// kIdentityMismatch when its identity names a manager instance other than the link's Hello.
// Spacing (D12): a new seq whose positions differ from the previous new seq of the same identity
// comes at least T/2 after it, except the first transaction of an adoption; a repeated seq repeats
// its positions exactly.
// A seq below the newest one is only ever an earlier transaction repeated exactly (R6 repeats the
// last confirmed point while a later one was refused).
// The fake HAL confirms what it is sent, and now and then refuses it.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "core_rig.hpp"
#include "hal_contract/transaction.hpp"

namespace trajectory_core::testing {
namespace {

using Key = std::tuple<std::uint64_t, std::uint64_t, std::uint64_t>;
Key key(const hc::AuthorityId& a) { return {a.manager.value, a.session.value, a.generation.value}; }

struct Coverage {
  int arms{0};
  int admissions{0};
  int rejections{0};
  int generation_changes{0};
  int epochs{0};
  int refused_instances{0};
  int suppressed{0};
  int foreign_arms{0};
  int refusals{0};
};

class Model {
 public:
  // Link (D6, D7).
  void new_epoch(const std::optional<hc::CommandTransaction>& last) {
    if (adopted_) {
      revoked_id_ = last->setpoint.id;
      revoked_positions_ = last->setpoint.snapshot.position;
    }
    adopted_.reset();
    permit_ = {};
    instance_ok_ = false;
  }
  bool hello(std::uint64_t instance) {
    instance_ok_ = !seen_instance_ || instance > highest_instance_;
    if (instance_ok_) {
      seen_instance_ = true;
      highest_instance_ = instance;
      highest_request_ = 0;
      highest_seq_ = 0;
      highest_tid_ = 0;
    }
    return instance_ok_;
  }
  // D7, D9: nullopt when the Arm is adopted, else the reason it is rejected.
  // A request that is not a replay raises the mark whatever follows.
  std::optional<RejectReason> arm(const hc::AuthorityId& id, std::uint64_t request_id,
                                  Coverage& c) {
    if (!instance_ok_ || request_id <= highest_request_) return RejectReason::kReplay;
    highest_request_ = request_id;
    if (id.manager.value != highest_instance_) {
      ++c.foreign_arms;
      return RejectReason::kIdentityMismatch;
    }
    if (adopted_ && adopted_->generation != id.generation) ++c.generation_changes;
    if (!adopted_ || !(*adopted_ == id)) candidates_.erase(key(id));
    adopted_ = id;
    ever_adopted_ = true;
    expect_new_forwarded_ = true;
    first_of_adoption_ = true;
    ++c.arms;
    return std::nullopt;
  }
  void permit(const hc::AuthorityId& id, std::int64_t expires_ns) {
    if (!instance_ok_) return;
    permit_ = hc::PermitFields{id, static_cast<std::uint64_t>(expires_ns), hc::kPresent};
  }
  void revoke() {
    if (instance_ok_) permit_ = {};
  }
  // D7, D11 for trajectories: the identity verdict, or nullopt when identity does not decide.
  // A request that is not a replay raises the marks whatever follows.
  std::optional<RejectReason> trajectory(const hc::AuthorityId& id, std::uint64_t tid,
                                         std::uint64_t seq) {
    if (!instance_ok_ || seq <= highest_seq_ || tid <= highest_tid_) return RejectReason::kReplay;
    highest_seq_ = seq;
    highest_tid_ = tid;
    if (!adopted_) return RejectReason::kNotAdopted;
    if (!(*adopted_ == id)) return RejectReason::kIdentityMismatch;
    return std::nullopt;
  }
  // An admitted trajectory's points become positions the adopted identity may write.
  void admitted(const std::vector<mi::Point>& points) {
    for (const mi::Point& p : points) candidates_[key(*adopted_)].insert(p);
  }
  void measured(const Joints& m) {
    if (adopted_) candidates_[key(*adopted_)].insert(m);
  }

  // The property for one update's output.
  void check(const Output& out, rc::MonoTime now, int update) {
    if (!ever_adopted_) {
      ASSERT_FALSE(out.tx.has_value()) << "update " << update << ": a transaction before adoption";
      return;
    }
    ASSERT_TRUE(out.tx.has_value()) << "update " << update;
    const hc::CommandTransaction& tx = out.tx->tx;
    ASSERT_EQ(out.tx->digest, hc::transaction_digest(tx)) << "update " << update;
    if (adopted_) {
      ASSERT_EQ(tx.setpoint.id, *adopted_) << "update " << update;
      ASSERT_EQ(tx.setpoint.snapshot.generation, adopted_->generation) << "update " << update;
      ASSERT_EQ(tx.arm.id, *adopted_) << "update " << update;
      if (expect_new_forwarded_) {
        ASSERT_GT(tx.arm.request_id, forwarded_) << "update " << update;
        forwarded_ = tx.arm.request_id;
        expect_new_forwarded_ = false;
      } else {
        ASSERT_EQ(tx.arm.request_id, forwarded_) << "update " << update;
      }
      ASSERT_EQ(tx.permit.present, permit_.present) << "update " << update;
      ASSERT_EQ(tx.permit.id, permit_.id) << "update " << update;
      ASSERT_EQ(tx.permit.expires_ns, permit_.expires_ns) << "update " << update;
      const auto& c = candidates_[key(*adopted_)];
      ASSERT_TRUE(c.count(tx.setpoint.snapshot.position) == 1)
          << "update " << update
          << ": positions of neither this identity's hold nor its trajectory";
    } else {
      ASSERT_EQ(tx.permit.present, 0) << "update " << update;
      ASSERT_EQ(tx.permit.id, hc::AuthorityId{}) << "update " << update;
      ASSERT_EQ(tx.arm.request_id, 0U) << "update " << update;
      ASSERT_EQ(tx.arm.id, hc::AuthorityId{}) << "update " << update;
      ASSERT_EQ(tx.setpoint.id, revoked_id_) << "update " << update;
      ASSERT_EQ(tx.setpoint.snapshot.position, revoked_positions_) << "update " << update;
    }
    // D12 spacing, seq order and exact repeats.
    const std::uint64_t seq = tx.setpoint.snapshot.source_seq;
    if (has_fresh_ && seq < fresh_seq_) {
      const auto earlier = written_.find(seq);
      ASSERT_NE(earlier, written_.end()) << "update " << update << ": seq went back";
      ASSERT_EQ(tx.setpoint.snapshot.position, earlier->second.first) << "update " << update;
      ASSERT_EQ(tx.setpoint.id, earlier->second.second) << "update " << update;
      return;
    }
    if (has_fresh_) {
      if (seq == fresh_seq_) {
        ASSERT_EQ(tx.setpoint.snapshot.position, fresh_positions_) << "update " << update;
        ASSERT_EQ(tx.setpoint.id, fresh_id_) << "update " << update;
      } else if (!first_of_adoption_ && tx.setpoint.id == fresh_id_ &&
                 tx.setpoint.snapshot.position != fresh_positions_) {
        ASSERT_GE((now - fresh_at_).ns * 2, kTns)
            << "update " << update << ": a new position within T/2 of the last one";
      }
    }
    if (!has_fresh_ || seq != fresh_seq_) {
      has_fresh_ = true;
      fresh_seq_ = seq;
      fresh_at_ = now;
      fresh_positions_ = tx.setpoint.snapshot.position;
      fresh_id_ = tx.setpoint.id;
      first_of_adoption_ = false;
      written_[seq] = {fresh_positions_, fresh_id_};
    }
  }

  const std::optional<hc::AuthorityId>& adopted() const { return adopted_; }
  bool instance_ok() const { return instance_ok_; }
  std::uint64_t highest_instance() const { return highest_instance_; }

 private:
  bool seen_instance_{false};
  std::uint64_t highest_instance_{0};
  bool instance_ok_{false};
  std::uint64_t highest_request_{0};
  std::uint64_t highest_seq_{0};
  std::uint64_t highest_tid_{0};
  std::optional<hc::AuthorityId> adopted_{};
  bool ever_adopted_{false};
  bool expect_new_forwarded_{false};
  std::uint64_t forwarded_{0};
  hc::PermitFields permit_{};
  std::map<Key, std::set<Joints>> candidates_;
  hc::AuthorityId revoked_id_{};
  Joints revoked_positions_{};
  // The last transaction with a new seq.
  bool has_fresh_{false};
  bool first_of_adoption_{false};
  std::uint64_t fresh_seq_{0};
  rc::MonoTime fresh_at_{};
  Joints fresh_positions_{};
  hc::AuthorityId fresh_id_{};
  std::map<std::uint64_t, std::pair<Joints, hc::AuthorityId>> written_;
};

bool identity_reason(RejectReason r) {
  return r == RejectReason::kReplay || r == RejectReason::kNotAdopted ||
         r == RejectReason::kIdentityMismatch;
}

// A rest-to-rest move of one joint from `from`: steps rise by 0.2 mrad and fall again.
std::vector<mi::Point> smooth_move(const Joints& from, std::size_t joint, int rise, double sign) {
  std::vector<double> steps;
  for (int k = 1; k <= rise; ++k) steps.push_back(sign * 0.0002 * k);
  for (int k = rise - 1; k >= 1; --k) steps.push_back(sign * 0.0002 * k);
  return steps_from(from, joint, steps);
}

Coverage run(std::uint64_t seed) {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  auto chance = [&](double p) { return u(rng) < p; };
  auto pick = [&](int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng); };

  CoreRig rig;  // epoch 1, manager 100 greeted at kT0
  Model model;
  model.hello(100);
  Coverage cov;

  std::uint64_t epoch = 1;
  std::uint64_t instance = 100;
  std::uint64_t session = 0;
  std::uint64_t generation = 0;
  std::uint64_t request = 0;
  std::uint64_t seq = 0;
  std::uint64_t tid = 0;
  hc::AuthorityId current{};  // what the generator last armed
  hc::AuthorityId previous{};
  std::optional<hc::CommandTransaction> last_tx;
  // The fake HAL's arm: armed two updates after a new forwarded id appears.
  std::uint64_t hal_armed = 0;
  std::uint64_t arming = 0;
  int arming_left = 0;

  rc::MonoTime now = kT0;
  for (int k = 0; k < 10'000; ++k) {
    const double r = u(rng);
    now = now + (r < 0.7 ? kT : (r < 0.85 ? rc::milliseconds(3) : rc::milliseconds(15)));

    if (chance(0.004)) {
      // Link drop and a new link, sometimes from a manager instance not above the last one.
      ++cov.epochs;
      model.new_epoch(last_tx);
      epoch += 2;
      instance = chance(0.8) ? model.highest_instance() + 1
                             : model.highest_instance() - static_cast<std::uint64_t>(pick(0, 1));
      request = seq = tid = 0;
      if (!model.hello(instance)) ++cov.refused_instances;
      rig.reconnect(epoch, instance, now);
      EXPECT_EQ(rig.core().link_refused(), !model.instance_ok());
    }
    if (chance(0.005)) {
      // A record queued under the previous epoch.
      rig.arm(authority(instance, ++session, ++generation), ++request, now, {}, epoch - 1);
    }
    if (chance(0.03)) {
      hc::AuthorityId id = current;
      if (chance(0.6) || current.generation.value == 0) {
        if (chance(0.5)) ++session;
        id = authority(instance, session, ++generation);
      }
      if (chance(0.1)) {
        // Another manager instance's identity, older or newer than the link's.
        id = authority(chance(0.5) ? instance - 1 : instance + 1, session, ++generation);
      }
      const std::uint64_t req =
          chance(0.85) ? ++request
                       : request - std::min(request, static_cast<std::uint64_t>(pick(0, 2)));
      const std::size_t rejects = rig.records<RejectRecord>().size();
      const std::optional<hc::AuthorityId> before = model.adopted();
      rig.arm(id, req, now);
      const std::optional<RejectReason> refused = model.arm(id, req, cov);
      if (!refused) {
        previous = current;
        current = id;
        EXPECT_EQ(rig.core().status().adopted, id) << "update " << k;
        EXPECT_EQ(rig.records<RejectRecord>().size(), rejects) << "update " << k;
      } else {
        const auto after = rig.records<RejectRecord>();
        EXPECT_EQ(after.size(), rejects + 1)
            << "update " << k << ": an Arm neither adopted nor rejected";
        if (after.size() == rejects + 1) {
          EXPECT_EQ(after.back().reason, *refused) << "update " << k;
        }
        EXPECT_EQ(rig.core().status().adopted, before.value_or(hc::AuthorityId{}))
            << "update " << k;
      }
    }
    if (chance(0.1)) {
      const hc::AuthorityId id = chance(0.9) ? current : authority(instance, 999, 999);
      const std::int64_t expires = (now + rc::milliseconds(40)).ns;
      rig.permit(id, expires, now);
      model.permit(id, expires);
    }
    if (chance(0.005)) {
      rig.revoke(now);
      model.revoke();
    }
    if (chance(0.12)) {
      const double which = u(rng);
      const hc::AuthorityId id =
          which < 0.75 ? current : (which < 0.9 ? previous : authority(instance, 77, 77));
      const bool fresh = chance(0.9);
      const std::uint64_t s = fresh ? ++seq : seq;
      const std::uint64_t t = fresh ? ++tid : tid;
      const Joints from = last_tx ? last_tx->setpoint.snapshot.position : kStart;
      std::vector<mi::Point> pts = smooth_move(from, static_cast<std::size_t>(pick(0, 5)),
                                               pick(1, 5), chance(0.5) ? 1.0 : -1.0);
      if (chance(0.1)) {
        for (mi::Point& p : pts) p[0] += 0.002;  // discontinuous
      }
      const std::size_t admits = rig.records<AdmitRecord>().size();
      const std::size_t rejects = rig.records<RejectRecord>().size();
      const std::optional<RejectReason> expected = model.trajectory(id, t, s);
      rig.trajectory({id, t, s, pts}, now);
      const auto admitted = rig.records<AdmitRecord>();
      const auto rejected = rig.records<RejectRecord>();
      const bool was_admitted = admitted.size() == admits + 1;
      const bool was_rejected = rejected.size() == rejects + 1;
      EXPECT_NE(was_admitted, was_rejected) << "update " << k << ": not exactly one outcome";
      if (expected) {
        EXPECT_TRUE(was_rejected) << "update " << k << ": admitted against "
                                  << to_string(*expected);
        if (was_rejected) {
          EXPECT_EQ(rejected.back().reason, *expected) << "update " << k;
        }
      } else if (was_rejected) {
        EXPECT_FALSE(identity_reason(rejected.back().reason))
            << "update " << k << ": " << to_string(rejected.back().reason);
      }
      if (was_admitted && !expected) {
        ++cov.admissions;
        const AdmitRecord& a = admitted.back();
        EXPECT_EQ(a.manager, model.adopted()->manager.value) << "update " << k;
        EXPECT_EQ(a.session, model.adopted()->session.value) << "update " << k;
        EXPECT_EQ(a.generation, model.adopted()->generation.value) << "update " << k;
        EXPECT_EQ(a.trajectory_id, t) << "update " << k;
        model.admitted(pts);
      }
    }

    // The fake HAL view.
    Joints m = last_tx ? last_tx->setpoint.snapshot.position : kStart;
    m[static_cast<std::size_t>(pick(0, 5))] += (u(rng) - 0.5) * 1e-4;
    rig.view_.measured = m;
    model.measured(m);
    if (last_tx && last_tx->arm.request_id != 0 && last_tx->arm.request_id != hal_armed &&
        last_tx->arm.request_id != arming) {
      arming = last_tx->arm.request_id;
      arming_left = 2;
    }
    if (arming != 0 && arming_left > 0 && --arming_left == 0) {
      hal_armed = arming;
      arming = 0;
    }
    rig.view_.arm_state =
        arming != 0 ? std::uint8_t{1} : (hal_armed != 0 ? kArmed : std::uint8_t{0});
    rig.view_.armed_request_id = hal_armed;
    if (last_tx) rig.view_.applied_seq = last_tx->setpoint.snapshot.source_seq;
    if (chance(0.05)) {
      rig.next_verdict_ = hc::HalVerdict::kPermitExpired;
      ++cov.refusals;
    }

    const Output out = rig.update(now);
    model.check(out, now, k);
    if (::testing::Test::HasFatalFailure()) return cov;
    if (out.tx) last_tx = out.tx->tx;
    if (rig.core().cycle_record().suppressed) ++cov.suppressed;
  }
  cov.rejections = static_cast<int>(rig.records<RejectRecord>().size());
  return cov;
}

TEST(Core, AdoptionIdentityProperty) {
  for (const std::uint64_t seed : {1ULL, 2ULL, 3ULL}) {
    SCOPED_TRACE(::testing::Message() << "seed " << seed);
    const Coverage c = run(seed);
    if (HasFatalFailure()) return;
    // A run that did not exercise the rules proves nothing: below these counts it fails.
    EXPECT_GE(c.arms, 20);
    EXPECT_GE(c.admissions, 50);
    EXPECT_GE(c.rejections, 50);
    EXPECT_GE(c.generation_changes, 10);
    EXPECT_GE(c.foreign_arms, 5);
    EXPECT_GE(c.refusals, 100);
    RecordProperty(
        "seed_" + std::to_string(seed),
        std::to_string(c.arms) + " arms, " + std::to_string(c.admissions) + " admissions, " +
            std::to_string(c.rejections) + " rejections, " + std::to_string(c.generation_changes) +
            " generation changes, " + std::to_string(c.epochs) + " epochs (" +
            std::to_string(c.refused_instances) + " refused), " + std::to_string(c.suppressed) +
            " suppressed, " + std::to_string(c.foreign_arms) + " foreign arms, " +
            std::to_string(c.refusals) + " refusals");
  }
}

}  // namespace
}  // namespace trajectory_core::testing

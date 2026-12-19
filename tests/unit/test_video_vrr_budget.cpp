#include "src/video_vrr_budget.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

using video::vrr_budget_controller;
using namespace std::chrono_literals;
using time_point = vrr_budget_controller::time_point;

namespace {
  time_point
  advance(time_point now, double seconds) {
    return now + std::chrono::duration_cast<time_point::duration>(std::chrono::duration<double>(seconds));
  }
}

namespace {

  // A caller that behaves like encode_run(): decide, accept a proposed target,
  // reserve the frame's share, then settle the encoder's exact output.
  struct driver_t {
    vrr_budget_controller controller;
    time_point now {};
    bool first = true;
    std::vector<int> changes;
    std::vector<int> first_fast_target;

    driver_t(double fps, int base) : controller(fps, base) {}

    vrr_budget_controller::decision_t
    step(double dt, bool accept = true, double actual_ratio = 1.0) {
      if (!first) now = advance(now, dt);
      first = false;
      auto d = controller.decide(now);
      if (d.target_changed) {
        EXPECT_EQ(controller.resolve_target(accept), accept);
        if (accept) changes.push_back(d.proposed_target_kbps);
      }
      auto reservation = controller.reserve(100);
      if (!reservation) return d;
      const auto bits = controller.target_kbps() * 1000.0 / controller.negotiated_fps();
      controller.settle(*reservation, static_cast<std::size_t>(std::llround(bits * actual_ratio / 8.0)));
      return d;
    }

    void run(double fps, double seconds, double jitter = 0.0, std::mt19937 *gen = nullptr) {
      const auto count = static_cast<int>(std::lround(seconds * fps));
      std::uniform_real_distribution<double> distribution(-jitter, jitter);
      for (int i = 0; i < count; ++i) {
        double dt = 1.0 / fps;
        if (gen && jitter != 0.0 && !first) dt *= 1.0 + distribution(*gen);
        if (first) dt = 0.0;
        step(dt);
      }
    }
  };

}

TEST(VrrBudget, DisabledWithoutUsableRateOrBudget) {
  EXPECT_FALSE(vrr_budget_controller(0, 100000).enabled());
  EXPECT_FALSE(vrr_budget_controller(-1, 100000).enabled());
  EXPECT_FALSE(vrr_budget_controller(165, 0).enabled());
  EXPECT_FALSE(vrr_budget_controller(165, -10).enabled());
}

TEST(VrrBudget, MinimumFrameRateClampsToNegotiatedRate) {
  vrr_budget_controller low_rate(24, 100000);
  EXPECT_TRUE(low_rate.enabled());
  EXPECT_DOUBLE_EQ(low_rate.minimum_fps(), 24.0);
  EXPECT_EQ(low_rate.maximum_kbps(), 100000);
  EXPECT_EQ(low_rate.ladder().size(), 1u);
  auto d = low_rate.decide(time_point {});
  EXPECT_FALSE(d.target_changed);
  auto r = low_rate.reserve(1);
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->reserved_bits, 100000.0 * 1000.0 / 24.0, 0.01);
}

TEST(VrrBudget, UsesNegotiatedNtscRateAndApiCap) {
  vrr_budget_controller ntsc(60000.0 / 1001.0, 100000);
  EXPECT_DOUBLE_EQ(ntsc.maximum_kbps(), static_cast<int>(100000.0 * (60000.0 / 1001.0) / 30.0));
  EXPECT_LE(ntsc.maximum_kbps(), 800000);

  vrr_budget_controller capped(165, 500000);
  EXPECT_EQ(capped.maximum_kbps(), vrr_budget_controller::max_encoder_kbps);
  EXPECT_LE(capped.ladder().back(), vrr_budget_controller::max_encoder_kbps);
  EXPECT_GT(capped.ladder().size(), 1u);
}

TEST(VrrBudget, FirstFrameAndIdleResetReturnToBase) {
  driver_t d(165, 100000);
  d.run(30, 8);
  ASSERT_GT(d.controller.target_kbps(), d.controller.base_kbps());

  const auto before = d.now;
  const auto epoch = d.controller.epoch();
  // A pause longer than IDLE_RESET discards the low-rate target; the first
  // frame after it is already at B.
  auto decision = d.controller.decide(before + 600ms);
  EXPECT_TRUE(decision.idle_reset);
  EXPECT_TRUE(decision.target_changed);
  EXPECT_EQ(decision.proposed_target_kbps, 100000);
  ASSERT_TRUE(d.controller.resolve_target(true));
  EXPECT_EQ(d.controller.target_kbps(), 100000);
  EXPECT_DOUBLE_EQ(d.controller.credit_bits(), d.controller.rate_bits_per_second() / 165.0);
  EXPECT_GT(d.controller.epoch(), epoch);
  auto reservation = d.controller.reserve(1);
  ASSERT_TRUE(reservation);
  EXPECT_NEAR(reservation->reserved_bits, 100000.0 * 1000.0 / 165.0, 0.01);
}

TEST(VrrBudget, FirstDecisionIsAtBaseWithOneFrameCredit) {
  vrr_budget_controller c(165, 100000);
  auto d = c.decide(time_point {});
  EXPECT_FALSE(d.target_changed);
  EXPECT_EQ(c.target_kbps(), 100000);
  EXPECT_NEAR(c.credit_bits(), 100000.0 * 1000.0 / 165.0, 0.01);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  EXPECT_NEAR(c.credit_bits(), 0.0, 0.01);
}

TEST(VrrBudget, CreditStaysInsideItsCap) {
  driver_t d(165, 100000);
  for (int i = 0; i < 3000; ++i) {
    d.step(i == 0 ? 0.0 : 0.004, true, (i % 7 == 0) ? 3.0 : 0.0);
    EXPECT_LE(d.controller.credit_bits(), d.controller.credit_cap_bits() + 1.0);
    EXPECT_GE(d.controller.credit_bits(), -d.controller.credit_cap_bits() - 1.0);
  }
}

TEST(VrrBudget, RecoveryTransitionsReachBaseImmediately) {
  const std::vector<std::pair<double, double>> transitions = {
    { 30, 165 }, { 60, 165 }, { 100, 165 }, { 120, 165 }, { 130, 160 },
  };
  for (const auto &[low, high] : transitions) {
    driver_t d(165, 100000);
    d.run(low, 8);
    const int low_target = d.controller.target_kbps();
    ASSERT_GT(low_target, 100000) << "low=" << low;
    const auto before_changes = d.changes.size();
    // The first decode interval at the new rate is what decide() sees.
    d.changes.clear();
    const auto decision = d.step(1.0 / high);
    EXPECT_EQ(d.controller.target_kbps(), 100000) << low << "->" << high;
    EXPECT_EQ(decision.proposed_target_kbps, 100000) << low << "->" << high;
    EXPECT_EQ(d.controller.target_kbps(), 100000);
    EXPECT_EQ(d.changes.size(), 1u) << low << "->" << high;
    // No further change while the new cadence is sustained.
    for (int i = 0; i < static_cast<int>(high); ++i) d.step(1.0 / high);
    EXPECT_EQ(d.changes.size(), 1u) << low << "->" << high;
    (void) before_changes;
  }
}

TEST(VrrBudget, PartialRecoveryLandsOnTheBudgetLadder) {
  struct expectation_t {
    double low, high;
    int first_target;
  };
  const expectation_t cases[] = {
    { 30, 100, 152087 },
    { 60, 120, 132249 },
    { 30, 60, 266001 },
    { 30, 45, 351787 },
  };
  for (const auto &c : cases) {
    driver_t d(165, 100000);
    d.run(c.low, 8);
    d.step(1.0 / c.high);
    EXPECT_EQ(d.controller.target_kbps(), c.first_target) << c.low << "->" << c.high;
  }
}

TEST(VrrBudget, LadderIsGeometricUpToTheCap) {
  vrr_budget_controller c(165, 100000);
  const auto &ladder = c.ladder();
  ASSERT_GT(ladder.size(), 3u);
  EXPECT_EQ(ladder.front(), 100000);
  for (std::size_t i = 1; i < ladder.size(); ++i) {
    const double ratio = static_cast<double>(ladder[i]) / ladder[i - 1];
    EXPECT_GE(ratio, 1.14);
    EXPECT_LE(ratio, 1.16);
    EXPECT_LE(ladder[i], c.maximum_kbps());
  }
}

TEST(VrrBudget, DownDoesNotRequireConfirmationAndUpDoes) {
  // Start at base while the cadence is already low: nothing in this frame
  // knows it is a "transition", so the first upward target must wait for
  // UP_CONFIRM and is recorded as an upward change.
  vrr_budget_controller c(165, 100000);
  time_point now {};
  (void)c.decide(now);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);
  int changes_before_confirm = 0;
  for (int i = 1; i <= 30; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto d = c.decide(now);
    if (d.target_changed) {
      ++changes_before_confirm;
      EXPECT_TRUE(d.upgrade);
      EXPECT_STREQ(d.reason, "up");
      EXPECT_GE(d.gap_ms, 0.0);
      // The very first upward change is only allowed after UP_CONFIRM.
      EXPECT_GE(now.time_since_epoch(), vrr_budget_controller::up_confirm);
      ASSERT_TRUE(c.resolve_target(true));
    }
    auto rr = c.reserve(i);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
    if (changes_before_confirm) break;
  }
  EXPECT_EQ(changes_before_confirm, 1);

  // A downward decision is applied without an upward confirmation wait.
  driver_t d(165, 100000);
  d.run(30, 8);
  ASSERT_GT(d.controller.target_kbps(), 100000);
  d.changes.clear();
  auto decision = d.step(1.0 / 165.0);
  EXPECT_EQ(decision.reason, "base immediate");
  EXPECT_EQ(d.changes.size(), 1u);
}

TEST(VrrBudget, UpwardChangesAreSeparatedByConfirmationAndCooldown) {
  // Hold a 60fps cadence long enough to settle: the first upward change must
  // have waited for UP_CONFIRM, and then a constant cadence must produce no
  // further change even though more budget is available.
  driver_t d(165, 100000);
  for (int i = 0; i < 60; ++i) d.step(i == 0 ? 0.0 : 1.0 / 60.0);
  ASSERT_EQ(d.changes.size(), 1u);
  const int first_target = d.changes.back();
  EXPECT_GT(first_target, d.controller.base_kbps());
  EXPECT_GE(d.now.time_since_epoch(), vrr_budget_controller::up_confirm);

  // Dropping the cadence allows the next ladder step, but only after another
  // confirmation and not sooner than UP_COOLDOWN after the previous change.
  time_point const first_change_at = d.now;
  bool saw_second = false;
  for (int i = 0; i < 240 && !saw_second; ++i) {
    auto decision = d.step(1.0 / 45.0);
    if (decision.target_changed) {
      saw_second = true;
      EXPECT_TRUE(decision.upgrade);
      EXPECT_STREQ(decision.reason, "up");
      EXPECT_GT(decision.proposed_target_kbps, first_target);
      EXPECT_GE(d.now - first_change_at, vrr_budget_controller::up_confirm);
      EXPECT_GE(d.now - first_change_at, vrr_budget_controller::up_cooldown);
      break;
    }
    // No upward change may land inside the confirmation window: the 45fps
    // cadence must be sustained before the target rises again.
    if (d.now - first_change_at < vrr_budget_controller::up_confirm) {
      EXPECT_EQ(d.controller.target_kbps(), first_target);
    }
  }
  EXPECT_TRUE(saw_second);

  // The fixed cadence at the new target does not walk the ladder further.
  const auto changes = d.changes.size();
  for (int i = 0; i < 120; ++i) d.step(1.0 / 45.0);
  EXPECT_EQ(d.changes.size(), changes);
}

TEST(VrrBudget, RejectedTargetKeepsOldTargetAndRetriesLater) {
  vrr_budget_controller c(165, 100000);
  time_point now {};
  (void)c.decide(now);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);

  // Build enough cadence/credit at 30fps to ask for an upward target.
  bool proposed = false;
  for (int i = 0; i < 60; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto d = c.decide(now);
    if (d.target_changed) {
      EXPECT_TRUE(d.upgrade);
      EXPECT_FALSE(c.resolve_target(false));
      EXPECT_EQ(c.target_kbps(), 100000);
      proposed = true;
    }
    auto rr = c.reserve(i + 2);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
    if (proposed) break;
  }
  ASSERT_TRUE(proposed);

  // The same proposed target must not be retried during the cooldown.
  bool retried_during_cooldown = false;
  for (int i = 0; i < 5; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto d = c.decide(now);
    if (d.target_changed) retried_during_cooldown = true;
    // Reserve uses the still-current old target.
    auto rr = c.reserve(i + 100);
    ASSERT_TRUE(rr);
    EXPECT_NEAR(rr->reserved_bits, 100000.0 * 1000.0 / 165.0, 0.01);
    c.settle(*rr, 0);
  }
  EXPECT_FALSE(retried_during_cooldown);
}

TEST(VrrBudget, SettlementUsesActualBytesAndNeverDoubleSpends) {
  vrr_budget_controller c(100, 80000);
  auto d = c.decide(time_point {});
  EXPECT_FALSE(d.target_changed);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  const double reserved = r->reserved_bits;
  EXPECT_NEAR(reserved, 80000.0 * 1000.0 / 100.0, 0.01);
  const double after_reserve = c.credit_bits();
  EXPECT_NEAR(after_reserve, c.rate_bits_per_second() / 100.0 - reserved, 0.01);
  EXPECT_TRUE(c.settle(*r, static_cast<std::size_t>(std::llround(reserved / 8.0))));
  EXPECT_NEAR(c.credit_bits(), after_reserve, 1.0);
  EXPECT_EQ(c.pending_count(), 0u);
  // A second settlement of the same token is stale, not an extra credit.
  const auto credit = c.credit_bits();
  EXPECT_FALSE(c.settle(*r, 0));
  EXPECT_EQ(c.credit_bits(), credit);
  (void)d;
}

TEST(VrrBudget, OversizeFrameDrivesCreditNegativeAndSuppressesCompensation) {
  vrr_budget_controller c(165, 100000);
  auto d = c.decide(time_point {});
  EXPECT_FALSE(d.target_changed);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  ASSERT_TRUE(c.settle(*r, 10'000'000));
  EXPECT_LT(c.credit_bits(), 0.0);
  EXPECT_GE(c.credit_bits(), -c.credit_cap_bits());
}

TEST(VrrBudget, RefundRestoresAnUnusedReservation) {
  vrr_budget_controller c(165, 100000);
  (void)c.decide(time_point {});
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  const double after_reserve = c.credit_bits();
  EXPECT_TRUE(c.refund(*r));
  EXPECT_NEAR(c.credit_bits(), c.rate_bits_per_second() / 165.0, 0.01);
  EXPECT_GT(c.credit_bits(), after_reserve);
  EXPECT_EQ(c.pending_count(), 0u);
  EXPECT_FALSE(c.refund(*r));
}

TEST(VrrBudget, StaleReservationDoesNotCrossEpoch) {
  vrr_budget_controller c(165, 100000);
  auto d = c.decide(time_point {});
  EXPECT_FALSE(d.target_changed);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  const auto epoch = c.epoch();
  const auto now = time_point {} + 1s;
  auto idle = c.decide(now);
  EXPECT_TRUE(idle.idle_reset);
  EXPECT_GT(c.epoch(), epoch);
  EXPECT_EQ(c.pending_count(), 0u);
  const auto credit = c.credit_bits();
  EXPECT_FALSE(c.settle(*r, 1234));
  EXPECT_FALSE(c.refund(*r));
  EXPECT_EQ(c.credit_bits(), credit);
}

TEST(VrrBudget, RebaseResetsToBaseAndInvalidatesOldEpoch) {
  driver_t d(165, 100000);
  d.run(30, 8);
  ASSERT_GT(d.controller.target_kbps(), 100000);
  auto stale = d.controller.reserve(555);
  ASSERT_TRUE(stale);
  const auto epoch = d.controller.epoch();
  d.controller.rebase(50000);
  EXPECT_EQ(d.controller.base_kbps(), 50000);
  EXPECT_EQ(d.controller.target_kbps(), 50000);
  EXPECT_EQ(d.controller.credit_cap_bits(), 50000.0 * 1000.0 / 30.0);
  EXPECT_GT(d.controller.epoch(), epoch);
  EXPECT_EQ(d.controller.pending_count(), 0u);
  const auto credit = d.controller.credit_bits();
  EXPECT_FALSE(d.controller.settle(*stale, 1));
  EXPECT_EQ(d.controller.credit_bits(), credit);

  // After rebase the first decision is a fresh first frame at the new B and
  // is distinguished from a brand-new session in the diagnostic reason.
  auto decision = d.controller.decide(d.now + 1s);
  EXPECT_TRUE(decision.idle_reset);
  EXPECT_STREQ(decision.reason, "rebase");
  auto r = d.controller.reserve(1);
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->reserved_bits, 50000.0 * 1000.0 / 165.0, 0.01);
}

TEST(VrrBudget, DuplicateTimestampsDoNotCreateBudgetOrKeepLowTarget) {
  vrr_budget_controller c(165, 100000);
  auto d = c.decide(time_point {});
  (void)d;
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);

  // Get a compensated low-rate target first.
  time_point now {};
  for (int i = 0; i < 30; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto x = c.decide(now);
    if (x.target_changed) ASSERT_TRUE(c.resolve_target(true));
    auto rr = c.reserve(i + 2);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
  }
  ASSERT_GT(c.target_kbps(), 100000);
  const auto credit_before = c.credit_bits();
  auto duplicate = c.decide(now);
  EXPECT_EQ(c.credit_bits(), credit_before);
  EXPECT_TRUE(duplicate.target_changed);
  ASSERT_TRUE(c.resolve_target(true));
  EXPECT_EQ(c.target_kbps(), 100000);
  EXPECT_EQ(duplicate.a_gap_kbps, 100000.0);
}

TEST(VrrBudget, PackedShortIntervalsDoNotGrowCreditAboveC) {
  vrr_budget_controller c(165, 100000);
  auto d = c.decide(time_point {});
  (void)d;
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);

  time_point now {};
  for (int i = 0; i < 1000; ++i) {
    now = advance(now, 1.0 / 165.0 / 8.0);
    auto x = c.decide(now);
    if (x.target_changed) ASSERT_TRUE(c.resolve_target(true));
    auto rr = c.reserve(i + 2);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
    EXPECT_LE(c.credit_bits(), c.credit_cap_bits() + 1.0);
    EXPECT_GE(c.credit_bits(), -c.credit_cap_bits() - 1.0);
  }
}

TEST(VrrBudget, SteadyCadenceConvergesAndThenHolds) {
  driver_t d(165, 100000);
  d.run(30, 8);
  ASSERT_GT(d.controller.target_kbps(), 100000);
  d.changes.clear();
  d.run(30, 30);
  EXPECT_EQ(d.changes.size(), 0u);
  EXPECT_EQ(d.controller.target_kbps(), 535025);
}

TEST(VrrBudget, ModerateJitterHasBoundedTargetChanges) {
  struct case_t {
    double jitter;
    std::size_t limit;
  };
  for (const auto c : { case_t { 0.10, 3 }, case_t { 0.20, 10 } }) {
    driver_t d(165, 100000);
    std::mt19937 gen(1234);
    d.run(60, 4, c.jitter, &gen);
    const auto start = d.changes.size();
    d.run(60, 60, c.jitter, &gen);
    EXPECT_LE(d.changes.size() - start, c.limit) << "jitter " << c.jitter;
    EXPECT_GE(d.controller.target_kbps(), 100000);
    EXPECT_LE(d.controller.target_kbps(), d.controller.maximum_kbps());
  }
}

TEST(VrrBudget, FixedCadenceAfterWarmupDoesNotChangeTarget) {
  driver_t d(165, 100000);
  std::mt19937 gen(7);
  d.run(60, 4, 0.10, &gen);
  d.run(60, 4, 0.0);
  const auto start = d.changes.size();
  d.run(60, 20, 0.0);
  EXPECT_EQ(d.changes.size(), start);
}

TEST(VrrBudget, ZeroJitterConvergesToAHigherSteadyTargetAt60) {
  driver_t d(165, 100000);
  d.run(60, 60);
  // At 60/165 the steady budget is 2.66 B, and the ladder lands there.
  EXPECT_EQ(d.controller.target_kbps(), 266001);
  const auto start = d.changes.size();
  d.run(60, 30);
  EXPECT_EQ(d.changes.size(), start);
}

TEST(VrrBudget, OversizeFrameAtLowCadenceDrivesTheDownPath) {
  vrr_budget_controller c(165, 100000);
  auto d = c.decide(time_point {});
  (void)d;
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);

  // Settle target-sized frames until the low-cadence ladder has been climbed.
  time_point now {};
  for (int i = 0; i < 120; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto x = c.decide(now);
    if (x.target_changed) {
      ASSERT_TRUE(c.resolve_target(true));
    }
    auto rr = c.reserve(i + 2);
    ASSERT_TRUE(rr);
    c.settle(*rr, static_cast<std::size_t>(std::llround(rr->reserved_bits / 8.0)));
  }
  ASSERT_GT(c.target_kbps(), c.base_kbps());
  EXPECT_LE(c.target_kbps(), c.maximum_kbps());
  EXPECT_LE(c.maximum_kbps(), 800000);

  // A single hugely oversized frame drains the account.  A_credit then clamps
  // to B and A_want to B, so the tolerance down path must take us back to the
  // base target instead of keeping the raised one.
  auto oversized = c.reserve(900);
  ASSERT_TRUE(oversized);
  ASSERT_TRUE(c.settle(*oversized, 10'000'000));
  auto down = c.decide(advance(now, 1.0 / 30.0));
  EXPECT_TRUE(down.target_changed);
  EXPECT_FALSE(down.upgrade);
  EXPECT_STREQ(down.reason, "down");
  ASSERT_TRUE(c.resolve_target(true));
  EXPECT_EQ(c.target_kbps(), c.base_kbps());
}

TEST(VrrBudget, ReserveReturnsNothingWithoutAProposalResolution) {
  vrr_budget_controller c(165, 100000);
  auto d = c.decide(time_point {});
  (void)d;
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);
  time_point now {};
  for (int i = 0; i < 60; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto x = c.decide(now);
    if (x.target_changed) {
      // Deliberately do not resolve before trying to reserve.
      EXPECT_FALSE(c.reserve(i + 2).has_value());
      break;
    }
    auto rr = c.reserve(i + 2);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
  }
}

TEST(VrrBudget, AppliedAndRejectedTargetCountersMatchOutcomes) {
  vrr_budget_controller c(165, 100000);
  time_point now {};
  (void)c.decide(now);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);

  bool proposed = false;
  for (int i = 0; i < 60; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto d = c.decide(now);
    if (d.target_changed) {
      // The first proposal is rejected, the next accepted one succeeds.
      ASSERT_FALSE(c.resolve_target(false));
      EXPECT_EQ(c.rejected_target_changes(), 1u);
      EXPECT_EQ(c.applied_target_changes(), 0u);
      EXPECT_EQ(c.target_kbps(), 100000);
      proposed = true;
      break;
    }
    auto rr = c.reserve(i + 2);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
  }
  ASSERT_TRUE(proposed);
  bool accepted = false;
  for (int i = 0; i < 60 && !accepted; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto d = c.decide(now);
    if (d.target_changed) {
      ASSERT_TRUE(c.resolve_target(true));
      EXPECT_EQ(c.applied_target_changes(), 1u);
      EXPECT_EQ(c.rejected_target_changes(), 1u);
      accepted = true;
    }
    auto rr = c.reserve(i + 200);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
  }
  EXPECT_TRUE(accepted);
}

TEST(VrrBudget, UnresolvedProposalCountsAsOneRejection) {
  vrr_budget_controller c(165, 100000);
  time_point now {};
  (void)c.decide(now);
  auto r = c.reserve(1);
  ASSERT_TRUE(r);
  c.settle(*r, 0);

  bool left_unresolved = false;
  for (int i = 0; i < 60; ++i) {
    now = advance(now, 1.0 / 30.0);
    auto d = c.decide(now);
    if (d.target_changed) {
      // Caller never calls resolve_target(); the next decide() must treat it
      // as a rejection exactly once, before evaluating the next frame.
      auto next = c.decide(now);
      EXPECT_EQ(c.rejected_target_changes(), 1u);
      EXPECT_EQ(c.target_kbps(), 100000);
      left_unresolved = true;
      ASSERT_TRUE(c.resolve_target(true));
      (void)next;
      break;
    }
    auto rr = c.reserve(i + 2);
    ASSERT_TRUE(rr);
    c.settle(*rr, 0);
  }
  ASSERT_TRUE(left_unresolved);
}

TEST(VrrBudget, RetryBlockedReasonIsReportedAndTheRetryHappensAfterCooldown) {
  driver_t d(165, 100000);
  for (int i = 0; i < 60 && d.changes.empty(); ++i) d.step(i == 0 ? 0.0 : 1.0 / 30.0);
  ASSERT_EQ(d.changes.size(), 1u);
  const int raised = d.controller.target_kbps();
  ASSERT_GT(raised, d.controller.base_kbps());

  // The first frame at the negotiated cadence wants the base target at once.
  // Reject that proposal to model an encoder refusing a reconfiguration.
  bool rejected = false;
  for (int i = 0; i < 20 && !rejected; ++i) {
    auto decision = d.step(1.0 / 165.0, false);
    if (decision.target_changed) {
      EXPECT_STREQ(decision.reason, "base immediate");
      EXPECT_FALSE(decision.upgrade);
      rejected = true;
    }
  }
  ASSERT_TRUE(rejected);
  EXPECT_EQ(d.controller.target_kbps(), raised);
  const time_point rejected_at = d.now;
  const int rejected_target = d.controller.base_kbps();

  // For the whole retry cooldown the controller keeps the old target and
  // reports why it did not propose again: the reason must survive on the
  // returned decision, not only in a local variable.
  int blocked = 0;
  bool retried = false;
  for (int i = 0; i < 60; ++i) {
    auto decision = d.step(1.0 / 165.0);
    if (decision.target_changed) {
      // The cooldown has elapsed: the same target is proposed again and now
      // accepted by the driver's default accept=true.
      EXPECT_GE(d.now - rejected_at, vrr_budget_controller::target_retry_cooldown);
      EXPECT_STREQ(decision.reason, "base immediate");
      EXPECT_EQ(decision.proposed_target_kbps, rejected_target);
      retried = true;
      break;
    }
    EXPECT_LT(d.now - rejected_at, vrr_budget_controller::target_retry_cooldown);
    EXPECT_STREQ(decision.reason, "retry blocked");
    EXPECT_EQ(d.controller.target_kbps(), raised);
    ++blocked;
  }
  EXPECT_GT(blocked, 0);
  EXPECT_TRUE(retried);
  EXPECT_EQ(d.controller.target_kbps(), d.controller.base_kbps());
}

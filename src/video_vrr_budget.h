/**
 * @file src/video_vrr_budget.h
 * @brief Time-budgeted VRR encoder target selection.
 *
 * The controller is deliberately header-only and depends only on the standard
 * library.  It is driven with explicit steady_clock time points and things the
 * caller already knows: the negotiated frame rate, the encoder budget in
 * applied().encoder_kbps, and the actual encoded video bytes.  It never reads
 * a clock, the network, or encoder state.
 *
 * The account is intentionally small: time adds B bits for every 1/N second,
 * each frame reserves its target's share, and the encoder's real output
 * settles that reservation.  A minimum-fps credit cap stops a long pause from
 * releasing a burst, and the current-gap cap removes a low-framerate target
 * before the first fast frame is submitted.
 */
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace video {

  class vrr_budget_controller {
  public:
    using time_point = std::chrono::steady_clock::time_point;

    /// Engineering defaults from docs/vrr-bitrate-budget.zh-CN.md.
    static constexpr std::size_t cadence_window = 8;
    static constexpr double ladder_ratio = 1.15;
    static constexpr double down_tolerance = 0.10;
    static constexpr std::chrono::milliseconds up_confirm { 250 };
    static constexpr std::chrono::milliseconds up_cooldown { 250 };
    static constexpr std::chrono::milliseconds idle_reset { 500 };
    static constexpr std::chrono::milliseconds target_retry_cooldown { 250 };
    static constexpr int max_encoder_kbps = 800000;

    /// The result of one decide() call.  The caller must resolve a requested
    /// target with resolve_target() before reserving the frame.
    struct decision_t {
      bool target_changed = false;
      bool idle_reset = false;
      bool upgrade = false;
      int previous_target_kbps = 0;
      int proposed_target_kbps = 0;
      const char *reason = "hold";
      double gap_ms = 0.0;
      double median_ms = 0.0;
      double a_credit_kbps = 0.0;
      double a_cadence_kbps = 0.0;
      double a_gap_kbps = 0.0;
      double a_want_kbps = 0.0;
      double credit_ratio = 0.0;
    };

    /// A reservation token.  The epoch makes a stale token harmless after an
    /// idle reset, a base change, or a rebuilt encoder session.
    struct reservation_t {
      std::uint64_t id = 0;
      std::uint64_t epoch = 0;
      std::uint64_t frame_index = 0;
      double reserved_bits = 0.0;
    };

    /**
     * @param negotiated_fps Negotiated effective frame rate N (may be fractional).
     * @param base_kbps Applied encoder budget B in kbps.
     * @param minimum_fps Fmin, clamped to min(Fmin, N) as the design requires.
     */
    vrr_budget_controller(double negotiated_fps, int base_kbps, double minimum_fps = 30.0):
        negotiated_fps_(negotiated_fps),
        configured_minimum_fps_(minimum_fps),
        base_kbps_(base_kbps) {
      reconfigure();
      reset_state_to_base();
    }

    bool enabled() const noexcept { return enabled_; }
    double negotiated_fps() const noexcept { return negotiated_fps_; }
    double minimum_fps() const noexcept { return minimum_fps_; }
    int base_kbps() const noexcept { return base_kbps_; }
    int maximum_kbps() const noexcept { return maximum_kbps_; }
    int target_kbps() const noexcept { return target_kbps_; }
    double credit_bits() const noexcept { return credit_bits_; }
    double credit_cap_bits() const noexcept { return cap_bits_; }
    std::size_t pending_count() const noexcept { return pending_.size(); }
    std::uint64_t epoch() const noexcept { return epoch_; }
    double rate_bits_per_second() const noexcept { return rate_bits_per_second_; }

    /**
     * @brief Account for elapsed time and choose the target for the frame about
     *        to be submitted (the encode time, not the output callback time).
     *
     * A returned target_changed is only a proposal: call resolve_target()
     * after trying the dedicated encoder entry.  If it is rejected the old
     * target is retained and this frame reserves that old target.
     */
    decision_t decide(time_point now) {
      decision_t d;
      d.previous_target_kbps = target_kbps_;
      d.proposed_target_kbps = target_kbps_;

      if (!enabled_) {
        d.reason = "disabled";
        return d;
      }

      // A caller is required to resolve the previous proposal before the next
      // frame.  Treat an unresolved one as a rejection rather than silently
      // reusing a target the encoder may not have accepted.
      if (proposed_target_) {
        resolve_target(false);
      }

      double g_seconds = 0.0;
      if (started_) {
        g_seconds = std::chrono::duration<double>(now - last_decide_).count();
      }
      last_decide_ = now;

      if (!started_ || g_seconds >= std::chrono::duration<double>(idle_reset).count()) {
        const bool was_started = started_;
        started_ = true;
        d.idle_reset = true;
        d.reason = !was_started ? (rebase_pending_ ? "rebase" : "first") : "idle";
        rebase_pending_ = false;
        d.gap_ms = was_started ? std::max(0.0, g_seconds) * 1000.0 : 0.0;

        // An idle pause is not a cadence signal: drop its history and all old
        // reservations.  Every outstanding settlement from the previous epoch
        // is now stale.
        ++epoch_;
        pending_.clear();
        credit_bits_ = rate_bits_per_second_ / negotiated_fps_;
        gaps_.clear();
        up_confirming_ = false;
        cooldown_until_ = time_point::min();
        retry_target_ = -1;
        retry_until_ = time_point::min();
        d.credit_ratio = ratio_of_cap(credit_bits_);
        d.a_credit_kbps = clamp_target_kbps(negotiated_fps_ * credit_bits_ / 1000.0);
        d.a_cadence_kbps = base_kbps_;
        d.a_gap_kbps = base_kbps_;
        d.a_want_kbps = base_kbps_;

        const char *reset_reason = d.reason;
        if (target_kbps_ != base_kbps_) {
          return propose(d, base_kbps_, false, now, reset_reason);
        }
        return d;
      }

      d.gap_ms = std::max(0.0, g_seconds) * 1000.0;

      if (g_seconds > 0.0) {
        credit_bits_ = std::clamp(credit_bits_ + rate_bits_per_second_ * g_seconds, -cap_bits_, cap_bits_);
        gaps_.push_back(g_seconds);
        while (gaps_.size() > cadence_window) gaps_.pop_front();
      }
      // A non-positive interval adds no budget and is not allowed to make the
      // cadence estimate look faster than it is.  It is still an A_gap cap of
      // B below, so duplicate timestamps can only hold or lower the target.

      d.median_ms = median_gap_seconds() * 1000.0;
      d.a_credit_kbps = clamp_target_kbps(negotiated_fps_ * credit_bits_ / 1000.0);
      d.a_cadence_kbps = gaps_.size() >= cadence_window
                           ? clamp_target_kbps(negotiated_fps_ * base_kbps_ * median_gap_seconds())
                           : static_cast<double>(base_kbps_);
      d.a_gap_kbps = clamp_target_kbps(negotiated_fps_ * base_kbps_ * std::max(0.0, g_seconds));
      d.a_want_kbps = std::min({ d.a_credit_kbps, d.a_cadence_kbps, d.a_gap_kbps });
      d.credit_ratio = ratio_of_cap(credit_bits_);

      const int previous = target_kbps_;
      int candidate = previous;
      const char *reason = "hold";
      bool upgrade = false;

      if (d.a_gap_kbps <= base_kbps_) {
        // The negotiated cadence is back.  Do not let the 10% down tolerance
        // keep a low-framerate target for even one recovery frame.
        if (candidate > base_kbps_) {
          candidate = base_kbps_;
          reason = "base immediate";
        }
        up_confirming_ = false;
      }
      else {
        // A_want already contains A_credit: a debt deeper than 0.25 * C puts
        // A_credit below T - 0.25 * Amax <= 0.75 * T, so the down tolerance
        // (0.9 * T) has already fired.  A separate debt trigger could never
        // act first; the tolerance check alone is enough.
        if (d.a_want_kbps < target_kbps_ * (1.0 - down_tolerance)) {
          int next = std::max(base_kbps_, ladder_floor(d.a_want_kbps));
          if (next >= target_kbps_) next = ladder_below(target_kbps_);
          if (next < previous) {
            candidate = next;
            reason = "down";
          }
          up_confirming_ = false;
        }
        else if (d.a_want_kbps >= target_kbps_ * ladder_ratio &&
                 credit_bits_ >= d.a_want_kbps * 1000.0 / negotiated_fps_) {
          if (!up_confirming_) {
            up_confirming_ = true;
            up_since_ = now;
          }
          if (now - up_since_ >= up_confirm && now >= cooldown_until_) {
            const int next = ladder_floor(d.a_want_kbps);
            if (next > previous) {
              candidate = next;
              reason = "up";
              upgrade = true;
            }
          }
        }
        else {
          up_confirming_ = false;
        }
      }

      if (candidate != target_kbps_ && is_retry_blocked(candidate, now)) {
        // The encoder refused this target less than the retry cooldown ago:
        // keep the current target and say why nothing was proposed.
        d.reason = "retry blocked";
        candidate = target_kbps_;
        upgrade = false;
        up_confirming_ = false;
      }

      if (candidate != target_kbps_) {
        propose(d, candidate, upgrade, now, reason);
      }
      return d;
    }

    /**
     * @brief Report whether the dedicated encoder target entry accepted the
     *        proposal returned by the last decide().
     *
     * On success the new target becomes current (and an upward change starts
     * its cooldown).  On failure the old target stays current and the same
     * target is not proposed again until the retry cooldown has elapsed.
     */
    bool resolve_target(bool applied) {
      if (!proposed_target_) return applied;
      const int proposed = *proposed_target_;
      const bool was_upgrade = proposed_upgrade_;
      const time_point when = proposed_at_;
      proposed_target_.reset();
      proposed_upgrade_ = false;

      if (applied) {
        if (target_kbps_ != proposed) ++applied_target_changes_;
        target_kbps_ = proposed;
        if (was_upgrade) {
          cooldown_until_ = when + up_cooldown;
          up_confirming_ = false;
        }
        retry_target_ = -1;
        retry_until_ = time_point::min();
      }
      else {
        ++rejected_target_changes_;
        retry_target_ = proposed;
        retry_until_ = when + target_retry_cooldown;
        up_confirming_ = false;
      }
      return applied;
    }

    /**
     * @brief Reserve one frame's target share just before encoding it.
     *
     * The reservation is what makes a delayed NVENC output safe: the next
     * decide() cannot spend the same budget again.  Returns nullopt when the
     * controller is disabled, the frame has no decide(), or a target proposal
     * is still unresolved.
     */
    std::optional<reservation_t> reserve(std::uint64_t frame_index) {
      if (!enabled_ || !started_ || proposed_target_) return std::nullopt;
      reservation_t reservation;
      reservation.id = next_reservation_id_++;
      reservation.epoch = epoch_;
      reservation.frame_index = frame_index;
      reservation.reserved_bits = target_kbps_ * 1000.0 / negotiated_fps_;
      pending_.push_back(reservation);
      credit_bits_ = std::clamp(credit_bits_ - reservation.reserved_bits, -cap_bits_, cap_bits_);
      return reservation;
    }

    /**
     * @brief Settle a reservation with the actual encoded video bytes.
     * @return true if the token belonged to the current epoch and was pending.
     */
    bool settle(const reservation_t &reservation, std::size_t encoded_bytes) {
      auto it = find_pending(reservation);
      if (it == pending_.end()) return false;
      const double actual_bits = static_cast<double>(encoded_bytes) * 8.0;
      credit_bits_ = std::clamp(credit_bits_ + reservation.reserved_bits - actual_bits, -cap_bits_, cap_bits_);
      pending_.erase(it);
      ++settled_frames_;
      settled_bits_ += actual_bits;
      return true;
    }

    /// Settle the pending reservation for an encoder output index.
    bool settle_frame(std::uint64_t frame_index, std::size_t encoded_bytes) {
      auto it = find_pending_frame(frame_index);
      if (it == pending_.end()) return false;
      return settle(*it, encoded_bytes);
    }

    /// Return a reservation that never produced output (encoding failed).
    bool refund(const reservation_t &reservation) {
      auto it = find_pending(reservation);
      if (it == pending_.end()) return false;
      credit_bits_ = std::clamp(credit_bits_ + reservation.reserved_bits, -cap_bits_, cap_bits_);
      pending_.erase(it);
      ++refunded_frames_;
      return true;
    }

    bool refund_frame(std::uint64_t frame_index) {
      auto it = find_pending_frame(frame_index);
      if (it == pending_.end()) return false;
      return refund(*it);
    }

    /**
     * @brief Re-anchor on a new applied encoder budget and start a fresh idle
     *        reset.  The caller's global set_bitrate() has already set the
     *        encoder to that new base target, so the new current target is B.
     */
    void rebase(int new_base_kbps) {
      base_kbps_ = new_base_kbps;
      reconfigure();
      reset_state_to_base(true);
    }

    std::uint64_t settled_frames() const noexcept { return settled_frames_; }
    std::uint64_t refunded_frames() const noexcept { return refunded_frames_; }
    double settled_bits() const noexcept { return settled_bits_; }

    /// Number of target changes actually applied (not counting rejections).
    std::uint64_t applied_target_changes() const noexcept { return applied_target_changes_; }

    /// Number of target proposals the encoder refused.  A rejected proposal
    /// keeps the previous target and is retried after the retry cooldown.
    std::uint64_t rejected_target_changes() const noexcept { return rejected_target_changes_; }

    /// Read-only diagnostic view of the ladder, used by the unit tests.
    const std::vector<int> &ladder() const noexcept { return ladder_; }

  private:
    void reconfigure() {
      enabled_ = false;
      ladder_.clear();
      if (!(negotiated_fps_ >= 1.0) || base_kbps_ <= 0) {
        minimum_fps_ = 0.0;
        rate_bits_per_second_ = 0.0;
        cap_bits_ = 0.0;
        maximum_kbps_ = base_kbps_;
        return;
      }
      minimum_fps_ = std::min(configured_minimum_fps_, negotiated_fps_);
      if (!(minimum_fps_ > 0.0)) {
        minimum_fps_ = negotiated_fps_;
      }
      rate_bits_per_second_ = base_kbps_ * 1000.0;
      cap_bits_ = rate_bits_per_second_ / minimum_fps_;
      const double natural_max = base_kbps_ * negotiated_fps_ / minimum_fps_;
      maximum_kbps_ = static_cast<int>(std::floor(std::min<double>(max_encoder_kbps, natural_max)));
      maximum_kbps_ = std::max(maximum_kbps_, base_kbps_);

      ladder_.push_back(base_kbps_);
      for (int step = 1; step < 1000; ++step) {
        const double value = base_kbps_ * std::pow(ladder_ratio, step);
        if (value > static_cast<double>(maximum_kbps_) + 1e-6) break;
        int kbps = static_cast<int>(std::floor(value));
        if (kbps > maximum_kbps_) kbps = maximum_kbps_;
        if (kbps > ladder_.back()) ladder_.push_back(kbps);
      }
      enabled_ = true;
    }

    void
    reset_state_to_base(bool rebased = false) {
      started_ = false;
      rebase_pending_ = rebased;
      credit_bits_ = 0.0;
      target_kbps_ = base_kbps_;
      gaps_.clear();
      pending_.clear();
      proposed_target_.reset();
      proposed_upgrade_ = false;
      up_confirming_ = false;
      cooldown_until_ = time_point::min();
      retry_target_ = -1;
      retry_until_ = time_point::min();
      ++epoch_;
      last_decide_ = time_point {};
    }

    decision_t &propose(decision_t &d, int target, bool upgrade, time_point now, const char *reason) {
      proposed_target_ = target;
      proposed_upgrade_ = upgrade;
      proposed_at_ = now;
      d.target_changed = target != d.previous_target_kbps;
      d.proposed_target_kbps = target;
      d.upgrade = upgrade;
      d.reason = reason;
      return d;
    }

    bool is_retry_blocked(int candidate, time_point now) const {
      return retry_target_ == candidate && now < retry_until_;
    }

    double clamp_target_kbps(double kbps) const {
      return std::clamp(kbps, static_cast<double>(base_kbps_), static_cast<double>(maximum_kbps_));
    }

    double ratio_of_cap(double bits) const {
      return cap_bits_ > 0.0 ? bits / cap_bits_ : 0.0;
    }

    int ladder_floor(double kbps) const {
      for (auto it = ladder_.rbegin(); it != ladder_.rend(); ++it) {
        if (static_cast<double>(*it) <= kbps + 1e-9) return *it;
      }
      return base_kbps_;
    }

    int ladder_below(int target) const {
      for (std::size_t i = 1; i < ladder_.size(); ++i) {
        if (ladder_[i] >= target) return ladder_[i - 1];
      }
      if (ladder_.size() >= 2) return ladder_[ladder_.size() - 2];
      return base_kbps_;
    }

    double median_gap_seconds() const {
      if (gaps_.empty()) return 0.0;
      // The window is fixed and tiny (8 by default); sort it on the stack so the
      // per-frame decision does not allocate.
      std::array<double, cadence_window> copy {};
      const std::size_t count = std::min(gaps_.size(), cadence_window);
      std::copy_n(gaps_.begin(), count, copy.begin());
      std::sort(copy.begin(), copy.begin() + static_cast<std::ptrdiff_t>(count));
      const std::size_t middle = count / 2;
      if (count % 2 == 0) return (copy[middle - 1] + copy[middle]) / 2.0;
      return copy[middle];
    }

    std::deque<reservation_t>::iterator find_pending(const reservation_t &reservation) {
      if (reservation.epoch != epoch_) return pending_.end();
      for (auto it = pending_.begin(); it != pending_.end(); ++it) {
        if (it->id == reservation.id && it->epoch == reservation.epoch) return it;
      }
      return pending_.end();
    }

    std::deque<reservation_t>::iterator find_pending_frame(std::uint64_t frame_index) {
      for (auto it = pending_.begin(); it != pending_.end(); ++it) {
        if (it->epoch == epoch_ && it->frame_index == frame_index) return it;
      }
      return pending_.end();
    }

    double negotiated_fps_ = 0.0;
    double configured_minimum_fps_ = 30.0;
    double minimum_fps_ = 0.0;
    bool enabled_ = false;

    int base_kbps_ = 0;
    int maximum_kbps_ = 0;
    double rate_bits_per_second_ = 0.0;
    double cap_bits_ = 0.0;
    std::vector<int> ladder_;

    bool started_ = false;
    bool rebase_pending_ = false;
    time_point last_decide_ {};
    double credit_bits_ = 0.0;
    std::deque<double> gaps_;

    int target_kbps_ = 0;
    bool up_confirming_ = false;
    time_point up_since_ {};
    time_point cooldown_until_ = time_point::min();
    int retry_target_ = -1;
    time_point retry_until_ = time_point::min();

    std::optional<int> proposed_target_;
    bool proposed_upgrade_ = false;
    time_point proposed_at_ {};

    std::uint64_t epoch_ = 0;
    std::uint64_t next_reservation_id_ = 1;
    std::deque<reservation_t> pending_;

    std::uint64_t settled_frames_ = 0;
    std::uint64_t refunded_frames_ = 0;
    std::uint64_t applied_target_changes_ = 0;
    std::uint64_t rejected_target_changes_ = 0;
    double settled_bits_ = 0.0;
  };

}  // namespace video

/* SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */
#ifndef WOLF_CONTROLLER_UTILS_MUX_H
#define WOLF_CONTROLLER_UTILS_MUX_H

#include <algorithm>
#include <atomic>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace wolf_controller_utils {

/** A leased command source. Only activate() may run on a producer thread. */
class Input {
public:
  explicit Input(double timeout = 0.5) : timeout_(timeout), age_(timeout) {
    if (!std::isfinite(timeout) || timeout <= 0.0)
      throw std::invalid_argument("Input timeout must be finite and positive");
  }
  virtual ~Input() = default;
  virtual void pollInput() {}
  virtual void updateInput() = 0;
  virtual void resetInput() = 0;

  bool isInputActive() const { return !isTimerExpired(); }
  bool isTimerExpired() const { return age_ >= timeout_; }
  double timeout() const { return timeout_; }

  void increaseTimer(double period) {
    if (pending_.exchange(false, std::memory_order_acq_rel)) {
      age_ = 0.0;
      return;
    }
    age_ = std::isfinite(period) && period >= 0.0
        ? std::min(timeout_, age_ + period) : timeout_;
  }
  void activate() { pending_.store(true, std::memory_order_release); }
  void deactivate() {
    pending_.store(false, std::memory_order_release);
    age_ = timeout_;
  }

private:
  std::atomic<bool> pending_{false};
  double timeout_;
  double age_;
};

/** Stable priority arbitration: every source ages, including preempted inputs. */
class Mux {
public:
  void addInput(unsigned int priority, Input* input) {
    if (!input) throw std::invalid_argument("Cannot register a null input");
    inputs_.emplace_back(priority, input);
    std::stable_sort(inputs_.begin(), inputs_.end(),
      [](const auto& a, const auto& b) { return a.first < b.first; });
  }
  void clear() { inputs_.clear(); }
  void reset() {
    for (auto& entry : inputs_) {
      entry.second->deactivate();
      entry.second->resetInput();
    }
  }
  Input* selectInput(double period) {
    for (auto& entry : inputs_) {
      entry.second->pollInput();
      entry.second->increaseTimer(period);
    }
    for (auto& entry : inputs_) {
      if (entry.second->isTimerExpired()) continue;
      entry.second->updateInput();
      return entry.second;
    }
    // Apply one explicit hold after all leases expire; never replay a lower
    // priority command that was already stale while another source owned control.
    reset();
    if (!inputs_.empty()) inputs_.back().second->updateInput();
    return nullptr;
  }

private:
  std::vector<std::pair<unsigned int, Input*>> inputs_;
};
}  // namespace wolf_controller_utils
#endif

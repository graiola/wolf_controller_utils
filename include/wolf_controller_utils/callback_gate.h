/* SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <utility>

namespace wolf_controller_utils {

/** Drain callbacks before destroying their owner, even when an executor has
 * already taken a shared service/subscription from its wait set. The callback
 * captures a shared gate, enters it before touching the owner, and holds its
 * lease until it returns. Used only on executor and lifecycle threads.
 */
class CallbackGate {
 public:
  class Lease {
   public:
    Lease(const Lease&) = delete;
    Lease& operator=(const Lease&) = delete;
    Lease(Lease&& other) noexcept : gate_(std::exchange(other.gate_, nullptr)) {}
    ~Lease() {
      if (!gate_) return;
      std::lock_guard<std::mutex> lock(gate_->mutex_);
      if (--gate_->in_flight_ == 0) gate_->drained_.notify_all();
    }
    explicit operator bool() const noexcept { return gate_ != nullptr; }

   private:
    friend class CallbackGate;
    explicit Lease(CallbackGate* gate) : gate_(gate) {}
    CallbackGate* gate_;
  };

  Lease enter() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) return Lease(nullptr);
    ++in_flight_;
    return Lease(this);
  }

  void close() {
    std::unique_lock<std::mutex> lock(mutex_);
    closed_ = true;
    drained_.wait(lock, [this] { return in_flight_ == 0; });
  }

 private:
  std::mutex mutex_;
  std::condition_variable drained_;
  std::size_t in_flight_{0};
  bool closed_{false};
};

}  // namespace wolf_controller_utils

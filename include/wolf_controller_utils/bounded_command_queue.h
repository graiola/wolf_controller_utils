/* SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */
#pragma once

#include <array>
#include <cstddef>
#include <mutex>
#include <type_traits>

namespace wolf_controller_utils {

/** Fixed-capacity FIFO from callbacks to the control thread.
 * push() rejects a full queue; tryPop() returns false if the queue is empty or the lock is busy.
 * clear() and push() may block and belong outside the real-time update path.
 */
template<class Command, std::size_t Capacity = 32>
class BoundedCommandQueue {
  static_assert(Capacity > 0);
  static_assert(std::is_trivially_copyable_v<Command>);
public:
  bool push(const Command& command) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (size_ == Capacity) return false;
    entries_[(head_ + size_) % Capacity] = command;
    ++size_;
    return true;
  }
  bool tryPop(Command& command) {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock() || size_ == 0) return false;
    command = entries_[head_];
    head_ = (head_ + 1) % Capacity;
    --size_;
    return true;
  }
  void clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    head_ = 0;
    size_ = 0;
  }
private:
  std::mutex mutex_;
  std::array<Command, Capacity> entries_{};
  std::size_t head_{0};
  std::size_t size_{0};
};
}  // namespace wolf_controller_utils

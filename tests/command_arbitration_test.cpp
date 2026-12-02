// SPDX-License-Identifier: MIT
#include <wolf_controller_utils/mux.h>
#include <wolf_controller_utils/bounded_command_queue.h>
#include <wolf_controller_utils/callback_gate.h>

#include <atomic>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <future>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
struct Source : wolf_controller_utils::Input {
  int output{0};
  int command{0};
  void updateInput() override { output = command; }
  void resetInput() override { command = 0; }
  void send(int value) { command = value; activate(); }
};
}

int main() {
  Source navigation, manual;
  wolf_controller_utils::Mux mux;
  mux.addInput(2, &navigation);
  mux.addInput(0, &manual);
  require(mux.selectInput(0.01) == nullptr, "An unreceived input owned control");
  navigation.send(10);
  require(mux.selectInput(0.01) == &navigation, "Navigation command was not selected");
  manual.send(0);
  require(mux.selectInput(0.01) == &manual && manual.output == 0,
          "A zero priority command failed to preempt navigation");
  for (int i = 0; i < 10; ++i) {
    manual.send(0);
    require(mux.selectInput(0.1) == &manual, "Priority lease was lost");
  }
  require(mux.selectInput(0.6) == nullptr,
          "A stale lower-priority command replayed after manual control expired");
  require(navigation.output == 0, "Expired commands did not apply hold");
  navigation.send(4);
  require(mux.selectInput(0.01) == &navigation, "Fresh navigation could not reacquire control");
  mux.reset();
  require(mux.selectInput(0.01) == nullptr, "Reset retained a pre-lifecycle command");
  require(mux.selectInput(std::numeric_limits<double>::quiet_NaN()) == nullptr,
          "Invalid elapsed time renewed a command");

  wolf_controller_utils::BoundedCommandQueue<int, 3> queue;
  require(queue.push(1) && queue.push(2) && queue.push(3), "Queue rejected available capacity");
  require(!queue.push(4), "Queue overwrote an admitted command");
  int value = 0;
  for (int expected = 1; expected <= 3; ++expected)
    require(queue.tryPop(value) && value == expected, "Queue lost FIFO order");
  require(!queue.tryPop(value), "Empty queue returned a command");
  queue.push(9);
  queue.clear();
  require(!queue.tryPop(value), "Lifecycle clear retained a command");

  constexpr int count = 10000;
  std::atomic<bool> done{false};
  std::thread producer([&] {
    for (int i = 0; i < count; ++i) {
      while (!queue.push(i)) std::this_thread::yield();
    }
    done.store(true, std::memory_order_release);
  });
  int consumed = 0;
  while (consumed < count) {
    if (!queue.tryPop(value)) { std::this_thread::yield(); continue; }
    require(value == consumed++, "Concurrent transport changed command ordering");
  }
  producer.join();
  require(done.load(std::memory_order_acquire), "Producer did not finish");

  wolf_controller_utils::CallbackGate gate;
  std::promise<void> entered, release;
  auto may_return = release.get_future();
  std::thread callback([&] {
    auto lease = gate.enter();
    require(static_cast<bool>(lease), "A live callback could not enter");
    entered.set_value();
    may_return.wait();
  });
  entered.get_future().wait();
  auto close = std::async(std::launch::async, [&] { gate.close(); });
  require(close.wait_for(std::chrono::milliseconds(20)) == std::future_status::timeout,
          "Cleanup returned while a callback still held its owner");
  release.set_value();
  callback.join();
  close.get();
  require(!gate.enter(), "A queued callback entered after owner cleanup");
  std::cout << "Command arbitration, bounded queue, callback lifetime and concurrent delivery passed\n";
}

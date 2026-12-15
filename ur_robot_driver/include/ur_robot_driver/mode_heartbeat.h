// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>

namespace ur_driver
{
// One per publisher. Only the RT read loop touches the schedule and mode.
class ModeHeartbeat
{
public:
  template <typename Publisher>
  void publish(Publisher& publisher, int32_t mode, std::chrono::steady_clock::time_point now)
  {
    if (!pending_ && mode == last_mode_ && now < next_)
      return;

    if (!publisher.trylock())
    {
      pending_ = true;
      misses_.fetch_add(1, std::memory_order_relaxed);
      return;
    }

    publisher.msg_.mode = mode;
    publisher.unlockAndPublish();
    pending_ = false;
    last_mode_ = mode;
    // Allow for a missed delivery within the two-second freshness window.
    next_ = now + std::chrono::milliseconds(500);
  }

  unsigned int takeMisses()
  {
    return misses_.exchange(0, std::memory_order_relaxed);
  }

private:
  static_assert(ATOMIC_INT_LOCK_FREE == 2, "Mode heartbeat counters must be lock-free");
  std::atomic<unsigned int> misses_{ 0 };
  std::chrono::steady_clock::time_point next_{};
  int32_t last_mode_ = 0;
  bool pending_ = true;
};
}  // namespace ur_driver

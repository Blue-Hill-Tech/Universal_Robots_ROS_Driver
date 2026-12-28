// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>

namespace ur_driver
{
class PacketRead
{
public:
  enum Result { FRESH, EMPTY, TIMEOUT, RESTART };

  using Clock = std::chrono::steady_clock;

  Result observe(bool fresh, bool non_blocking, Clock::time_point now = Clock::now())
  {
    using std::chrono::milliseconds;
    const auto restart_interval = milliseconds(5200);
    if (!started_)
    {
      started_ = true;
      last_packet_ = now;
      restart_after_ = now + restart_interval;
    }
    const auto gap = now - last_packet_;
    if (fresh)
    {
      last_packet_ = now;
      misses_ = 0;
      restart_after_ = now + restart_interval;
      return gap >= milliseconds(100) ? TIMEOUT : FRESH;
    }
    if (non_blocking && gap < milliseconds(100))
      return EMPTY;

    // Guard against rapid empty reads. If the external restart request
    // fails and this process is still polling, allow one retry per interval.
    if (!non_blocking && ++misses_ < 52)
      return TIMEOUT;
    if (now >= restart_after_)
    {
      restart_after_ = now + restart_interval;
      misses_ = 0;
      return RESTART;
    }
    return TIMEOUT;
  }

private:
  Clock::time_point last_packet_{};
  bool started_ = false;
  Clock::time_point restart_after_{};
  unsigned misses_ = 0;
};
}  // namespace ur_driver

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
    if (!started_)
    {
      started_ = true;
      last_packet_ = now;
    }
    const auto gap = now - last_packet_;
    if (fresh)
    {
      last_packet_ = now;
      misses_ = 0;
      restarted_ = false;
      return gap >= milliseconds(100) ? TIMEOUT : FRESH;
    }
    if (non_blocking && gap < milliseconds(100))
      return EMPTY;

    // A blocking read waits up to 100 ms. Empty nonblocking polls are
    // unbounded in number, so use elapsed time for those instead.
    if (!restarted_ && (non_blocking ? gap >= milliseconds(5200) : ++misses_ >= 52))
    {
      restarted_ = true;
      return RESTART;
    }
    return TIMEOUT;
  }

private:
  Clock::time_point last_packet_{};
  bool started_ = false;
  bool restarted_ = false;
  unsigned misses_ = 0;
};
}  // namespace ur_driver

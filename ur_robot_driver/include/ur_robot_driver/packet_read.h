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
    if (non_blocking)
    {
      // Empty polls are normal. Apply the blocking read's 100 ms bound
      // even when no poll ran between the last sample and reconnection.
      const bool stale = now - last_packet_ >= std::chrono::milliseconds(100);
      if (fresh)
        last_packet_ = now;
      if (stale)
        return TIMEOUT;
      return fresh ? FRESH : EMPTY;
    }
    if (fresh)
    {
      misses_ = 0;
      return FRESH;
    }
    // Preserve the existing 52-read (about 5.2 s) restart threshold per outage.
    return ++misses_ >= 52 ? RESTART : TIMEOUT;
  }

private:
  Clock::time_point last_packet_ = Clock::now();
  unsigned misses_ = 0;
};
}  // namespace ur_driver

// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <ur_robot_driver/packet_read.h>

using ur_driver::PacketRead;

TEST(PacketReadTest, SuccessfulPacketsSeparateOutages)
{
  PacketRead read;
  for (int episode = 0; episode < 100; ++episode)
  {
    for (int i = 0; i < 3; ++i)
      EXPECT_EQ(PacketRead::TIMEOUT, read.observe(false, false));
    EXPECT_EQ(PacketRead::FRESH, read.observe(true, false));
  }
}

TEST(PacketReadTest, BlockingRestartRequiresElapsedTimeAndConsecutiveMisses)
{
  using std::chrono::milliseconds;
  PacketRead read;
  const auto start = PacketRead::Clock::now();
  EXPECT_EQ(PacketRead::FRESH, read.observe(true, false, start));
  for (int i = 1; i <= 52; ++i)
    EXPECT_EQ(PacketRead::TIMEOUT, read.observe(false, false, start + milliseconds(i)));
  EXPECT_EQ(PacketRead::RESTART, read.observe(false, false, start + milliseconds(5200)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(true, false, start + milliseconds(5201)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(false, false, start + milliseconds(11000)));
}

TEST(PacketReadTest, FailedRestartRetriesOnlyAfterAnotherFullInterval)
{
  using std::chrono::milliseconds;
  for (bool non_blocking : { false, true })
  {
    PacketRead read;
    const auto start = PacketRead::Clock::now();
    EXPECT_EQ(PacketRead::FRESH, read.observe(true, non_blocking, start));
    for (int i = 1; i <= 104; ++i)
    {
      const auto expected = i % 52 == 0 ? PacketRead::RESTART : PacketRead::TIMEOUT;
      EXPECT_EQ(expected, read.observe(false, non_blocking, start + milliseconds(100 * i)));
    }
    EXPECT_EQ(PacketRead::TIMEOUT, read.observe(true, non_blocking, start + milliseconds(10401)));
    EXPECT_EQ(PacketRead::FRESH, read.observe(true, non_blocking, start + milliseconds(10403)));
  }
}

TEST(PacketReadTest, EmptyPollsAreBoundedByElapsedTime)
{
  using std::chrono::milliseconds;
  PacketRead read;
  const auto start = PacketRead::Clock::now();
  EXPECT_EQ(PacketRead::FRESH, read.observe(true, true, start));
  for (int i = 0; i < 1000; ++i)
    EXPECT_EQ(PacketRead::EMPTY, read.observe(false, true, start + milliseconds(10)));
  EXPECT_EQ(PacketRead::FRESH, read.observe(true, true, start + milliseconds(20)));
  EXPECT_EQ(PacketRead::EMPTY, read.observe(false, true, start + milliseconds(119)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(false, true, start + milliseconds(120)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(true, true, start + milliseconds(125)));
  EXPECT_EQ(PacketRead::FRESH, read.observe(true, true, start + milliseconds(127)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(true, true, start + milliseconds(300)));
}

TEST(PacketReadTest, NonBlockingRestartIsRateLimitedAndStartsAtFirstRead)
{
  using std::chrono::milliseconds;
  PacketRead read;
  const auto start = PacketRead::Clock::now() + milliseconds(9000);
  EXPECT_EQ(PacketRead::FRESH, read.observe(true, true, start));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(false, true, start + milliseconds(100)));
  EXPECT_EQ(PacketRead::RESTART, read.observe(false, true, start + milliseconds(5200)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(false, true, start + milliseconds(5300)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(true, true, start + milliseconds(5500)));
  EXPECT_EQ(PacketRead::RESTART, read.observe(false, true, start + milliseconds(10700)));
}

TEST(PacketReadTest, DetectsLongGapEvenWhenBlockingReadEventuallySucceeds)
{
  PacketRead read;
  const auto start = PacketRead::Clock::now();
  EXPECT_EQ(PacketRead::FRESH, read.observe(true, false, start));
  EXPECT_EQ(PacketRead::FRESH, read.observe(true, false, start + std::chrono::milliseconds(24)));
  EXPECT_EQ(PacketRead::TIMEOUT, read.observe(true, false, start + std::chrono::milliseconds(124)));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

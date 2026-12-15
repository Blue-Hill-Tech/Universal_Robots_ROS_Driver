// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <ur_robot_driver/mode_heartbeat.h>

namespace
{
using ur_driver::ModeHeartbeat;
using std::chrono::milliseconds;

struct Publisher
{
  struct
  {
    int8_t mode = 0;
  } msg_;
  bool busy = false;
  int attempts = 0;
  int sent = 0;

  bool trylock()
  {
    ++attempts;
    return !busy;
  }

  void unlockAndPublish()
  {
    ++sent;
  }
};

const auto start = std::chrono::steady_clock::time_point{};

TEST(ModeHeartbeat, FirstPacketAndChangesAreImmediate)
{
  ModeHeartbeat heartbeat;
  Publisher pub;
  heartbeat.publish(pub, 0, start);
  ASSERT_EQ(1, pub.sent);
  heartbeat.publish(pub, 0, start + milliseconds(499));
  EXPECT_EQ(1, pub.attempts);
  heartbeat.publish(pub, 0, start + milliseconds(500));
  EXPECT_EQ(2, pub.sent);
  heartbeat.publish(pub, -1, start + milliseconds(502));
  EXPECT_EQ(3, pub.sent);
  EXPECT_EQ(-1, pub.msg_.mode);
  EXPECT_EQ(0u, heartbeat.takeMisses());
}

TEST(ModeHeartbeat, BusyPublisherRetriesWithoutFloodingItsPeer)
{
  ModeHeartbeat robot, safety;
  Publisher mode_pub, safety_pub;
  for (int ms = 0; ms <= 504; ms += 2)
  {
    mode_pub.busy = ms == 500 || ms == 502;
    robot.publish(mode_pub, 7, start + milliseconds(ms));
    safety.publish(safety_pub, 1, start + milliseconds(ms));
  }
  EXPECT_EQ(4, mode_pub.attempts);
  EXPECT_EQ(2, mode_pub.sent);
  EXPECT_EQ(2, safety_pub.attempts);
  EXPECT_EQ(2, safety_pub.sent);
  EXPECT_EQ(2u, robot.takeMisses());
  EXPECT_EQ(0u, robot.takeMisses());
  EXPECT_EQ(0u, safety.takeMisses());
  robot.publish(mode_pub, 7, start + milliseconds(1000));
  safety.publish(safety_pub, 1, start + milliseconds(1000));
  EXPECT_EQ(2, mode_pub.sent);
  EXPECT_EQ(3, safety_pub.sent);
}

TEST(ModeHeartbeat, ContendedChangeRetriesWithCurrentSample)
{
  ModeHeartbeat heartbeat;
  Publisher pub;
  heartbeat.publish(pub, 1, start);
  pub.busy = true;
  heartbeat.publish(pub, 3, start + milliseconds(2));
  EXPECT_EQ(1, pub.msg_.mode);
  pub.busy = false;
  heartbeat.publish(pub, 4, start + milliseconds(4));
  EXPECT_EQ(4, pub.msg_.mode);
  EXPECT_EQ(2, pub.sent);
  EXPECT_EQ(1u, heartbeat.takeMisses());
}

TEST(ModeHeartbeat, RetriesFirstSampleAndDoesNotShareDeadlines)
{
  ModeHeartbeat first, second;
  Publisher pub;
  pub.busy = true;
  first.publish(pub, 0, start);
  EXPECT_EQ(0, pub.sent);
  pub.busy = false;
  first.publish(pub, 0, start + milliseconds(2));
  second.publish(pub, 0, start + milliseconds(2));
  EXPECT_EQ(2, pub.sent);
  EXPECT_EQ(1u, first.takeMisses());
  EXPECT_EQ(0u, second.takeMisses());
}
}  // namespace

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

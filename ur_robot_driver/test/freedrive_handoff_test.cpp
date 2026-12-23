// SPDX-License-Identifier: Apache-2.0
#include <ur_robot_driver/freedrive_handoff.h>
#include <gtest/gtest.h>
#include <algorithm>
#include <future>
#include <vector>

namespace
{
using ur_driver::FreedriveHandoff;
using namespace std::chrono;

struct Writer
{
  enum Frame { START, STOP, KEEPALIVE, SERVO };
  FreedriveHandoff handoff;
  std::vector<Frame> frames;
  int measured = 0;
  int target = 0;

  void tick(bool send_ok = true)
  {
    if (handoff.resetForExit())
      target = measured;
    if (!handoff.dispatch([&](bool enable) {
          frames.push_back(enable ? START : STOP);
          return send_ok;
        }))
      frames.push_back(handoff.allowsMotion() ? SERVO : KEEPALIVE);
  }

  bool transfer(bool enable, bool send_ok, bool report_ok)
  {
    const auto first = frames.size();
    bool reported = false;
    auto result = std::async(std::launch::async, [&] {
      return handoff.request(enable, [&](bool target) {
        EXPECT_EQ(enable, target);
        reported = true;
        return report_ok;
      });
    });
    while (result.wait_for(milliseconds(1)) != std::future_status::ready)
      tick(send_ok);
    const bool accepted = result.get();
    const bool dispatched = std::find(frames.begin() + first, frames.end(), enable ? START : STOP) != frames.end();
    EXPECT_EQ(send_ok && dispatched, reported);
    return accepted;
  }
};

TEST(FreedriveHandoffTest, NoLateServoWhileServiceCallbackIsDescheduled)
{
  Writer w;
  w.tick();
  std::promise<void> resume;
  auto suspended = resume.get_future();
  auto service = std::async(std::launch::async, [&] {
    return w.handoff.request(true, [&](bool) {
      suspended.wait();
      return true;
    });
  });
  const auto deadline = steady_clock::now() + seconds(1);
  while (steady_clock::now() < deadline && w.frames.back() != Writer::START)
  {
    w.tick();
    std::this_thread::sleep_for(milliseconds(1));
  }
  const auto start = w.frames.size() - 1;
  EXPECT_EQ(Writer::START, w.frames[start]);
  EXPECT_FALSE(w.handoff.request(false, [](bool) { return true; }));
  EXPECT_FALSE(w.handoff.forward([] { return true; }));
  for (int i = 0; i < 100; ++i)
    w.tick();
  resume.set_value();
  EXPECT_TRUE(service.get());
  for (auto i = start + 1; i < w.frames.size(); ++i)
    EXPECT_EQ(Writer::KEEPALIVE, w.frames[i]);
  EXPECT_TRUE(w.transfer(false, true, true));
  w.tick();
  EXPECT_EQ(Writer::SERVO, w.frames.back());
}

TEST(FreedriveHandoffTest, ExitResetsFromLatestMeasurementAfterDelayedOutput)
{
  Writer w;
  ASSERT_TRUE(w.transfer(true, true, true));
  std::promise<void> release;
  auto ready = release.get_future();
  auto service = std::async(std::launch::async, [&] {
    return w.handoff.request(false, [&](bool) {
      ready.wait();
      return true;
    });
  });
  const auto deadline = steady_clock::now() + seconds(1);
  while (steady_clock::now() < deadline && w.frames.back() != Writer::STOP)
  {
    w.tick();
    std::this_thread::sleep_for(milliseconds(1));
  }
  EXPECT_EQ(Writer::STOP, w.frames.back());
  for (int i = 0; i < 100; ++i)
  {
    ++w.measured;
    w.tick();
    EXPECT_EQ(Writer::KEEPALIVE, w.frames.back());
  }
  release.set_value();
  ASSERT_TRUE(service.get());
  EXPECT_FALSE(w.handoff.allowsMotion());
  ++w.measured;
  w.tick();
  EXPECT_EQ(Writer::SERVO, w.frames.back());
  EXPECT_EQ(w.measured, w.target);
  EXPECT_FALSE(w.handoff.resetForExit());
}

TEST(FreedriveHandoffTest, UncertainTransitionsBlockMotionUntilExplicitSuccessfulExit)
{
  Writer w;
  EXPECT_FALSE(w.transfer(true, false, true));
  EXPECT_FALSE(w.handoff.active());
  EXPECT_FALSE(w.handoff.allowsMotion());
  EXPECT_TRUE(w.transfer(true, true, true));
  EXPECT_TRUE(w.handoff.active());
  EXPECT_FALSE(w.handoff.forward([] { return true; }));
  EXPECT_FALSE(w.transfer(false, false, true));
  w.tick();
  EXPECT_EQ(Writer::KEEPALIVE, w.frames.back());
  EXPECT_FALSE(w.transfer(false, true, false));
  EXPECT_FALSE(w.handoff.allowsMotion());
  EXPECT_TRUE(w.transfer(false, true, true));
  w.tick();
  EXPECT_TRUE(w.handoff.allowsMotion());
  EXPECT_TRUE(w.handoff.forward([] { return true; }));
}

TEST(FreedriveHandoffTest, ActiveTrajectoryRetainsCancellationUntilItsResult)
{
  Writer w;
  ASSERT_TRUE(w.handoff.forward([] { return true; }));
  // A pending switch must not take the slot needed by a trajectory cancel.
  EXPECT_FALSE(w.transfer(true, true, true));
  EXPECT_TRUE(w.handoff.allowsMotion());
  EXPECT_FALSE(w.handoff.forward([] { return false; }, true));
  EXPECT_FALSE(w.transfer(true, true, true));
  EXPECT_TRUE(w.handoff.forward([&] {
    w.handoff.trajectoryDone();
    EXPECT_FALSE(w.handoff.forward([] { return true; }));
    return true;
  }, true));
  EXPECT_FALSE(w.handoff.forward([] { return false; }));
  EXPECT_TRUE(w.handoff.forward([] { return true; }));
  w.handoff.trajectoryDone();
  EXPECT_TRUE(w.transfer(true, true, true));
}

TEST(FreedriveHandoffTest, AClaimedSwitchCannotTimeOutAndRaceAnotherRequest)
{
  Writer w;
  auto result = std::async(std::launch::async, [&] {
    return w.handoff.request(true, [](bool) { return true; });
  });
  bool claimed = false;
  while (result.wait_for(milliseconds(1)) != std::future_status::ready)
  {
    if (w.handoff.dispatch([&](bool enable) {
          std::this_thread::sleep_for(milliseconds(120));
          w.handoff.cancelPending();
          EXPECT_FALSE(w.handoff.request(false, [](bool) { return true; }));
          return enable;
        }))
      claimed = true;
  }
  EXPECT_TRUE(claimed);
  EXPECT_TRUE(result.get());
  EXPECT_TRUE(w.handoff.active());
}

TEST(FreedriveHandoffTest, InitialReverseConnectionMayTakeLongerThanOneHundredMilliseconds)
{
  Writer w;
  auto result = std::async(std::launch::async, [&] {
    return w.handoff.request(false, [](bool enabled) { return !enabled; }, false);
  });
  std::this_thread::sleep_for(milliseconds(150));
  while (result.wait_for(milliseconds(1)) != std::future_status::ready)
    w.tick();
  ASSERT_TRUE(result.get());
  ASSERT_FALSE(w.frames.empty());
  EXPECT_EQ(Writer::STOP, w.frames.front());
  EXPECT_EQ(1, std::count(w.frames.begin(), w.frames.end(), Writer::STOP));

  EXPECT_FALSE(w.handoff.request(false, [](bool) { return true; }, false));
  w.tick();
  EXPECT_EQ(Writer::KEEPALIVE, w.frames.back());
  EXPECT_EQ(1, std::count(w.frames.begin(), w.frames.end(), Writer::STOP));
}

TEST(FreedriveHandoffTest, AnExpiredOrCancelledRequestCannotReachTheNextProgram)
{
  Writer w;
  EXPECT_FALSE(w.handoff.request(true, [](bool) { return true; }));
  w.tick();
  EXPECT_EQ(Writer::SERVO, w.frames.back());
  auto result = std::async(std::launch::async, [&] {
    return w.handoff.request(true, [](bool) { return true; });
  });
  while (result.wait_for(milliseconds(1)) != std::future_status::ready)
    w.handoff.cancelPending();
  EXPECT_FALSE(result.get());
  w.tick();
  EXPECT_EQ(Writer::SERVO, w.frames.back());
}
}  // namespace

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

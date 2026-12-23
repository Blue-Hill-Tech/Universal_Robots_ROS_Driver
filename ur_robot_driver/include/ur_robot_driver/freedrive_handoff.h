// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <chrono>
#include <thread>

namespace ur_driver
{
// Only the control loop sends FreeDrive and cyclic motion frames. The ROS
// service waits for its own result without blocking the real-time writer.
class FreedriveHandoff
{
public:
  template <class Report>
  bool request(bool enable, Report report)
  {
    auto expected = State::IDLE;
    const auto request = enable ? State::ENTER : State::EXIT;
    if (!state_.compare_exchange_strong(expected, request))
      return false;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (true)
    {
      const auto state = state_.load();
      if (state == State::SENT || state == State::FAILED)
      {
        const bool success = state == State::SENT && report(enable);
        if (success)
          mode_ = enable ? Mode::FREEDRIVE : Mode::RESET_REQUIRED;
        state_ = State::IDLE;
        return success;
      }
      // Never time out a claimed packet and then report failure while it is being sent.
      if (state == request && std::chrono::steady_clock::now() >= deadline)
      {
        expected = request;
        if (state_.compare_exchange_strong(expected, State::IDLE))
          return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void cancelPending()
  {
    auto state = state_.load();
    if (state == State::ENTER || state == State::EXIT)
      state_.compare_exchange_strong(state, State::FAILED);
  }

  // A claimed request consumes this entire write cycle, including failed sends.
  template <class Send>
  bool dispatch(Send send)
  {
    auto state = state_.load();
    if (state != State::ENTER && state != State::EXIT)
      return false;
    if (!state_.compare_exchange_strong(state, State::WRITING))
      return false;
    const bool enable = state == State::ENTER;
    // Suppress targets until the reverse frame and output request have both succeeded.
    mode_ = Mode::UNKNOWN;
    const bool sent = send(enable);
    state_ = sent ? State::SENT : State::FAILED;
    return true;
  }

  // A forwarded trajectory owns the reverse channel until its result arrives.
  // FreeDrive must not take the slot needed to cancel an active goal.
  template <class Send>
  bool forward(Send send, bool cancel = false)
  {
    auto expected = cancel ? State::TRAJECTORY : State::IDLE;
    if (!state_.compare_exchange_strong(expected, State::FORWARDING))
      return false;
    const bool sent = allowsMotion() && send();
    expected = State::FORWARDING;
    if (!state_.compare_exchange_strong(expected, (sent || cancel) ? State::TRAJECTORY : State::IDLE))
      state_ = State::IDLE;  // The result or disconnect arrived during the write.
    return sent;
  }

  void trajectoryDone()
  {
    auto state = state_.load();
    while (state == State::TRAJECTORY || state == State::FORWARDING)
    {
      if (state_.compare_exchange_strong(state, state == State::TRAJECTORY ? State::IDLE : State::DONE))
        return;
    }
  }

  // Called only by the control loop, immediately before updating controllers
  // with fresh feedback. A late service reply cannot enable a target mid-cycle.
  bool resetForExit()
  {
    if (mode_ != Mode::RESET_REQUIRED)
      return false;
    mode_ = Mode::CONTROL;
    return true;
  }

  bool active() const { return mode_ == Mode::FREEDRIVE; }
  bool allowsMotion() const { return mode_ == Mode::CONTROL; }

private:
  enum class State { IDLE, ENTER, EXIT, WRITING, SENT, FAILED, FORWARDING, TRAJECTORY, DONE };
  enum class Mode { CONTROL, FREEDRIVE, UNKNOWN, RESET_REQUIRED };
  std::atomic<State> state_{ State::IDLE };
  std::atomic<Mode> mode_{ Mode::CONTROL };
};
}  // namespace ur_driver

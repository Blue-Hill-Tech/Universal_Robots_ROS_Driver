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
  bool request(bool enable, Report report, bool program_running = true)
  {
    const auto start = std::chrono::steady_clock::now();
    auto expected = State::IDLE;
    const auto request = enable ? State::ENTER : State::EXIT;
    if (!state_.compare_exchange_strong(expected, State::RESERVING))
      return false;

    // If the link returns between application retries, do not emit a target
    // before the caller has established a known mode on this program.
    if (!program_running)
      mode_ = Mode::UNKNOWN;

    // Keep the previous three 100 ms retries as one wait for a slow reverse link.
    // Only a fresh PLAYING cycle can claim the request. Never repeat a sent frame.
    deadline_ = start + std::chrono::milliseconds(program_running ? 100 : 300);
    expected = State::RESERVING;
    if (!state_.compare_exchange_strong(expected, request))
    {
      state_ = State::IDLE;  // Cancelled while preparing the request.
      return false;
    }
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
      if (state == request && std::chrono::steady_clock::now() >= deadline_)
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
    while (state == State::RESERVING || state == State::ENTER || state == State::EXIT)
      if (state_.compare_exchange_strong(state, State::FAILED))
        return;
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
    // Enforce expiry here too if the service thread has been descheduled.
    if (std::chrono::steady_clock::now() >= deadline_)
    {
      state_ = State::FAILED;
      return false;
    }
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
    auto expected = Mode::RESET_REQUIRED;
    return mode_.compare_exchange_strong(expected, Mode::CONTROL);
  }

  bool active() const { return mode_ == Mode::FREEDRIVE; }
  bool allowsMotion() const { return mode_ == Mode::CONTROL; }

private:
  enum class State { IDLE, RESERVING, ENTER, EXIT, WRITING, SENT, FAILED, FORWARDING, TRAJECTORY, DONE };
  enum class Mode { CONTROL, FREEDRIVE, UNKNOWN, RESET_REQUIRED };
  std::chrono::steady_clock::time_point deadline_;  // Published by ENTER/EXIT, read only by the owner.
  std::atomic<State> state_{ State::IDLE };
  std::atomic<Mode> mode_{ Mode::CONTROL };
};
}  // namespace ur_driver

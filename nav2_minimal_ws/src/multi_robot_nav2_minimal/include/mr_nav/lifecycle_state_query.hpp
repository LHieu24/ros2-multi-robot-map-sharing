// Copyright 2026 multi_robot_nav2_minimal contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef MR_NAV__LIFECYCLE_STATE_QUERY_HPP_
#define MR_NAV__LIFECYCLE_STATE_QUERY_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>

namespace mr_nav
{
// GetState is read-only and may be repeated after a missing DDS response.
// ChangeState is deliberately outside this helper and is never replayed.
template<typename Query, typename KeepRunning, typename Report>
uint8_t query_lifecycle_state(
  Query query, double budget_seconds, KeepRunning keep_running, Report report)
{
  if (!std::isfinite(budget_seconds) || budget_seconds <= 0.0 || budget_seconds > 300.0) {
    throw std::invalid_argument("Lifecycle state query budget must be in (0, 300]");
  }
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + std::chrono::duration<double>(budget_seconds);
  while (keep_running()) {
    const double remaining = std::chrono::duration<double>(deadline - Clock::now()).count();
    if (remaining <= 0.0) {
      throw std::runtime_error("Lifecycle GetState retry budget exhausted");
    }
    // Nav2's client accepts whole seconds. Check the retry budget between
    // attempts; its separate service-discovery and response waits can extend
    // the final attempt. The launch guard also bounds the complete startup.
    const auto timeout = std::chrono::seconds(
      std::max(1, static_cast<int>(std::ceil(std::min(2.0, remaining)))));
    try {
      return query(timeout);
    } catch (const std::runtime_error & error) {
      if (!keep_running() || Clock::now() >= deadline) {
        throw;
      }
      report(std::string(error.what()));
      // Avoid busy spinning if DDS rejects a request immediately.
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  throw std::runtime_error("Lifecycle state query interrupted by shutdown");
}
}  // namespace mr_nav

#endif  // MR_NAV__LIFECYCLE_STATE_QUERY_HPP_

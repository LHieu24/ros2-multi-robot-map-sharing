#include <gtest/gtest.h>
#include "mr_nav/lifecycle_state_query.hpp"

TEST(LifecycleStateQuery, RetriesMissingResponsesThenReturnsObservedState)
{
  int queries = 0;
  int warnings = 0;
  const auto state = mr_nav::query_lifecycle_state(
    [&](std::chrono::seconds timeout) -> uint8_t {
      EXPECT_EQ(timeout.count(), 2);
      if (++queries < 3) {
        throw std::runtime_error("get_state service client: async_send_request failed");
      }
      return 2;
    }, 5.0, [] {return true;}, [&](const std::string &) {++warnings;});
  EXPECT_EQ(state, 2);
  EXPECT_EQ(queries, 3);
  EXPECT_EQ(warnings, 2);
}

TEST(LifecycleStateQuery, PersistentFailureIsBoundedAndCannotCertifyReadiness)
{
  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(mr_nav::query_lifecycle_state(
    [](std::chrono::seconds) -> uint8_t {throw std::runtime_error("no reply");},
    0.02, [] {return true;}, [](const std::string &) {}), std::runtime_error);
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), 0.5);
}

TEST(LifecycleStateQuery, WrongStateIsReturnedWithoutInventingExpectedState)
{
  int queries = 0;
  EXPECT_EQ(mr_nav::query_lifecycle_state(
    [&](std::chrono::seconds) -> uint8_t {++queries; return 1;},
    5.0, [] {return true;}, [](const std::string &) {}), 1);
  EXPECT_EQ(queries, 1);
}

TEST(LifecycleStateQuery, ShutdownAndInvalidBudgetsFailWithoutQuerying)
{
  int queries = 0;
  auto query = [&](std::chrono::seconds) -> uint8_t {++queries; return 3;};
  EXPECT_THROW(mr_nav::query_lifecycle_state(
    query, 5.0, [] {return false;}, [](const std::string &) {}), std::runtime_error);
  EXPECT_THROW(mr_nav::query_lifecycle_state(
    query, 0.0, [] {return true;}, [](const std::string &) {}), std::invalid_argument);
  EXPECT_EQ(queries, 0);
}

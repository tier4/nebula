// Copyright 2026 TIER IV, Inc.

#include <nebula_core_ros/agnocast_wrapper/runtime.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace nebula::agnocast_wrapper
{

// Without Agnocast support, the runtime functions are plain rclcpp ones. The cases run in a single
// test because they share the global context.
TEST(TestAgnocastRuntime, InitOkAndShutdown)
{
  EXPECT_FALSE(use_agnocast());
  EXPECT_FALSE(ok());

  const char * argv[] = {"prog", "--ros-args", "-p", "a:=1", "--", "user_arg", "--other"};
  // The ROS arguments are removed and the others are returned, including the program name
  const auto remaining = init(7, argv);
  EXPECT_EQ(remaining, (std::vector<std::string>{"prog", "user_arg", "--other"}));
  EXPECT_TRUE(ok());
  EXPECT_TRUE(rclcpp::ok());

  shutdown();
  EXPECT_FALSE(ok());
  EXPECT_FALSE(rclcpp::ok());
  // A second shutdown is harmless
  EXPECT_NO_THROW(shutdown());

  // The agnocast-only flag has no effect without Agnocast support
  const char * argv2[] = {"prog"};
  const auto again = init(1, argv2, true);
  EXPECT_EQ(again, (std::vector<std::string>{"prog"}));
  EXPECT_TRUE(ok());
  shutdown();
  EXPECT_FALSE(ok());
}

}  // namespace nebula::agnocast_wrapper

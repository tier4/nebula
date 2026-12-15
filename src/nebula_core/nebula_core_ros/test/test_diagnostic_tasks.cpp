// Copyright 2026 TIER IV, Inc.

#include <diagnostic_updater/diagnostic_status_wrapper.hpp>
#include <nebula_core_ros/diagnostics/hysteresis_state_machine.hpp>
#include <nebula_core_ros/diagnostics/liveness_monitor.hpp>
#include <nebula_core_ros/diagnostics/rate_bound_status.hpp>
#include <rclcpp/clock.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <gtest/gtest.h>
#include <rcl/time.h>

#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
using custom_diagnostic_tasks::HysteresisStateMachine;
using custom_diagnostic_tasks::RateBoundStatus;
using custom_diagnostic_tasks::RateBoundStatusParam;
using diagnostic_msgs::msg::DiagnosticStatus;

constexpr uint8_t OK = DiagnosticStatus::OK;
constexpr uint8_t WARN = DiagnosticStatus::WARN;
constexpr uint8_t ERROR = DiagnosticStatus::ERROR;
constexpr uint8_t STALE = DiagnosticStatus::STALE;

/// A node that only knows the `use_sim_time` parameter
struct FakeNode
{
  std::optional<bool> use_sim_time;

  [[nodiscard]] bool has_parameter(const std::string & name) const
  {
    return name == "use_sim_time" && use_sim_time.has_value();
  }
  [[nodiscard]] rclcpp::Parameter get_parameter(const std::string & name) const
  {
    return {name, *use_sim_time};
  }
};

/// Value of a key of the diagnostic status, or "<missing>"
std::string value_of(const DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) return kv.value;
  }
  return "<missing>";
}

// ---- HysteresisStateMachine -------------------------------------------------------------------

TEST(TestHysteresis, LevelNames)
{
  using custom_diagnostic_tasks::get_level_string;
  EXPECT_EQ(get_level_string(OK), "OK");
  EXPECT_EQ(get_level_string(WARN), "WARN");
  EXPECT_EQ(get_level_string(ERROR), "ERROR");
  EXPECT_EQ(get_level_string(STALE), "STALE");
  EXPECT_EQ(get_level_string(4), "UNDEFINED");
  EXPECT_EQ(get_level_string(255), "UNDEFINED");
}

TEST(TestHysteresis, StatesAreGeneratedFromLevels)
{
  using namespace custom_diagnostic_tasks;  // NOLINT(build/namespaces)
  EXPECT_TRUE(std::holds_alternative<Ok>(generate_state(OK)));
  EXPECT_TRUE(std::holds_alternative<Warn>(generate_state(WARN)));
  EXPECT_TRUE(std::holds_alternative<Error>(generate_state(ERROR)));
  EXPECT_TRUE(std::holds_alternative<Stale>(generate_state(STALE)));
  EXPECT_EQ(get_level(generate_state(WARN)), WARN);
  EXPECT_EQ(get_num_observations(generate_state(ERROR)), 1U);
  try {
    generate_state(9);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Undefined status");
  }
}

TEST(TestHysteresis, StartsStaleAndExposesItsParameters)
{
  HysteresisStateMachine machine(4, true, false);
  EXPECT_EQ(machine.get_current_state_level(), STALE);
  EXPECT_EQ(machine.get_candidate_level(), STALE);
  EXPECT_EQ(machine.get_candidate_num_observation(), 1U);
  EXPECT_EQ(machine.get_num_frame_transition(), 4U);
  EXPECT_TRUE(machine.get_immediate_error_report_param());
  EXPECT_FALSE(machine.get_immediate_relax_state_param());

  HysteresisStateMachine defaults;
  EXPECT_EQ(defaults.get_num_frame_transition(), 1U);
  EXPECT_FALSE(defaults.get_immediate_error_report_param());
  EXPECT_TRUE(defaults.get_immediate_relax_state_param());

  // A transition length of zero is raised to one
  HysteresisStateMachine zero(0);
  EXPECT_EQ(zero.get_num_frame_transition(), 1U);
}

TEST(TestHysteresis, WorseStatesNeedSeveralConsecutiveObservations)
{
  HysteresisStateMachine machine(3, false, true);

  // Improvement from stale is immediate
  machine.update_state(OK);
  EXPECT_EQ(machine.get_current_state_level(), OK);

  machine.update_state(WARN);
  EXPECT_EQ(machine.get_current_state_level(), OK);
  EXPECT_EQ(machine.get_candidate_level(), WARN);
  EXPECT_EQ(machine.get_candidate_num_observation(), 1U);
  machine.update_state(WARN);
  EXPECT_EQ(machine.get_current_state_level(), OK);
  EXPECT_EQ(machine.get_candidate_num_observation(), 2U);
  machine.update_state(WARN);
  EXPECT_EQ(machine.get_current_state_level(), WARN);
  EXPECT_EQ(machine.get_candidate_num_observation(), 3U);

  // An interrupted series restarts the count
  machine.update_state(ERROR);
  machine.update_state(ERROR);
  machine.update_state(WARN);
  EXPECT_EQ(machine.get_current_state_level(), WARN);
  EXPECT_EQ(machine.get_candidate_level(), WARN);
  EXPECT_EQ(machine.get_candidate_num_observation(), 1U);
  machine.update_state(ERROR);
  machine.update_state(ERROR);
  EXPECT_EQ(machine.get_current_state_level(), WARN);
  machine.update_state(ERROR);
  EXPECT_EQ(machine.get_current_state_level(), ERROR);
}

TEST(TestHysteresis, ImmediateErrorReport)
{
  HysteresisStateMachine machine(3, true, true);
  machine.update_state(OK);
  machine.update_state(ERROR);
  EXPECT_EQ(machine.get_current_state_level(), ERROR);
  // Only errors are reported immediately
  machine.update_state(OK);  // relaxing is immediate by default
  EXPECT_EQ(machine.get_current_state_level(), OK);
  machine.update_state(WARN);
  EXPECT_EQ(machine.get_current_state_level(), OK);
}

TEST(TestHysteresis, RelaxingCanBeDamped)
{
  HysteresisStateMachine machine(2, false, false);
  machine.update_state(OK);
  EXPECT_EQ(machine.get_current_state_level(), STALE);
  machine.update_state(OK);
  EXPECT_EQ(machine.get_current_state_level(), OK);
  machine.update_state(ERROR);
  machine.update_state(ERROR);
  EXPECT_EQ(machine.get_current_state_level(), ERROR);

  // With immediate relaxing disabled, an improvement needs two observations too
  machine.update_state(WARN);
  EXPECT_EQ(machine.get_current_state_level(), ERROR);
  machine.update_state(WARN);
  EXPECT_EQ(machine.get_current_state_level(), WARN);
}

TEST(TestHysteresis, RepeatedObservationOfTheCurrentStateKeepsItCandidateCountAtOne)
{
  HysteresisStateMachine machine(3, false, true);
  machine.update_state(OK);
  machine.update_state(OK);
  machine.update_state(OK);
  EXPECT_EQ(machine.get_current_state_level(), OK);
  // The candidate is replaced rather than counted while it equals the current state
  EXPECT_EQ(machine.get_candidate_num_observation(), 1U);
}

TEST(TestHysteresis, UndefinedObservationThrows)
{
  HysteresisStateMachine machine;
  EXPECT_THROW(machine.update_state(7), std::runtime_error);
}

TEST(TestHysteresis, CurrentStateCanBeForced)
{
  HysteresisStateMachine machine(3);
  machine.set_current_state_level(ERROR);
  EXPECT_EQ(machine.get_current_state_level(), ERROR);
  EXPECT_THROW(machine.set_current_state_level(8), std::runtime_error);
}

// ---- RateBoundStatus --------------------------------------------------------------------------

/// A rate bound status whose clock is controlled by the test
class ControlledRateBound : public RateBoundStatus
{
public:
  ControlledRateBound(
    const RateBoundStatusParam & ok, const RateBoundStatusParam & warn, size_t frames = 1,
    bool immediate_error = false, bool immediate_relax = true)
  : RateBoundStatus(&node_, ok, warn, frames, immediate_error, immediate_relax)
  {
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    EXPECT_EQ(rcl_enable_ros_time_override(clock_->get_clock_handle()), RCL_RET_OK);
    set_time(0.0);
  }

  void set_time(double seconds)
  {
    EXPECT_EQ(
      rcl_set_ros_time_override(
        clock_->get_clock_handle(), static_cast<rcl_time_point_value_t>(seconds * 1e9)),
      RCL_RET_OK);
  }

  /// Tick at the given time
  void tick_at(double seconds)
  {
    set_time(seconds);
    tick();
  }

  /// Run the task at the given time
  DiagnosticStatus run_at(double seconds)
  {
    set_time(seconds);
    diagnostic_updater::DiagnosticStatusWrapper status;
    run(status);
    return static_cast<const DiagnosticStatus &>(status);
  }

  rcl_clock_type_t clock_type() const { return clock_->get_clock_type(); }

private:
  FakeNode node_;
};

const RateBoundStatusParam ok_range(8.0, 12.0);
const RateBoundStatusParam warn_range(5.0, 15.0);

TEST(TestRateBound, ConstructorValidatesTheRanges)
{
  FakeNode node;
  EXPECT_THROW(
    RateBoundStatus(&node, RateBoundStatusParam(5.0), RateBoundStatusParam(5.0)),
    std::runtime_error);
  EXPECT_THROW(
    RateBoundStatus(&node, RateBoundStatusParam(5.0), RateBoundStatusParam(6.0)),
    std::runtime_error);
  EXPECT_NO_THROW(RateBoundStatus(&node, RateBoundStatusParam(5.0), RateBoundStatusParam(4.9)));
}

TEST(TestRateBound, ClockFollowsTheSimTimeParameter)
{
  class Probe : public RateBoundStatus
  {
  public:
    using RateBoundStatus::RateBoundStatus;
    rcl_clock_type_t type() const { return clock_->get_clock_type(); }
  };
  FakeNode none;
  FakeNode real;
  real.use_sim_time = false;
  FakeNode sim;
  sim.use_sim_time = true;
  EXPECT_EQ(Probe(&none, ok_range, warn_range).type(), RCL_STEADY_TIME);
  EXPECT_EQ(Probe(&real, ok_range, warn_range).type(), RCL_STEADY_TIME);
  EXPECT_EQ(Probe(&sim, ok_range, warn_range).type(), RCL_ROS_TIME);
}

TEST(TestRateBound, WithoutTicksTheTaskIsStale)
{
  ControlledRateBound task(ok_range, warn_range);
  auto status = task.run_at(1.0);
  EXPECT_EQ(status.level, STALE);
  EXPECT_EQ(status.message, "Topic has not been received yet");
  EXPECT_EQ(value_of(status, "Publish rate"), "0.00");
  EXPECT_EQ(value_of(status, "Effective rate status"), "STALE");
  EXPECT_EQ(value_of(status, "Candidate rate status"), "STALE");
  EXPECT_EQ(value_of(status, "Candidate status observed frames"), "1");
  EXPECT_EQ(value_of(status, "Assumed skipped frames"), "0");
}

TEST(TestRateBound, ASingleTickIsStillStale)
{
  ControlledRateBound task(ok_range, warn_range);
  task.tick_at(1.0);
  EXPECT_EQ(task.run_at(1.05).level, STALE);
}

TEST(TestRateBound, ClassifiesTheRate)
{
  ControlledRateBound task(ok_range, warn_range);
  task.tick_at(1.0);

  struct Case
  {
    double rate;
    uint8_t level;
    const char * message;
  };
  const Case cases[] = {
    {10.0, OK, "Rate is reasonable"},
    {6.0, WARN, "Rate is within warning range"},   // below the OK range
    {14.0, WARN, "Rate is within warning range"},  // above the OK range
    {3.0, ERROR, "Rate is out of valid range"},    // below the WARN range
    {20.0, ERROR, "Rate is out of valid range"},   // above the WARN range
    {8.5, OK, "Rate is reasonable"},
  };
  double t = 1.0;
  for (const auto & c : cases) {
    SCOPED_TRACE(c.rate);
    t += 1.0 / c.rate;
    task.tick_at(t);
    auto status = task.run_at(t);
    EXPECT_EQ(status.level, c.level);
    EXPECT_EQ(status.message, c.message);
  }
}

TEST(TestRateBound, RangeBoundariesAreOpenForOkAndClosedForWarn)
{
  // Exactly representable periods (rates that are powers of two) avoid rounding issues
  double t = 0.0;
  ControlledRateBound pow2(RateBoundStatusParam(8.0, 32.0), RateBoundStatusParam(4.0, 64.0));
  pow2.tick_at(0.0);
  const auto pow2_level = [&](double rate) {
    t += 1.0 / rate;
    pow2.tick_at(t);
    return pow2.run_at(t).level;
  };
  EXPECT_EQ(pow2_level(8.0), WARN);   // OK minimum is exclusive, WARN minimum is inclusive of it
  EXPECT_EQ(pow2_level(32.0), WARN);  // OK maximum is exclusive, WARN covers it
  EXPECT_EQ(pow2_level(4.0), WARN);   // WARN minimum is inclusive
  EXPECT_EQ(pow2_level(64.0), WARN);  // WARN maximum is inclusive
  EXPECT_EQ(pow2_level(2.0), ERROR);
  EXPECT_EQ(pow2_level(128.0), ERROR);
  EXPECT_EQ(pow2_level(16.0), OK);
}

TEST(TestRateBound, WithoutAMaximumAnyHighRateIsOk)
{
  ControlledRateBound task(RateBoundStatusParam(8.0), RateBoundStatusParam(4.0));
  task.tick_at(0.0);
  task.tick_at(0.001);  // 1000 Hz
  EXPECT_EQ(task.run_at(0.001).level, OK);

  // Characterization: ticks without any time between them have an infinite rate, which counts as OK
  // when there is no maximum, and as an error otherwise
  task.tick_at(0.001);
  auto status = task.run_at(0.001);
  EXPECT_EQ(status.level, OK);
  EXPECT_EQ(value_of(status, "Publish rate"), "inf");

  ControlledRateBound bounded(ok_range, warn_range);
  bounded.tick_at(0.0);
  bounded.tick_at(0.0);
  EXPECT_EQ(bounded.run_at(0.0).level, ERROR);
}

TEST(TestRateBound, StopOfTicksIsAnErrorAndCountsSkippedFrames)
{
  ControlledRateBound task(ok_range, warn_range, 3);
  double t = 0.0;
  task.tick_at(t);
  for (int i = 0; i < 4; ++i) {
    t += 0.1;
    task.tick_at(t);
  }
  EXPECT_EQ(task.run_at(t).level, OK);

  // 1.1 s without a tick: the rate would be 0.91 Hz, below the 5 Hz WARN limit. The maximum period
  // is 0.2 s, so 5 frames have been skipped, which is more than the 3 of the transition
  auto status = task.run_at(t + 1.1);
  EXPECT_EQ(status.level, ERROR);
  EXPECT_EQ(status.message, "Rate is out of valid range");
  EXPECT_EQ(value_of(status, "Assumed skipped frames"), "5");
  EXPECT_EQ(value_of(status, "Publish rate"), "0.91");
  EXPECT_EQ(value_of(status, "Effective rate status"), "ERROR");
  EXPECT_EQ(value_of(status, "Candidate rate status"), "ERROR");
}

TEST(TestRateBound, FewSkippedFramesAreDampedByTheTransitionLength)
{
  ControlledRateBound task(ok_range, warn_range, 3);
  double t = 0.0;
  task.tick_at(t);
  for (int i = 0; i < 4; ++i) {
    t += 0.1;
    task.tick_at(t);
  }
  EXPECT_EQ(task.run_at(t).level, OK);

  // 0.45 s since the last tick: 2 frames skipped, fewer than the 3 required to force an error
  auto status = task.run_at(t + 0.45);
  EXPECT_EQ(value_of(status, "Assumed skipped frames"), "2");
  EXPECT_EQ(status.level, OK);
  EXPECT_EQ(value_of(status, "Candidate rate status"), "ERROR");
  EXPECT_EQ(value_of(status, "Candidate status observed frames"), "1");
}

TEST(TestRateBound, ASilenceOfExactlyTheWarnPeriodIsNotYetAnError)
{
  // Rates that are powers of two make the periods exact: the WARN minimum is 4 Hz (0.25 s)
  ControlledRateBound task(RateBoundStatusParam(8.0, 32.0), RateBoundStatusParam(4.0, 64.0));
  task.tick_at(0.0);
  task.tick_at(0.125);
  EXPECT_EQ(task.run_at(0.125).level, WARN);
  // 0.25 s since the last tick is a rate of exactly 4 Hz, which is still inside the WARN range
  auto status = task.run_at(0.125 + 0.25);
  EXPECT_EQ(value_of(status, "Assumed skipped frames"), "0");
  EXPECT_EQ(status.level, WARN);
}

TEST(TestRateBound, SkippedFramesEqualToTheTransitionLengthForceAnError)
{
  ControlledRateBound task(RateBoundStatusParam(8.0, 32.0), RateBoundStatusParam(4.0, 64.0), 5);
  task.tick_at(0.0);
  task.tick_at(0.125);
  EXPECT_EQ(task.run_at(0.125).level, WARN);

  // 1.25 s without a tick is exactly 5 skipped frames of 0.25 s, the length of the transition
  auto status = task.run_at(0.125 + 1.25);
  EXPECT_EQ(value_of(status, "Assumed skipped frames"), "5");
  EXPECT_EQ(status.level, ERROR);
}

TEST(TestRateBound, ReportsItsThresholds)
{
  ControlledRateBound with_max(ok_range, warn_range, 4, true, false);
  with_max.tick_at(0.0);
  auto status = with_max.run_at(0.01);
  EXPECT_EQ(value_of(status, "Observed frames transition threshold"), "4");
  EXPECT_EQ(value_of(status, "Minimum OK rate threshold"), "8.00");
  EXPECT_EQ(value_of(status, "Maximum OK rate threshold"), "12.00");
  EXPECT_EQ(value_of(status, "Minimum WARN rate threshold"), "5.00");
  EXPECT_EQ(value_of(status, "Maximum WARN rate threshold"), "15.00");
  EXPECT_EQ(value_of(status, "Immediate error report"), "true");
  EXPECT_EQ(value_of(status, "Immediate relax state"), "false");

  ControlledRateBound without_max(RateBoundStatusParam(8.0), RateBoundStatusParam(5.0));
  without_max.tick_at(0.0);
  status = without_max.run_at(0.01);
  EXPECT_EQ(value_of(status, "Maximum OK rate threshold"), "<missing>");
  EXPECT_EQ(value_of(status, "Maximum WARN rate threshold"), "<missing>");
  EXPECT_EQ(value_of(status, "Immediate error report"), "false");
  EXPECT_EQ(value_of(status, "Immediate relax state"), "true");
}

TEST(TestRateBound, AMaximumOnlyOnTheOkRangeDoesNotWidenTheWarnRange)
{
  // The upper WARN bound is only considered if both ranges define one
  ControlledRateBound task(RateBoundStatusParam(8.0, 12.0), RateBoundStatusParam(5.0));
  task.tick_at(0.0);
  task.tick_at(1.0 / 14.0);
  EXPECT_EQ(task.run_at(1.0 / 14.0).level, ERROR);
}

TEST(TestRateBound, PublicClassifiers)
{
  class Probe : public RateBoundStatus
  {
  public:
    using RateBoundStatus::is_ok;
    using RateBoundStatus::is_warn;
    using RateBoundStatus::RateBoundStatus;
  };
  FakeNode node;
  Probe probe(&node, ok_range, warn_range);
  EXPECT_FALSE(probe.is_ok(8.0));
  EXPECT_TRUE(probe.is_ok(8.001));
  EXPECT_TRUE(probe.is_ok(11.999));
  EXPECT_FALSE(probe.is_ok(12.0));
  EXPECT_TRUE(probe.is_warn(5.0));
  EXPECT_TRUE(probe.is_warn(8.0));
  EXPECT_FALSE(probe.is_warn(8.001));
  EXPECT_TRUE(probe.is_warn(12.0));
  EXPECT_TRUE(probe.is_warn(15.0));
  EXPECT_FALSE(probe.is_warn(15.001));
  EXPECT_FALSE(probe.is_warn(4.999));
}

TEST(TestRateBound, ClockTypeOfControlledTaskIsRosTime)
{
  ControlledRateBound task(ok_range, warn_range);
  EXPECT_EQ(task.clock_type(), RCL_ROS_TIME);
}

// ---- LivenessMonitor --------------------------------------------------------------------------

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

DiagnosticStatus run_task(diagnostic_updater::DiagnosticTask & task)
{
  diagnostic_updater::DiagnosticStatusWrapper status;
  task.run(status);
  return static_cast<const DiagnosticStatus &>(status);
}

TEST(TestLivenessMonitor, IsAliveRightAfterCreationAndTicks)
{
  for (std::optional<bool> sim :
       {std::optional<bool>{}, std::optional<bool>{false}, std::optional<bool>{true}}) {
    FakeNode node;
    node.use_sim_time = sim;
    nebula::ros::LivenessMonitor monitor("liveness", &node, rclcpp::Duration(10s));
    auto status = run_task(monitor);
    EXPECT_EQ(status.level, OK);
    EXPECT_EQ(status.message, "Alive");
    EXPECT_EQ(value_of(status, "Is alive"), "true");
    EXPECT_NE(value_of(status, "Last tick [s]"), "<missing>");
    EXPECT_LT(std::stod(value_of(status, "Lateness [ms]")), 5000.0);
  }
}

TEST(TestLivenessMonitor, IsDeadWithoutTicksAndRecoversWithATick)
{
  FakeNode node;
  nebula::ros::LivenessMonitor monitor("liveness", &node, rclcpp::Duration(50ms));
  std::this_thread::sleep_for(120ms);

  auto status = run_task(monitor);
  EXPECT_EQ(status.level, ERROR);
  EXPECT_EQ(status.message, "Dead");
  EXPECT_EQ(value_of(status, "Is alive"), "false");
  EXPECT_GE(std::stod(value_of(status, "Lateness [ms]")), 100.0);

  monitor.tick();
  status = run_task(monitor);
  EXPECT_EQ(status.level, OK);
  EXPECT_EQ(status.message, "Alive");
  EXPECT_EQ(value_of(status, "Is alive"), "true");
  EXPECT_LT(std::stod(value_of(status, "Lateness [ms]")), 40.0);
}

}  // namespace

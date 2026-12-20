#include <chrono>
#include <thread>
#include <gtest/gtest.h>
#include <hardware_interface/component_parser.hpp>
#include "huayan_ros2_control/huayan_hardware.h"

using namespace huayan_ros2_control;
#include "fake_sdk.hpp"
class Driver : public testing::Test {
protected:
  HuayanHardware hw;
  State state;
  rclcpp::Time now{0};
  rclcpp::Duration dt{0, 20000000};
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override {sdk = Fake{};}
  std::string auto_enable = "false";
  // Exercise the one-session fallback in the original lifecycle/SDK cases.
  std::string async_io = "false", guard_rate;
  double requested_velocity = 0.1, model_velocity = 0.1, model_upper = 1.0;
  double requested_acceleration = 2.0, requested_jerk = 10.0;
  Callback init(std::string side = "dual", bool position = true, bool wrong_order = false,
                unsigned rate = 50, bool velocity = true)
  {
    std::string xml = "<robot name='test'><link name='base'/>";
    std::string ros =
      "<ros2_control name='HY7' type='system'><hardware><plugin>huayan_ros2_control/HuayanHardware</plugin>"
      "<param name='host'>192.0.2.1</param><param name='max_velocity'>" +
      std::to_string(requested_velocity) + "</param>"
      "<param name='max_acceleration'>" + std::to_string(requested_acceleration) +
      "</param><param name='max_jerk'>" + std::to_string(requested_jerk) + "</param>"
      "<param name='side'>" + side +
      "</param><param name='mode'>" + (position ? "position" : "feedback") + "</param></hardware>";
    for(int n = 0; n < (side == "dual" ? 14 : 7); ++n) {
      std::string name = side == "dual" ? (n < 7 ? "left_" : "right_") : "";
      name += "joint" + std::to_string(n % 7 + 1);
      if(wrong_order && !n) {name = "bad_joint";}
      xml += "<link name='l" + name + "'/><joint name='" + name +
        "' type='revolute'><parent link='base'/>"
        "<child link='l" + name +
        "'/><limit lower='-0.7' upper='" + std::to_string(model_upper) +
        "' velocity='" + std::to_string(model_velocity) + "' effort='0'/></joint>";
      ros += "<joint name='" + name + "'>";
      if(position) {ros += "<command_interface name='position'/>";}
      ros += "<state_interface name='position'/>";
      if (velocity) {ros += "<state_interface name='velocity'/>";}
      ros += "</joint>";
    }
    hardware_interface::HardwareComponentParams params;
    params.clock = std::make_shared<rclcpp::Clock>();
    params.hardware_info = hardware_interface::parse_control_resources_from_urdf(xml + ros +
      "</ros2_control></robot>").at(0);
    if (!auto_enable.empty()) {params.hardware_info.hardware_parameters["auto_enable"] = auto_enable;}
    if (!async_io.empty()) {params.hardware_info.hardware_parameters["async_io"] = async_io;}
    if (!guard_rate.empty()) {params.hardware_info.hardware_parameters["guard_rate"] = guard_rate;}
    params.hardware_info.rw_rate = rate;
    auto result = hw.init(params);
    if(result == Callback::SUCCESS) {
      EXPECT_EQ(hw.on_export_state_interfaces().size(), (side == "dual" ? 14u : 7u) * (velocity ? 2u : 1u));
      EXPECT_EQ(hw.on_export_command_interfaces().size(),
        position ? (side == "dual" ? 14u : 7u) : 0u);
    }
    return result;
  }
  void activate()
  {
    ASSERT_EQ(init(), Callback::SUCCESS);
    ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
    ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  }
};
TEST_F(Driver, PositionOnlyDualKeepsStartupChecksAndEmergencyStop) {
  ASSERT_EQ(init("dual", true, false, 50, false), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  const int before = sdk.velocity_reads[0];
  EXPECT_GT(before, 0);
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  ASSERT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.velocity_reads[0], before);
  EXPECT_EQ(sdk.velocity_reads[1], before);
  sdk.estop = true;
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0], 1);
  EXPECT_EQ(sdk.stops[1], 1);
}
TEST_F(Driver, DefaultDualStillReadsBothVelocities) {
  ASSERT_NO_FATAL_FAILURE(activate());
  const int before = sdk.velocity_reads[0];
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(sdk.velocity_reads[0], before + 1);
  EXPECT_EQ(sdk.velocity_reads[1], before + 1);
}
TEST_F(Driver, SingleArmNeedsVelocity) {
  EXPECT_EQ(init("right", true, false, 50, false), Callback::ERROR);
}
TEST_F(Driver, FeedbackModeNeedsVelocity) {
  EXPECT_EQ(init("dual", false, false, 50, false), Callback::ERROR);
}
TEST_F(Driver, RejectsZeroPositionRateBeforeConnection) {
  EXPECT_EQ(init("dual", true, false, 0), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}
TEST_F(Driver, Dual100HzAcceptsPeriodBeyondTwoCycles) {
  ASSERT_EQ(init("dual", true, false, 100, false), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  for (int id : {0, 1}) {
    EXPECT_DOUBLE_EQ(sdk.cycle_s[id], 0.01);
    EXPECT_DOUBLE_EQ(sdk.lookahead_s[id], 0.05);
  }
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  ASSERT_EQ(hw.write(now, dt), Result::OK);  // Exactly two 10 ms cycles.
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, rclcpp::Duration(0, 20000001)), Result::OK);
}
TEST_F(Driver, SingleArmPreservesFractionalMilliseconds) {
  ASSERT_EQ(init("right", true, false, 60), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_DOUBLE_EQ(sdk.cycle_s[1], 1.0 / 60);
  EXPECT_DOUBLE_EQ(sdk.lookahead_s[1], 0.05);
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, rclcpp::Duration(0, 33000000)), Result::OK);
}
TEST_F(Driver, SlowerRateAcceptsLongPeriod) {
  ASSERT_EQ(init("dual", true, false, 25, false), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_DOUBLE_EQ(sdk.cycle_s[0], 0.04);
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  hw.set_command("left_joint1/position", 0.004);
  ASSERT_EQ(hw.write(now, rclcpp::Duration(0, 50000000)), Result::OK);
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, rclcpp::Duration(0, 80000001)), Result::OK);
}
TEST_F(Driver, LongGapAllowsFreshFeedback) {
  ASSERT_NO_FATAL_FAILURE(activate());
  std::this_thread::sleep_for(std::chrono::milliseconds(45));
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 2);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, FeedbackOnly) {
  sdk.fsm = 24;
  ASSERT_EQ(init("right", false), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_DOUBLE_EQ(hw.get_state<double>("joint7/position"), 16 * rad);
  EXPECT_DOUBLE_EQ(hw.get_state<double>("joint1/velocity"), -2 * rad);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(hw.on_deactivate(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_cleanup(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1] + sdk.stops[0] + sdk.stops[1] + sdk.pushes[0] +
    sdk.pushes[1], 0);
  EXPECT_EQ(sdk.closes, 1);
}
TEST_F(Driver, DualSyncAndStop) {
  ASSERT_NO_FATAL_FAILURE(activate());
  EXPECT_EQ(sdk.connects, 1);
  for(int i = 0; i < 2; ++i) {
    for(int k = 0; k < 7; ++k) {
      EXPECT_NEAR(sdk.sent[i][k], 10 * i + k, 1e-10);
    }
}
  hw.set_command("left_joint1/position", 0.000005);
  ASSERT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_NEAR(sdk.sent[0][0], 0.000005 / rad, 1e-10);
  EXPECT_EQ(hw.on_deactivate(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_cleanup(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.stops[0], 1); EXPECT_EQ(sdk.stops[1], 1); EXPECT_EQ(sdk.closes, 1);
}
TEST_F(Driver, WrongJoint) {
                             EXPECT_EQ(init("dual", true, true), Callback::ERROR);
    EXPECT_EQ(sdk.connects, 0);
}
TEST_F(Driver, WrongModel) {
  ASSERT_EQ(init(), Callback::SUCCESS); sdk.wrong = true;
  EXPECT_EQ(hw.on_configure(state), Callback::ERROR); EXPECT_EQ(sdk.closes, 1);
}
TEST_F(Driver, Disabled) {
  ASSERT_EQ(init("left"), Callback::SUCCESS); sdk.fsm = 24;
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR); EXPECT_EQ(sdk.starts[0], 0);
}
TEST_F(Driver, Emergency) {
  ASSERT_NO_FATAL_FAILURE(activate()); sdk.estop = true;
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0], 1); EXPECT_EQ(sdk.stops[1], 1);
}
TEST_F(Driver, InvalidRightTarget) {
  ASSERT_NO_FATAL_FAILURE(activate());
  hw.set_command("right_joint7/position", double(NAN));
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0], 1); EXPECT_EQ(sdk.pushes[1], 1);
  EXPECT_EQ(sdk.stops[0], 1); EXPECT_EQ(sdk.stops[1], 1);
}
TEST_F(Driver, PositionOnlyReportsPersistentOffsetWithoutStopping) {
  ASSERT_EQ(init("dual", true, false, 50, false), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  for (double delta : {1.2, 1.4, 1.4, 0.0}) {
    sdk.servo_delta_deg = delta;
    ASSERT_EQ(hw.read(now, dt), Result::OK);
    EXPECT_NEAR(hw.get_state<double>("right_joint2/position"), (11 + delta) * rad, 1e-10);
    ASSERT_EQ(hw.write(now, dt), Result::OK);
    EXPECT_NEAR(sdk.sent[1][1], 11, 1e-10);
  }
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, FiniteRuntimeMeasurementOutsideUrdfIsReported) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.servo_delta_deg = 60.0;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_NEAR(hw.get_state<double>("right_joint7/position"), 76 * rad, 1e-10);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, OutOfRangeRefreshCannotBecomeFirstCommand) {
  sdk.servo_delta_deg = 60.0;
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1], 2);
  EXPECT_EQ(sdk.pushes[0] + sdk.pushes[1], 0);
}
TEST_F(Driver, RuntimeRequiresStandbyOrMoving) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.fsm = 25;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  sdk.fsm = 32;
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 2);
}
TEST_F(Driver, PositionStepsBelongToFrameworkLimiter) {
  ASSERT_NO_FATAL_FAILURE(activate());
  hw.set_command("left_joint1/position", 0.02);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_NEAR(sdk.sent[0][0], 0.02 / rad, 1e-10);
}
TEST_F(Driver, RightWriteFailure) {
  ASSERT_NO_FATAL_FAILURE(activate()); sdk.fail_push = 1;
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0], 1); EXPECT_EQ(sdk.stops[1], 1);
  sdk.fail_push = -1;
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
}
TEST_F(Driver, IsolatedLateReturns) {
  ASSERT_NO_FATAL_FAILURE(activate());
  for (int delay : {24, 0, 24}) {
    sdk.push_delay_ms[1] = delay;
    ASSERT_EQ(hw.read(now, dt), Result::OK);
    ASSERT_EQ(hw.write(now, dt), Result::OK);
  }
  for (int id : {0, 1}) {
    EXPECT_EQ(sdk.pushes[id], 4);
    EXPECT_EQ(sdk.stops[id], 0);
  }
}
TEST_F(Driver, ConsecutiveLateReturnsAreAccepted) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.push_delay_ms[1] = 24;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  ASSERT_EQ(hw.write(now, dt), Result::OK);
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  ASSERT_EQ(hw.write(now, dt), Result::OK);
  for (int id : {0, 1}) {
    EXPECT_EQ(sdk.pushes[id], 3);
    EXPECT_EQ(sdk.stops[id], 0);
  }
}
TEST_F(Driver, ConsecutiveSlowLeftReturnsCompleteBothPairs) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.push_delay_ms[0] = 21;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  ASSERT_EQ(hw.write(now, dt), Result::OK);
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 3);
  EXPECT_EQ(sdk.pushes[1], 3);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, SlowLeftReturnStillDispatchesRight) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.push_delay_ms[0] = 45;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 2);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, SlowRightReturnDoesNotStopPair) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.push_delay_ms[1] = 45;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 2);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, SlowFirstPairAllowsNextWrite) {
  ASSERT_EQ(init("dual", true, false, 100), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  sdk.push_delay_ms[0] = 24;
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.pushes[0], 1);
  EXPECT_EQ(sdk.pushes[1], 1);
  sdk.push_delay_ms[0] = 0;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, rclcpp::Duration(0, 10000000)), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 2);
}
TEST_F(Driver, SingleArmAcceptsLateReturn) {
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  sdk.push_delay_ms[1] = 24;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.stops[1], 0);
}
TEST_F(Driver, SlowUpdateStillDispatchesPair) {
  ASSERT_NO_FATAL_FAILURE(activate());
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(45));
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 2);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, SlowLeftSdkErrorStillStopsBeforeRight) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.push_delay_ms[0] = 45;
  sdk.fail_push = 0;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, rclcpp::Duration(0, 40000001)), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 1);
  EXPECT_EQ(sdk.stops[0], 1);
  EXPECT_EQ(sdk.stops[1], 1);
}
TEST_F(Driver, NonPositivePeriodStillStops) {
  ASSERT_NO_FATAL_FAILURE(activate());
  EXPECT_EQ(hw.write(now, rclcpp::Duration(0, 0)), Result::ERROR);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 2);
}
TEST_F(Driver, IncompleteRightFeedbackBlocksStartup) {
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  sdk.omit_j7 = true;
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1], 0);
}
TEST_F(Driver, SlowStartupReadsAllowFirstPointAfterServoRefresh) {
  ASSERT_EQ(init("right", true, false, 100), Callback::SUCCESS);
  sdk.slow_read = true;
  sdk.servo_delta_deg = 0.08;
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.starts[1], 1);
  ASSERT_EQ(sdk.pushes[1], 1);
  EXPECT_NEAR(sdk.sent[1][0], 10.08, 1e-9);
  EXPECT_EQ(sdk.stops[1], 0);
}
TEST_F(Driver, SlowRuntimeReadStillDispatchesPair) {
  ASSERT_EQ(init("dual", true, false, 100), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  sdk.slow_read = true;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 2);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, ReadFailure) {
  ASSERT_NO_FATAL_FAILURE(activate()); sdk.fail_read = 0;
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0], 1); EXPECT_EQ(sdk.stops[1], 1);
}

TEST_F(Driver, LowerControllerLimitBlocksStartup) {
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  sdk.low_limit = true;
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1], 0);
}
TEST_F(Driver, NonfiniteControllerLimitBlocksStartup) {
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  sdk.missing_limit = true;
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1], 0);
}
TEST_F(Driver, AcceptsBoundedStepsWithoutDerivativeHistory) {
  ASSERT_NO_FATAL_FAILURE(activate());
  // These steps previously tripped the acceleration and jerk checks respectively.
  hw.set_command("right_joint1/position", 10 * rad + 0.0003);
  hw.set_command("left_joint1/position", 0.00002);
  ASSERT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_NEAR(sdk.sent[1][0], 10 + 0.0003 / rad, 1e-10);
  EXPECT_NEAR(sdk.sent[0][0], 0.00002 / rad, 1e-10);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 0);
}
TEST_F(Driver, OutOfRange) {
  ASSERT_NO_FATAL_FAILURE(activate());
  hw.set_command("right_joint7/position", 1.01);
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0] + sdk.pushes[1], 2);
}
TEST_F(Driver, InvalidUrdfRangeRejectedBeforeConnection) {
  model_upper = -0.7;
  EXPECT_EQ(init(), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}
TEST_F(Driver, VelocityAboveUrdfRejectedBeforeConnection) {
  requested_velocity = 0.2;
  EXPECT_EQ(init(), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}

TEST_F(Driver, StartupDelayUsesFreshFeedback) {
  sdk.delayed_start = true;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.pushes[1], 1);
  EXPECT_EQ(sdk.pushes[0], 0);
}
TEST_F(Driver, FailedRefreshNeverPushes) {
  sdk.stale_after_start = true;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.pushes[1], 0);
  EXPECT_EQ(sdk.stops[1], 1);
}
class Managed : public Driver {
protected:
  void SetUp() override {
    Driver::SetUp();
    auto_enable = "true";
    sdk.fsm = 24;
  }
};
class CabinetLimits : public Managed {
protected:
  void expectRejectedBeforeEnable() {
    ASSERT_EQ(init(), Callback::SUCCESS);
    ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
    EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
    EXPECT_EQ(sdk.enables + sdk.starts[0] + sdk.starts[1], 0);
  }
};
TEST_F(CabinetLimits, PositionRange) {
  model_upper = 1.7;
  expectRejectedBeforeEnable();
}
TEST_F(CabinetLimits, Velocity) {
  requested_velocity = model_velocity = 4.0;
  expectRejectedBeforeEnable();
}
TEST_F(CabinetLimits, Acceleration) {
  requested_acceleration = 4.0;
  expectRejectedBeforeEnable();
}
TEST_F(CabinetLimits, Jerk) {
  requested_jerk = 18.0;
  expectRejectedBeforeEnable();
}
TEST_F(Managed, OutOfRangePoseBlocksEnableButNotConfiguration) {
  sdk.pose_offset_deg = 60;
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables, 0);
}
TEST_F(Managed, OneStartupConfirmationAndNoRepeatedModelChecks) {
  ASSERT_NO_FATAL_FAILURE(activate());
  for (unsigned id : {0u, 1u}) {
    EXPECT_EQ(sdk.model_reads[id], 1);
    // Configure, disabled, enabled, pre-Servo and fresh post-Servo.
    EXPECT_EQ(sdk.status_reads[id], 5);
  }
}
TEST_F(Managed, WaitForTransientStateWithoutResendingEnable) {
  sdk.transition_fsm = 99;  // Unlisted synthetic transition.
  sdk.transition_reads = 2;
  ASSERT_NO_FATAL_FAILURE(activate());
  EXPECT_EQ(sdk.enables, 1);
}
TEST_F(Managed, KnownFaultDuringEnablePreventsServo) {
  sdk.transition_fsm = 21;
  sdk.transition_reads = 2;
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables, 1);
  EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1], 0);
}
TEST_F(Managed, StopTransitionBeforeDisable) {
  ASSERT_NO_FATAL_FAILURE(activate());
  const int before[] = {sdk.status_reads[0], sdk.status_reads[1]};
  ASSERT_EQ(hw.on_deactivate(state), Callback::SUCCESS);
  for (unsigned id : {0u, 1u}) {
    // Fake stop takes two incomplete polls, then one ready and one disabled poll.
    EXPECT_EQ(sdk.status_reads[id] - before[id], 4);
    EXPECT_EQ(sdk.disabled_reads[id], 1);
  }
  EXPECT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.enables, 1); EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.premature, 0); EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Managed, SyncFailureRollsBack) {
  sdk.fail_push = 1;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables, 1); EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.premature, 0); EXPECT_EQ(sdk.fsm, 24);
  EXPECT_EQ(sdk.pushes[0], 0); EXPECT_EQ(sdk.stops[1], 1);
}
TEST_F(Managed, FaultStopsThenCleansUpOnce) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.fail_push = 1;
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[1], 1); EXPECT_EQ(sdk.disables, 0);
  EXPECT_EQ(hw.on_error(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.disables, 1); EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Managed, AdoptAlreadyEnabledAndDisableOnExit) {
  sdk.fsm = 33;
  sdk.servo_delta_deg = 0.08;
  ASSERT_NO_FATAL_FAILURE(activate());
  EXPECT_EQ(sdk.enables, 0);
  for (int id : {0, 1}) {
    EXPECT_EQ(sdk.starts[id], 1);
    ASSERT_EQ(sdk.pushes[id], 1);
    EXPECT_NEAR(sdk.sent[id][0], 10 * id + 0.08, 1e-9);
  }
  EXPECT_EQ(hw.on_deactivate(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Managed, AlreadyEnabledFirstPushFailureDisables) {
  sdk.fsm = 33;
  sdk.fail_push = 1;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables, 0);
  EXPECT_EQ(sdk.stops[1], 1);
  EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Managed, RejectMixedEnableStatesBeforeTakingOwnership) {
  sdk.fsm = 33;
  sdk.right_fsm_override = 24;
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1] + sdk.enables + sdk.disables, 0);
}
TEST_F(Managed, RejectMovingAlreadyEnabled) {
  sdk.fsm = 33;
  sdk.moving_before_enable = true;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.starts[1] + sdk.enables + sdk.disables, 0);
}
TEST_F(Managed, FeedbackNeverEnables) {
  ASSERT_EQ(init("right", false), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.enables + sdk.disables + sdk.starts[1], 0);
}
TEST_F(Managed, JointReadFailureStillVerifiesDisable) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.fail_read = 1;
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(hw.on_error(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.disables, 1); EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Driver, RejectMissingEnablePolicy) {
  auto_enable.clear();
  EXPECT_EQ(init(), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}
TEST_F(Driver, RejectInvalidEnablePolicy) {
  auto_enable = "tru";
  EXPECT_EQ(init(), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}
TEST_F(Driver, ExternalEnableRemainsExternallyManaged) {
  ASSERT_NO_FATAL_FAILURE(activate());
  EXPECT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.enables + sdk.disables, 0);
  EXPECT_EQ(sdk.stops[0] + sdk.stops[1], 2);
}
TEST_F(Managed, ExternalModeCannotEnableDisabledCabinet) {
  auto_enable = "false";
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables + sdk.starts[1], 0);
}
TEST_F(Managed, RejectedDisableFailsWithoutRetry) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.reject_disable = true;
  EXPECT_EQ(hw.on_deactivate(state), Callback::ERROR);
  hw.on_shutdown(state);
  EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.fsm, 33);
}
TEST_F(Managed, NoSecondEnableAfterDeactivate) {
  ASSERT_NO_FATAL_FAILURE(activate());
  EXPECT_EQ(hw.on_deactivate(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables, 1); EXPECT_EQ(sdk.disables, 1);
}

TEST_F(Driver, ServoReportsMovingBeforeFirstPush) {
  sdk.servo_fsm = 25;
  sdk.servo_delta_deg = 0.003;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  EXPECT_NEAR(sdk.sent[1][0], 10.003, 1e-9);
}
TEST_F(Managed, FirstPushUsesFreshPositionsAfterEnableAndServoStart) {
  sdk.enable_delta_deg = 0.12;
  sdk.servo_delta_deg = 0.08;
  ASSERT_NO_FATAL_FAILURE(activate());
  for (int arm = 0; arm < 2; ++arm) {
    ASSERT_EQ(sdk.pushes[arm], 1);
    for (int joint = 0; joint < 7; ++joint) {
      EXPECT_NEAR(sdk.sent[arm][joint], 10 * arm + joint + 0.20, 1e-9);
    }
  }
  EXPECT_EQ(hw.on_deactivate(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.disables, 1);
}
TEST_F(Managed, MotionFlagBeforeEnableRejectsPreflight) {
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  sdk.moving_before_enable = true;
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables + sdk.starts[0] + sdk.starts[1], 0);
}
TEST_F(Managed, MotionFlagDuringEnableRollsBackBeforeServoStart) {
  ASSERT_EQ(init(), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  sdk.moving_after_enable = true;
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.enables, 1);
  EXPECT_EQ(sdk.starts[0] + sdk.starts[1], 0);
  EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Driver, StandbyWithMovingFlagRejected) {
  sdk.servo_fsm = 33;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.pushes[1], 0);
}
TEST_F(Driver, ServoWithFaultRejected) {
  sdk.servo_fsm = 25; sdk.servo_fault = true;
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_activate(state), Callback::ERROR);
  EXPECT_EQ(sdk.pushes[1], 0);
}

TEST_F(Managed, DualSecondStopRejectedButBothVerifiedOff) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.stop_rc[1] = 40102;
  EXPECT_EQ(hw.on_deactivate(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.disabled_reads[0], 1);
  EXPECT_EQ(sdk.disabled_reads[1], 1);
  EXPECT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.stops[0], 1);
  EXPECT_EQ(sdk.stops[1], 1);
  EXPECT_EQ(sdk.premature, 0);
  EXPECT_EQ(sdk.disables, 1);
}
TEST_F(Managed, SecondStopRejectionNeedsBothReadbacks) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.stop_rc[1] = 40102;
  sdk.fail_off_read = true;
  EXPECT_EQ(hw.on_deactivate(state), Callback::ERROR);
  EXPECT_EQ(sdk.disables, 1);
}
TEST_F(Managed, FirstStopRejectedIsStillAnError) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.stop_rc[0] = 40102;
  EXPECT_EQ(hw.on_deactivate(state), Callback::ERROR);
  EXPECT_EQ(sdk.stops[1], 1);
  EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Managed, OtherSecondStopErrorIsNotMasked) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.stop_rc[1] = 123;
  EXPECT_EQ(hw.on_deactivate(state), Callback::ERROR);
  EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Managed, SingleRightStopRejectionIsStillAnError) {
  ASSERT_EQ(init("right"), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  sdk.stop_rc[1] = 40102;
  EXPECT_EQ(hw.on_deactivate(state), Callback::ERROR);
  EXPECT_EQ(sdk.fsm, 24);
}
TEST_F(Driver, ExternalEnableCannotReconcileStopRejection) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.stop_rc[1] = 40102;
  EXPECT_EQ(hw.on_deactivate(state), Callback::ERROR);
  EXPECT_EQ(sdk.disables, 0);
}
TEST_F(Managed, WriteFaultKeepsStopPairUntilCleanup) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.stop_rc[1] = 40102;
  sdk.fail_push = 1;
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.disables, 0);
  EXPECT_EQ(hw.on_error(state), Callback::SUCCESS);
  EXPECT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.stops[0], 1);
  EXPECT_EQ(sdk.stops[1], 1);
  EXPECT_EQ(sdk.disabled_reads[0], 1);
  EXPECT_EQ(sdk.disabled_reads[1], 1);
  EXPECT_EQ(sdk.disables, 1);
}
TEST_F(Managed, ReadFaultStillRequiresBothOffReadbacks) {
  ASSERT_NO_FATAL_FAILURE(activate());
  sdk.stop_rc[1] = 40102;
  sdk.fail_read = 1;
  sdk.fail_off_read = true;
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(hw.on_error(state), Callback::ERROR);
  EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.stops[1], 1);
}

// Hold the first active status read on BoxID 1. All normal motion I/O must
// still finish in the calling thread without waiting for that read.
class GuardDriver : public Driver {
protected:
  std::mutex mutex;
  std::condition_variable cv;
  bool blocked = false, released = false, stopped = false;
  int guard_rc = 0;
  void SetUp() override {
    Driver::SetUp();
    async_io.clear(); // Exercise the driver's default.
    guard_rate = "10"; // Allow scheduling slack while inspecting the blocked guard.
    sdk.on_guard = [this](unsigned id) {
      if (!sdk.starts[id]) {return 0;}
      std::unique_lock lock(mutex);
      blocked = true;
      cv.notify_all();
      if (!cv.wait_for(lock, std::chrono::seconds(2), [this] {return released;})) {return 987;}
      return guard_rc;
    };
    sdk.on_stop = [this](unsigned id) {
      if (id == 1) {
        std::lock_guard lock(mutex);
        stopped = true;
        cv.notify_all();
      }
    };
  }
  void release(int rc = 0) {
    std::lock_guard lock(mutex);
    guard_rc = rc;
    released = true;
    cv.notify_all();
  }
  void TearDown() override {
    release();
    hw.on_shutdown(state);
  }
  void start(std::string side="dual", bool velocity=false, unsigned rate=100) {
    ASSERT_EQ(init(side, true, false, rate, velocity), Callback::SUCCESS);
    ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
    ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
    std::unique_lock lock(mutex);
    ASSERT_TRUE(cv.wait_for(lock, std::chrono::seconds(1), [this] {return blocked;}));
  }
  bool waitForStop() {
    std::unique_lock lock(mutex);
    return cv.wait_for(lock, std::chrono::seconds(1), [this] {return stopped;});
  }
};

TEST_F(GuardDriver, DirectMeasuredReadAndAcknowledgedWriteWhileGuardBlocked) {
  std::vector<unsigned> events;
  const auto controller = std::this_thread::get_id();
  sdk.on_position = [&](unsigned id) {
    EXPECT_EQ(controller, std::this_thread::get_id());
    events.push_back(id);
  };
  sdk.on_push = [&](unsigned id) {
    EXPECT_EQ(controller, std::this_thread::get_id());
    events.push_back(2 + id);
  };
  ASSERT_NO_FATAL_FAILURE(start());
  events.clear();
  const int status = sdk.status_reads[0] + sdk.status_reads[1];
  const int velocity = sdk.velocity_reads[0] + sdk.velocity_reads[1];
  for (int n = 1; n <= 3; ++n) {
    sdk.servo_delta_deg = n * 0.25;
    ASSERT_EQ(hw.read(now, dt), Result::OK);
    EXPECT_DOUBLE_EQ(hw.get_state<double>("left_joint1/position"), n * 0.25 * rad);
    EXPECT_DOUBLE_EQ(hw.get_state<double>("right_joint7/position"), (16 + n * 0.25) * rad);
    hw.set_command("left_joint1/position", n * 0.001);
    hw.set_command("right_joint1/position", -n * 0.001);
    ASSERT_EQ(hw.write(now, dt), Result::OK);
    EXPECT_NEAR(sdk.sent[0][0], n * 0.001 / rad, 1e-10);
    EXPECT_NEAR(sdk.sent[1][0], -n * 0.001 / rad, 1e-10);
    EXPECT_EQ(sdk.pushes[0], n+1);
    EXPECT_EQ(sdk.pushes[1], n+1);
  }
  EXPECT_EQ(events, (std::vector<unsigned>{0,1,2,3,0,1,2,3,0,1,2,3}));
  EXPECT_EQ(sdk.status_reads[0] + sdk.status_reads[1], status);
  EXPECT_EQ(sdk.velocity_reads[0] + sdk.velocity_reads[1], velocity);
  for (int id : {0,1}) {
    EXPECT_EQ(sdk.pos_box[id], 0u);
    EXPECT_EQ(sdk.push_box[id], 0u);
    EXPECT_DOUBLE_EQ(sdk.cycle_s[id], 0.01);
  }
}

TEST_F(GuardDriver, SingleRightReadsActualVelocity) {
  ASSERT_NO_FATAL_FAILURE(start("right", true));
  const int before = sdk.velocity_reads[1];
  sdk.servo_delta_deg = 0.5;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(sdk.velocity_reads[1], before+1);
  EXPECT_DOUBLE_EQ(hw.get_state<double>("joint1/position"), 10.5 * rad);
  EXPECT_DOUBLE_EQ(hw.get_state<double>("joint7/velocity"), -2 * rad);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(sdk.pushes[0], 0);
  EXPECT_EQ(sdk.pushes[1], 2);
}

TEST_F(GuardDriver, IncompleteRightFrameNeverPublishesLeftOrSends) {
  ASSERT_NO_FATAL_FAILURE(start());
  sdk.servo_delta_deg = 1.0;
  sdk.omit_j7 = true;
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_DOUBLE_EQ(hw.get_state<double>("left_joint1/position"), 0.0);
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0]+sdk.stops[1], 2);
  EXPECT_EQ(sdk.pushes[0]+sdk.pushes[1], 2);
}

TEST_F(GuardDriver, LeftAckFailureIsSynchronousAndSuppressesRight) {
  ASSERT_NO_FATAL_FAILURE(start());
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  sdk.fail_push = 0;
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0], 2);
  EXPECT_EQ(sdk.pushes[1], 1);
  EXPECT_EQ(sdk.stops[0]+sdk.stops[1], 2);
}

TEST_F(GuardDriver, RightAckFailureStopsBoth) {
  ASSERT_NO_FATAL_FAILURE(start());
  sdk.fail_push = 1;
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0]+sdk.pushes[1], 4);
  EXPECT_EQ(sdk.stops[0]+sdk.stops[1], 2);
}

TEST_F(GuardDriver, InvalidTargetStopsWithoutWaitingForStatus) {
  ASSERT_NO_FATAL_FAILURE(start());
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  hw.set_command("right_joint7/position", double(NAN));
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0]+sdk.stops[1], 2);
  EXPECT_EQ(sdk.pushes[0]+sdk.pushes[1], 2);
}

TEST_F(GuardDriver, NoSecondWriteWithoutNewRead) {
  ASSERT_NO_FATAL_FAILURE(start());
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  ASSERT_EQ(hw.write(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0]+sdk.pushes[1], 4);
}

TEST_F(GuardDriver, ExpiredPositionBlocksWrite) {
  ASSERT_NO_FATAL_FAILURE(start());
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(25));
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0]+sdk.pushes[1], 2);
}

TEST_F(GuardDriver, ExpiredGuardBlocksReadDespiteGoodJoints) {
  guard_rate = "50";
  ASSERT_NO_FATAL_FAILURE(start());
  std::this_thread::sleep_for(std::chrono::milliseconds(45));
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0]+sdk.stops[1], 2);
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
}

TEST_F(GuardDriver, GuardErrorTriggersStopWithoutRosTick) {
  ASSERT_NO_FATAL_FAILURE(start());
  release(123);
  ASSERT_TRUE(waitForStop());
  EXPECT_EQ(hw.read(now, dt), Result::ERROR);
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.stops[0]+sdk.stops[1], 2);
}

TEST_F(GuardDriver, EmergencyBetweenReadAndWriteBlocksMotion) {
  ASSERT_NO_FATAL_FAILURE(start());
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  sdk.estop = true;
  release();
  ASSERT_TRUE(waitForStop());
  EXPECT_EQ(hw.write(now, dt), Result::ERROR);
  EXPECT_EQ(sdk.pushes[0]+sdk.pushes[1], 2);
}

TEST_F(GuardDriver, RightFsmFailureStopsWithoutAnotherCommand) {
  ASSERT_NO_FATAL_FAILURE(start());
  sdk.right_fsm_override = 32;
  release();
  ASSERT_TRUE(waitForStop());
  EXPECT_EQ(sdk.stops[0]+sdk.stops[1], 2);
}

TEST_F(GuardDriver, ManagedStopAndDisableAfterGuardFailure) {
  sdk.fsm = 24;
  auto_enable = "true";
  ASSERT_NO_FATAL_FAILURE(start());
  sdk.stop_rc[1] = 40102;
  release(123);
  ASSERT_TRUE(waitForStop());
  ASSERT_EQ(hw.on_error(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.disables, 1);
  EXPECT_EQ(sdk.fsm, 24);
  EXPECT_EQ(sdk.stops[1], 1);
  EXPECT_EQ(sdk.closed[0]+sdk.closed[1], 2u);
}

TEST_F(GuardDriver, GuardConnectionFailureRollsBackBeforeEnable) {
  sdk.fail_connect = 1;
  ASSERT_EQ(init(), Callback::SUCCESS);
  EXPECT_EQ(hw.on_configure(state), Callback::ERROR);
  EXPECT_EQ(sdk.closed[0], 1u);
  EXPECT_EQ(sdk.closed[1], 0u);
  EXPECT_EQ(sdk.enables + sdk.starts[0] + sdk.starts[1], 0);
}

TEST_F(GuardDriver, GuardModelMismatchClosesBoth) {
  sdk.bad_model_box = 1;
  ASSERT_EQ(init(), Callback::SUCCESS);
  EXPECT_EQ(hw.on_configure(state), Callback::ERROR);
  EXPECT_EQ(sdk.closed[0]+sdk.closed[1], 2u);
}

TEST_F(GuardDriver, FeedbackOnlyReportsDisabledCabinet) {
  sdk.fsm = 24;
  ASSERT_EQ(init("dual", false), Callback::SUCCESS);
  ASSERT_EQ(hw.on_configure(state), Callback::SUCCESS);
  ASSERT_EQ(hw.on_activate(state), Callback::SUCCESS);
  ASSERT_EQ(hw.read(now, dt), Result::OK);
  EXPECT_EQ(hw.write(now, dt), Result::OK);
  ASSERT_EQ(hw.on_shutdown(state), Callback::SUCCESS);
  EXPECT_EQ(sdk.enables + sdk.stops[0] + sdk.stops[1] + sdk.pushes[0] + sdk.pushes[1], 0);
  EXPECT_EQ(sdk.closes, 2);
}

TEST_F(GuardDriver, MalformedRateRejected) {
  guard_rate = "50Hz";
  EXPECT_EQ(init(), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}
TEST_F(GuardDriver, ZeroRateRejected) {
  guard_rate = "0";
  EXPECT_EQ(init(), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}
TEST_F(GuardDriver, InvalidAsyncSettingRejected) {
  async_io = "treu";
  EXPECT_EQ(init(), Callback::ERROR);
  EXPECT_EQ(sdk.connects, 0);
}

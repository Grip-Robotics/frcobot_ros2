#include "fairino_hardware/servo_j_streamer.hpp"
#include "fairino_hardware/servo_j_diagnostics.hpp"
#include "fairino_hardware/regulated_queue_feedback.hpp"
#include "robot_types.h"

#include <gtest/gtest.h>

#include <cmath>
#include <algorithm>
#include <limits>
#include <string>
#include <vector>
#include <sstream>
#include <unistd.h>
#include <condition_variable>
#include <future>
#include <stdexcept>

namespace
{

class FakeClock : public fairino_hardware::MonotonicClock
{
public:
  int64_t now_nanoseconds() override {return now;}

  int sleep_until(int64_t absolute_nanoseconds) override
  {
    deadlines.push_back(absolute_nanoseconds);
    if (sleep_error != 0) {
      return sleep_error;
    }
    now = absolute_nanoseconds + lateness;
    return 0;
  }

  int64_t now{1000000000LL};
  int64_t lateness{0};
  int sleep_error{0};
  std::vector<int64_t> deadlines;
};

class MockRobot : public fairino_hardware::ServoJRobot
{
public:
  int servo_move_start(int communication_type,
    const fairino_hardware::ServoStartSettings & settings) override
  {
    starts.push_back(settings);
    calls.push_back("start:" + std::to_string(communication_type));
    return start_error;
  }

  int servo_j(
    const std::array<double, 6> & joints_deg, float period_sec, int command_id,
    int communication_type) override
  {
    calls.push_back("servo:" + std::to_string(command_id));
    targets.push_back(joints_deg);
    periods.push_back(period_sec);
    communication_types.push_back(communication_type);
    if (clock != nullptr) {
      clock->now += servo_duration_nanoseconds;
    }
    return servo_error;
  }

  int stop_motion() override
  {
    calls.push_back("stop");
    return stop_error;
  }

  int servo_move_end(int communication_type) override
  {
    calls.push_back("end:" + std::to_string(communication_type));
    return end_error;
  }

  fairino_hardware::ServoJCallTiming last_servo_j_timing() const override
  {
    fairino_hardware::ServoJCallTiming timing;
    timing.lock_wait_nanoseconds = lock_wait_nanoseconds;
    timing.sdk_call_nanoseconds = servo_duration_nanoseconds;
    return timing;
  }

  std::vector<fairino_hardware::ServoStartSettings> starts;
  int start_error{0};
  int servo_error{0};
  int stop_error{0};
  int end_error{0};
  FakeClock * clock{nullptr};
  int64_t servo_duration_nanoseconds{0};
  int64_t lock_wait_nanoseconds{0};
  std::vector<std::string> calls;
  std::vector<std::array<double, 6>> targets;
  std::vector<float> periods;
  std::vector<int> communication_types;
};

// Shared state stays alive in a blocked callback even if an assertion exits the test.
class StalledCall
{
public:
  struct State
  {
    std::mutex mutex;
    std::condition_variable changed;
    bool entered{false};
    bool released{false};
  };
  ~StalledCall() {release();}
  std::function<void()> callback()
  {
    return [state = state_]() {
        std::unique_lock<std::mutex> lock(state->mutex);
        state->entered = true;
        state->changed.notify_all();
        state->changed.wait(lock, [&]() {return state->released;});
      };
  }
  bool wait_entered()
  {
    std::unique_lock<std::mutex> lock(state_->mutex);
    return state_->changed.wait_for(lock, std::chrono::seconds(2),
      [&]() {return state_->entered;});
  }
  void release()
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->released = true;
    state_->changed.notify_all();
  }
private:
  std::shared_ptr<State> state_ = std::make_shared<State>();
};

fairino_hardware::ServoJStreamRequest valid_request(size_t samples = 2)
{
  fairino_hardware::ServoJStreamRequest request;
  request.period_sec = 0.004;
  request.communication_type = 1;
  for (size_t sample = 0; sample < samples; ++sample) {
    for (size_t joint = 0; joint < 6; ++joint) {
      request.joints_deg.push_back(static_cast<double>(sample) * 0.5 + joint);
    }
  }
  return request;
}

TEST(ServoJStreamerValidation, RejectsMalformedAndUnsafeGoals)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  std::string reason;

  auto request = valid_request();
  request.joints_deg.pop_back();
  EXPECT_FALSE(streamer.validate(request, reason));

  request = valid_request();
  request.joints_deg[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(streamer.validate(request, reason));

  request = valid_request();
  request.joints_deg[6] = request.joints_deg[0] + 1.01;
  EXPECT_FALSE(streamer.validate(request, reason));

  request = valid_request();
  request.period_sec = 0.0;
  EXPECT_FALSE(streamer.validate(request, reason));

  request = valid_request();
  request.period_sec = 0.020;
  EXPECT_FALSE(streamer.validate(request, reason));

  request = valid_request();
  request.communication_type = 0;
  EXPECT_FALSE(streamer.validate(request, reason));
}

TEST(ServoJStreamerValidation, ChecksRoundedAccelerationOnScheduledSixMillisecondStream)
{
  using namespace fairino_hardware;
  MockRobot robot;
  FakeClock clock;
  ServoJStreamerConfig config;
  config.queue.enabled = true;
  config.queue.read = [](ServoJQueueSnapshot &) {return true;};
  config.sdk_cmdt_override_sec = .006;
  ServoJStreamer streamer(robot, clock, config);

  ServoJStreamRequest request;
  request.period_sec = .006006;
  request.communication_type = 1;
  request.joints_deg.assign((config.queue.prefix_samples + 1) * 6, -30.00049);
  std::string reason;
  // 0.0258 deg before serialization, 0.026 deg on the wire.
  request.joints_deg[request.joints_deg.size() - 6] = -30.02629;
  EXPECT_FALSE(streamer.validate(request, reason));
  EXPECT_NE(reason.find("Rounded ServoJ setpoints"), std::string::npos);
  EXPECT_NE(reason.find("joint J1"), std::string::npos);
  // 0.025 deg on the wire stays below 720 deg/s^2 on a 6 ms grid.
  request.joints_deg[request.joints_deg.size() - 6] = -30.0252;
  EXPECT_TRUE(streamer.validate(request, reason));

  config.maximum_joint_acceleration_deg_s2 = 900.0;
  ServoJStreamer higher_limit(robot, clock, config);
  request.joints_deg[request.joints_deg.size() - 6] = -30.0322;
  EXPECT_FALSE(streamer.validate(request, reason));
  EXPECT_TRUE(higher_limit.validate(request, reason));
  request.joints_deg[request.joints_deg.size() - 6] = -30.0332;
  EXPECT_FALSE(higher_limit.validate(request, reason));
  for (const double invalid : std::array<double, 4>{0.0, -1.0, NAN, INFINITY}) {
    config.maximum_joint_acceleration_deg_s2 = invalid;
    ServoJStreamer invalid_limit(robot, clock, config);
    EXPECT_FALSE(invalid_limit.validate(request, reason));
    EXPECT_EQ(reason, "invalid ServoJ driver configuration");
  }
  EXPECT_TRUE(robot.calls.empty());
}

void seal_native_state(ROBOT_STATE_PKG & state)
{
  state.data_len = sizeof(state) - 7;
  state.check_sum = 0;
  const auto * bytes = reinterpret_cast<const uint8_t *>(&state);
  for (size_t i = 0; i < sizeof(state) - sizeof(state.check_sum); ++i) {
    state.check_sum = static_cast<uint16_t>(state.check_sum + bytes[i]);
  }
}

class StationaryStart : public ::testing::Test
{
protected:
  using Feedback = fairino_hardware::RegulatedQueueFeedback;
  Feedback feedback;
  ROBOT_STATE_PKG state{};
  fairino_hardware::ServoJQueueSnapshot snapshot{};
  static constexpr int64_t origin = 1000000000LL;
  static constexpr int64_t deadline = origin + 120000000LL;

  void arm()
  {
    state = {};
    state.frame_head = 0x5a5a;
    state.motion_done = state.rbtEnableState = state.robot_state = state.program_state = 1;
    feedback.arm({0, -122.967, 0, 0, 0, 0}, deadline, origin);
  }

  void SetUp() override {arm();}

  void observe(int ms, double speed, double position = -122.967)
  {
    state.robotTime.millisecond = ms;
    ++state.frame_cnt;
    state.jt_cur_pos[1] = position;
    state.actual_qd[1] = speed;
    seal_native_state(state);
    feedback.observe(state, origin + ms * 1000000LL);
  }
};

TEST_F(StationaryStart, SpeedExcursionAfterAdmissionRequiresThreeFreshFrames)
{
  // J2 native history from the December 18 pick, followed by synthetic settling.
  state.frame_cnt = 121;
  observe(6, -0.261061, -122.951);
  observe(12, -0.261061, -122.954);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_FALSE(snapshot.settling);
  ++state.frame_cnt;
  observe(24, -0.500367, -122.959);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_TRUE(snapshot.settling);
  EXPECT_EQ(snapshot.queue_length, 0);
  observe(30, 0.1);
  observe(36, 0.2);
  feedback.observe(state, origin + 37000000LL);  // Duplicate SDK cache read.
  ++state.check_sum;
  feedback.observe(state, origin + 38000000LL);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_TRUE(snapshot.settling);
  EXPECT_EQ(snapshot.received_mono_ns, origin + 36000000LL);
  observe(42, -0.51);
  observe(48, 0.5);
  observe(54, -0.5);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_TRUE(snapshot.settling);
  observe(60, 0);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_FALSE(snapshot.settling);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::None);
}

TEST_F(StationaryStart, SpeedCannotHidePositionOrNonfiniteFaultOnAnotherAxis)
{
  state.jt_cur_pos[5] = 0.501;
  observe(6, 0.565633);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::JointState);
  EXPECT_NE(feedback.describe_latched_fault().find("J6:"), std::string::npos);
  arm();
  state.actual_qd[4] = std::numeric_limits<double>::quiet_NaN();
  observe(12, 0.565633);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::JointState);
  EXPECT_NE(feedback.describe_latched_fault().find("J5:"), std::string::npos);
  EXPECT_FALSE(feedback.read(snapshot));
}

TEST_F(StationaryStart, ControllerMustStayIdleAndHealthyDuringConfirmation)
{
  for (int failure : {0, 1, 2}) {
    SCOPED_TRACE(failure);
    arm();
    observe(6, 0.565633);
    if (failure == 0) {state.motion_done = 0;}
    if (failure == 1) {state.mc_queue_len = 1;}
    if (failure == 2) {state.EmergencyStop = 1;}
    observe(12, 0.1);
    EXPECT_EQ(feedback.fault(), Feedback::Fault::ControllerState);
    EXPECT_FALSE(feedback.read(snapshot));
  }
}

TEST_F(StationaryStart, ConfirmationCannotFinishInsideServoMoveStartLead)
{
  observe(82, -0.500367);
  observe(88, 0);
  observe(94, 0);
  observe(100, 0);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_TRUE(snapshot.settling);
  observe(106, -0.500367);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::JointState);
  EXPECT_FALSE(feedback.read(snapshot));
}

TEST(RegulatedQueueFeedback, MissingEndOnlyRecoversOnFreshStationaryNewGoal)
{
  using Feedback = fairino_hardware::RegulatedQueueFeedback;
  Feedback feedback;
  ROBOT_STATE_PKG state{};
  state.frame_head = 0x5a5a;
  state.motion_done = state.rbtEnableState = state.robot_state = state.program_state = 1;
  fairino_hardware::ServoUdpHealth udp{"ServoMoveEnd reply missing", 11, 1000, 1000, 1000000};
  auto observe = [&](int ms) {
      state.robotTime.millisecond = ms;
      ++state.frame_cnt;
      seal_native_state(state);
      feedback.observe(state, ms * 1000000LL, 0, udp);
    };
  fairino_hardware::ServoJQueueSnapshot snapshot{};
  feedback.arm({}, 200000000, 100000000);
  observe(99);
  observe(105);
  EXPECT_FALSE(feedback.read(snapshot));
  observe(111);
  ASSERT_TRUE(feedback.read(snapshot));
  observe(201);
  EXPECT_FALSE(feedback.read(snapshot));
  EXPECT_EQ(feedback.fault(), Feedback::Fault::Reply);
  EXPECT_NE(feedback.describe_latched_fault().find("session=11, ServoJ replies=1000/1000"),
    std::string::npos);
  feedback.arm({}, 300000000, 210000000);
  state.motion_done = 0;
  observe(220);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::Reply);
  state.motion_done = 1;
  feedback.arm({}, 300000000, 225000000);
  state.mc_queue_len = 1;
  observe(230);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::Reply);
  state.mc_queue_len = 0;
  feedback.arm({}, 300000000, 235000000);
  state.actual_qd[1] = 1.;
  observe(240);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::JointState);
  state.actual_qd[1] = 0.;
  feedback.arm({}, 300000000, 245000000);
  udp.missing_end_ns = 246000000;
  observe(250);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::Reply);
}

TEST(RegulatedQueueFeedback, CorruptFrameCannotRefreshFeedback)
{
  using Feedback = fairino_hardware::RegulatedQueueFeedback;
  Feedback feedback;
  ROBOT_STATE_PKG state{};
  state.frame_head = 0x5a5a;
  state.rbtEnableState = state.robot_state = state.program_state = 1;
  feedback.arm({}, 1000000000LL);
  for (int ms : {5, 10}) {
    ++state.frame_cnt;
    state.robotTime.millisecond = ms;
    seal_native_state(state);
    feedback.observe(state, 1000000000LL + ms * 1000000LL);
  }
  fairino_hardware::ServoJQueueSnapshot before{}, after{};
  ASSERT_TRUE(feedback.read(before));
  ++state.frame_cnt;
  state.robotTime.millisecond = 15;
  state.actual_qd[5] = 100.;
  seal_native_state(state);
  state.actual_qd[5] = 1020.97;
  ASSERT_FALSE(fairino_hardware::valid_native_state_snapshot(state));
  for (int ms : {15, 20}) {
    feedback.observe(state, 1000000000LL + ms * 1000000LL);
    EXPECT_EQ(feedback.fault(), Feedback::Fault::None);
    ASSERT_TRUE(feedback.read(after));
    EXPECT_EQ(after.received_mono_ns, before.received_mono_ns);
    EXPECT_EQ(after.sequence, before.sequence);
  }
  // A valid next frame restores progress. Non-finite speed still stops.
  state.robotTime.millisecond = 25;
  state.actual_qd[5] = 100.;
  seal_native_state(state);
  feedback.observe(state, 1025000000LL);
  ASSERT_TRUE(feedback.read(after));
  EXPECT_EQ(after.received_mono_ns, 1025000000LL);
  ++state.frame_cnt;
  state.robotTime.millisecond = 30;
  state.actual_qd[5] = std::numeric_limits<double>::infinity();
  seal_native_state(state);
  feedback.observe(state, 1030000000LL);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::JointState);
  EXPECT_FALSE(feedback.read(after));
}

TEST(RegulatedQueueFeedback, RejectsNativeFrameWithWrongHeaderLengthOrChecksum)
{
  ROBOT_STATE_PKG state{};
  state.frame_head = 0x5a5a;
  seal_native_state(state);
  ASSERT_TRUE(fairino_hardware::valid_native_state_snapshot(state));
  --state.frame_head;
  seal_native_state(state);
  EXPECT_FALSE(fairino_hardware::valid_native_state_snapshot(state));
  state.frame_head = 0x5a5a;
  seal_native_state(state);
  --state.data_len;
  EXPECT_FALSE(fairino_hardware::valid_native_state_snapshot(state));
  seal_native_state(state);
  ++state.check_sum;
  EXPECT_FALSE(fairino_hardware::valid_native_state_snapshot(state));
}

TEST(RegulatedQueueFeedback, RetainsFirstStationaryStartFaultAndClearsItAtNextArm)
{
  using Feedback = fairino_hardware::RegulatedQueueFeedback;
  Feedback feedback;
  ROBOT_STATE_PKG state{};
  state.robotTime.hour = 12;
  state.robotTime.minute = 0;
  state.robotTime.second = 0;
  state.frame_head = 0x5a5a;
  state.rbtEnableState = state.robot_state = state.program_state = 1;
  state.mc_queue_len = 21;
  feedback.arm({}, 1030000000LL);
  state.frame_cnt = 80;
  state.robotTime.millisecond = 10;
  state.actual_qd[5] = -210.05;
  seal_native_state(state);
  feedback.observe(state, 1010000000LL, 123456789LL);
  ASSERT_EQ(feedback.fault(), Feedback::Fault::JointState);
  state.frame_cnt = 81;
  state.robotTime.millisecond = 20;
  state.actual_qd[5] = -223.;
  seal_native_state(state);
  feedback.observe(state, 1020000000LL, 123456999LL);
  const auto message = feedback.describe_latched_fault();
  EXPECT_NE(message.find("J6: start position or speed outside stationary bounds"), std::string::npos);
  EXPECT_NE(message.find("reported_speed_deg_s=-210.05"), std::string::npos);
  EXPECT_NE(message.find("controller_ms_of_day=43200010"), std::string::npos);
  EXPECT_NE(message.find("queue=21"), std::string::npos);
  EXPECT_NE(message.find("received_ros_ns=123456789"), std::string::npos);
  EXPECT_EQ(message.find("-223"), std::string::npos);
  feedback.arm({}, 1030000000LL);
  EXPECT_EQ(feedback.describe_latched_fault(), "no pending feedback fault");
}

TEST(RegulatedQueueFeedback, FreezesNativeHistoryOnFirstFault)
{
  using Feedback = fairino_hardware::RegulatedQueueFeedback;
  Feedback feedback;
  ROBOT_STATE_PKG state{};
  state.frame_head = 0x5a5a;
  state.rbtEnableState = state.robot_state = state.program_state = 1;
  feedback.arm({}, 1000000000LL);
  auto observe = [&](int i, double position, double speed, bool valid = true) {
      state.robotTime.millisecond = i * 8;
      state.frame_cnt = i;
      state.jt_cur_pos[5] = position;
      state.actual_qd[5] = speed;
      seal_native_state(state);
      if (!valid) {++state.check_sum;}
      feedback.observe(state, 1000000000LL + i * 8000000LL);
    };
  for (int i = 1; i <= 8; ++i) {observe(i, -i, -162.5);}
  observe(8, -500, -999);  // repeated controller identity
  observe(9, -501, -999, false);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::None);
  observe(10, -95.2158, std::numeric_limits<double>::infinity());
  ASSERT_EQ(feedback.fault(), Feedback::Fault::JointState);
  const auto message = feedback.describe_latched_fault();
  EXPECT_NE(message.find("=[16/2/-2/-162.5,24/3/"), std::string::npos);
  EXPECT_NE(message.find("64/8/-8/-162.5,80/10/-95.2158/inf]"), std::string::npos);
  observe(11, -97, -225);
  EXPECT_EQ(feedback.describe_latched_fault(), message);
  feedback.arm({}, 1130000000LL);
  observe(15, -110, -225);
  const auto next = feedback.describe_latched_fault();
  EXPECT_NE(next.find("=[120/15/-110/-225]"), std::string::npos);
}

TEST(RegulatedQueueFeedback, AcceptsFiniteSpeedSpikesDuringMotion)
{
  using Feedback = fairino_hardware::RegulatedQueueFeedback;
  Feedback feedback;
  ROBOT_STATE_PKG state{};
  state.frame_head = 0x5a5a;
  state.rbtEnableState = state.robot_state = state.program_state = 1;
  state.mc_queue_len = 20;
  feedback.arm({}, 1000000000LL);
  auto observe = [&](int ms, double position, double speed) {
      state.robotTime.millisecond = ms;
      ++state.frame_cnt;
      state.jt_cur_pos[2] = position;
      state.actual_qd[2] = speed;
      seal_native_state(state);
      feedback.observe(state, 1000000000LL + ms * 1000000LL);
    };
  observe(5, -97.25, 160.531);
  observe(10, -96.12, 160.531);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::None);
  fairino_hardware::ServoJQueueSnapshot snapshot{};
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_EQ(snapshot.received_mono_ns, 1010000000LL);
  int ms = 10;
  for (double speed : {194.752, 210.0, -210.0}) {
    observe(ms += 5, -95.5, speed);
    EXPECT_EQ(feedback.fault(), Feedback::Fault::None);
    ASSERT_TRUE(feedback.read(snapshot));
    EXPECT_EQ(snapshot.received_mono_ns, 1000000000LL + ms * 1000000LL);
  }
  // Replay the last two positions and speeds from the Biogas-ZH J3 fault.
  observe(31, -56.3964, 33.6987);
  observe(37, -56.1689, 416.828);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_EQ(snapshot.received_mono_ns, 1037000000LL);
  observe(43, -55.94, -416.828);
  EXPECT_EQ(feedback.fault(), Feedback::Fault::None);
  ASSERT_TRUE(feedback.read(snapshot));
  EXPECT_EQ(snapshot.received_mono_ns, 1043000000LL);
}

TEST(ServoJStreamerExecution, UsesAbsoluteDeadlinesUdpAndIncreasingIds)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request(3);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.samples_requested, 3U);
  EXPECT_EQ(result.samples_sent, 3U);
  EXPECT_EQ(result.last_command_id, 3U);
  ASSERT_EQ(clock.deadlines.size(), 3U);
  EXPECT_EQ(clock.deadlines[1] - clock.deadlines[0], 4000000LL);
  EXPECT_EQ(clock.deadlines[2] - clock.deadlines[1], 4000000LL);
  EXPECT_EQ(
    robot.calls,
    (std::vector<std::string>{"start:1", "servo:1", "servo:2", "servo:3", "end:1"}));
  EXPECT_EQ(robot.communication_types, (std::vector<int>{1, 1, 1}));
  EXPECT_NEAR(robot.periods.front(), 0.004, 1.0e-7);
  EXPECT_DOUBLE_EQ(result.maximum_interval_sec, 0.004);

  const auto second_request = valid_request(1);
  ASSERT_TRUE(streamer.reserve(second_request, reason));
  const auto second_result = streamer.run_reserved(second_request);
  EXPECT_EQ(second_result.last_command_id, 4U);
}

TEST(ServoJStreamerCmdT, DefaultPreservesRequestedSdkPeriod)
{
  for (const double period : {0.004, 0.006, 0.006006, 0.016}) {
    MockRobot robot;
    FakeClock clock;
    fairino_hardware::ServoJStreamer streamer(robot, clock);
    auto request = valid_request(3);
    request.period_sec = period;
    std::string reason;
    ASSERT_TRUE(streamer.reserve(request, reason)) << reason;
    ASSERT_TRUE(streamer.run_reserved(request).success);
    for (const auto sdk_period : robot.periods) {
      EXPECT_EQ(sdk_period, static_cast<float>(period));
    }
    EXPECT_EQ(clock.deadlines.back() - clock.deadlines.front(),
      2 * std::llround(period * 1.0e9));
  }
}

TEST(ServoJStreamerSettings, LatchesStartupSettingsWithoutChangingSampleTiming)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamerConfig config;
  config.servo_start.filter_time_ms = 17;
  config.servo_start.joint_gains = {11.0, 12.0, 13.0, 14.0, -1.0, 16.0};
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  const auto expected = config.servo_start;
  config.servo_start.filter_time_ms = 99;
  config.servo_start.joint_gains[0] = 99.0;
  auto request = valid_request(3);
  request.period_sec = 0.005;
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason)) << reason;
  const auto result = streamer.run_reserved(request);
  ASSERT_TRUE(result.success);
  ASSERT_EQ(robot.starts.size(), 1U);
  EXPECT_EQ(robot.starts[0].filter_time_ms, expected.filter_time_ms);
  EXPECT_EQ(robot.starts[0].joint_gains, expected.joint_gains);
  EXPECT_EQ(clock.deadlines[1] - clock.deadlines[0], 5000000LL);
  EXPECT_EQ(clock.deadlines[2] - clock.deadlines[1], 5000000LL);
  EXPECT_EQ(robot.periods, std::vector<float>(3, 0.005F));
  std::ostringstream trace;
  streamer.write_trace(trace, request, result);
  EXPECT_NE(trace.str().find("\"servo_start_filter_time_ms\":17"), std::string::npos);
  EXPECT_NE(trace.str().find("\"servo_start_joint_gains\":[11,12,13,14,-1,16]"),
    std::string::npos);
}

TEST(ServoJStreamerSettings, InvalidSettingsCannotReserveOrStartStream)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamerConfig config;
  config.servo_start.joint_gains = {20.0};
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  std::string reason;
  EXPECT_FALSE(streamer.reserve(valid_request(), reason));
  EXPECT_NE(reason.find("six"), std::string::npos);
  EXPECT_TRUE(robot.calls.empty());
}

TEST(ServoJStreamerCmdT, OverrideKeepsLongHostClockTargetsAndFeedbackUnchanged)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamerConfig config;
  config.sdk_cmdt_override_sec = 0.006;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  auto request = valid_request(1);
  request.period_sec = 0.006006;
  request.joints_deg.assign(300001 * 6, 0.0);  // >30 minutes of virtual stationary time.
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason)) << reason;
  config.sdk_cmdt_override_sec = 0.005;  // The copied configuration cannot mutate an active stream.
  uint64_t last_feedback = 0;
  const auto result = streamer.run_reserved(request,
    [&](uint64_t sent, uint64_t command, int64_t origin) {
      last_feedback = sent;
      EXPECT_EQ(sent, command);
      EXPECT_EQ(origin, 123456789LL);
    }, []() {return 123456789LL;});
  ASSERT_TRUE(result.success);
  ASSERT_EQ(robot.periods.size(), 300001U);
  ASSERT_EQ(clock.deadlines.size(), robot.periods.size());
  for (size_t i = 0; i < robot.periods.size(); ++i) {
    EXPECT_EQ(robot.periods[i], static_cast<float>(0.006));
    EXPECT_EQ(clock.deadlines[i], 1000000000LL + static_cast<int64_t>(i) * 6006000LL);
    EXPECT_EQ(robot.targets[i], (std::array<double, 6>{}));
  }
  EXPECT_EQ(last_feedback, result.samples_sent);
  EXPECT_DOUBLE_EQ(result.maximum_interval_sec, request.period_sec);
  EXPECT_EQ(result.missed_deadlines, 0U);
}

TEST(ServoJStreamerCmdT, RejectsInvalidOverrideBeforeAnyRobotCall)
{
  for (const double override_value : {-0.001, 0.000999, 0.016001,
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    MockRobot robot;
    FakeClock clock;
    fairino_hardware::ServoJStreamerConfig config;
    config.sdk_cmdt_override_sec = override_value;
    fairino_hardware::ServoJStreamer streamer(robot, clock, config);
    std::string reason;
    EXPECT_FALSE(streamer.reserve(valid_request(), reason));
    EXPECT_FALSE(streamer.active());
    EXPECT_TRUE(robot.calls.empty());
    EXPECT_TRUE(clock.deadlines.empty());
  }
}

TEST(ServoJStreamerCmdT, NewReservationCannotRelabelPreviousResultTrace)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto first = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(first, reason));
  const auto result = streamer.run_reserved(first);
  ASSERT_TRUE(result.success);
  auto second = valid_request();
  second.period_sec = 0.006006;
  ASSERT_TRUE(streamer.reserve(second, reason));
  std::ostringstream out;
  streamer.write_trace(out, first, result);
  const std::string key = "\"sdk_cmdt_sec\":";
  const auto pos = out.str().find(key);
  ASSERT_NE(pos, std::string::npos);
  EXPECT_DOUBLE_EQ(std::stod(out.str().substr(pos + key.size())), first.period_sec);
  streamer.request_cancel();
  EXPECT_TRUE(streamer.run_reserved(second).cancelled);
}

TEST(ServoJStreamerCmdT, OverrideDoesNotChangeRevisionClockOrCancellation)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamerConfig config;
  config.sdk_cmdt_override_sec = 0.006;
  config.feedback_period_sec = 0.0;
  config.trace_capacity = 2;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  auto request = valid_request(100);
  request.period_sec = 0.006006;
  request.goal_id = "separate-cmdt";
  const auto full = valid_request(300);
  uint64_t revision = 0;
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  const auto result = streamer.run_reserved(request,
    [&](uint64_t sent, uint64_t, int64_t) {
      if (revision == 0 && sent == 1) {
        std::vector<double> tail(full.joints_deg.begin() + 60 * 6,
          full.joints_deg.begin() + 180 * 6);
        ASSERT_TRUE(streamer.replace_tail(request.goal_id, 0, 60, tail, revision, reason));
      } else if (revision == 1 && sent == 90) {
        std::vector<double> tail(full.joints_deg.begin() + 150 * 6, full.joints_deg.end());
        ASSERT_TRUE(streamer.replace_tail(request.goal_id, 1, 150, tail, revision, reason));
      }
      if (sent == 200) {streamer.request_cancel();}
    });
  ASSERT_TRUE(result.cancelled);
  ASSERT_EQ(revision, 2U);
  ASSERT_EQ(robot.targets.size(), 200U);
  for (size_t i = 0; i < robot.targets.size(); ++i) {
    EXPECT_DOUBLE_EQ(robot.targets[i][0], full.joints_deg[i * 6]);
    EXPECT_EQ(robot.periods[i], static_cast<float>(0.006));
    EXPECT_EQ(clock.deadlines[i], 1000000000LL + static_cast<int64_t>(i) * 6006000LL);
  }
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "start:1"), 1);
  EXPECT_EQ(robot.calls[robot.calls.size() - 2], "stop");
  EXPECT_EQ(robot.calls.back(), "end:1");
  std::ostringstream out;
  streamer.write_trace(out, request, result);
  const std::string trace = out.str();
  for (const auto & field : std::vector<std::pair<std::string, double>>{
      {"period_sec", 0.006006}, {"sdk_cmdt_sec", 0.006},
      {"sdk_cmdt_float_sec", static_cast<double>(static_cast<float>(0.006))}})
  {
    const auto key = "\"" + field.first + "\":";
    const auto pos = trace.find(key);
    ASSERT_NE(pos, std::string::npos);
    EXPECT_DOUBLE_EQ(std::stod(trace.substr(pos + key.size())), field.second);
  }
  EXPECT_NE(trace.find("\"sdk_cmdt_override_active\":true"), std::string::npos);
  EXPECT_NE(trace.find("\"buffer_revision\":2"), std::string::npos);
}

TEST(ServoJStreamerExecution, RejectsASecondActiveStream)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  EXPECT_FALSE(streamer.reserve(request, reason));
  EXPECT_NE(reason.find("already active"), std::string::npos);
  streamer.cancel_and_stop();
  const auto result = streamer.run_reserved(request);
  EXPECT_TRUE(result.cancelled);
}

TEST(ServoJStreamerExecution, CancellationStopsThenEndsAndReportsProgress)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request(3);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(
    request, [&streamer](uint64_t samples_sent, uint64_t, int64_t) {
      if (samples_sent == 1) {
        streamer.cancel_and_stop();
      }
    });

  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.cancelled);
  EXPECT_EQ(result.samples_requested, 3U);
  EXPECT_EQ(result.samples_sent, 1U);
  EXPECT_EQ(robot.calls, (std::vector<std::string>{"start:1", "servo:1", "stop", "end:1"}));
}

TEST(ServoJStreamerExecution, SdkFailureStopsThenEnds)
{
  MockRobot robot;
  robot.servo_error = 42;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.controller_error, 42);
  EXPECT_EQ(result.samples_sent, 0U);
  EXPECT_EQ(robot.calls, (std::vector<std::string>{"start:1", "servo:1", "stop", "end:1"}));
}

TEST(ServoJStreamerExecution, TimingFailureStopsBeforeSendingLateCommand)
{
  MockRobot robot;
  FakeClock clock;
  // Above the default 8 ms fatal budget (two 4 ms periods).
  clock.lateness = 9000000LL;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.missed_deadlines, 1U);
  EXPECT_EQ(result.samples_sent, 0U);
  EXPECT_EQ(robot.calls, (std::vector<std::string>{"start:1", "stop", "end:1"}));
  EXPECT_NE(
    result.message.find("command deadline exceeded maximum lateness"), std::string::npos);
  EXPECT_NE(result.message.find("sample_index=0"), std::string::npos);
  EXPECT_NE(result.message.find("wake_lateness_ms=9.000"), std::string::npos);
  EXPECT_NE(result.message.find("sdk_call_ms=0.000"), std::string::npos);
  EXPECT_NE(result.message.find("missed_deadlines=1"), std::string::npos);
}

TEST(ServoJStreamerExecution, LatenessWithinFatalBudgetOnlyCountsMisses)
{
  MockRobot robot;
  FakeClock clock;
  // Above the miss tolerance but below the default 8 ms fatal budget.
  clock.lateness = 5000000LL;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.samples_sent, 2U);
  EXPECT_EQ(result.missed_deadlines, 2U);
}

TEST(ServoJStreamerExecution, NonPositiveMaximumLatenessFallsBackToOnePeriod)
{
  MockRobot robot;
  FakeClock clock;
  // Below the 8 ms default but above one 4 ms period.
  clock.lateness = 5000000LL;
  fairino_hardware::ServoJStreamerConfig config;
  config.maximum_lateness_sec = 0.0;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 0U);
  EXPECT_EQ(robot.calls, (std::vector<std::string>{"start:1", "stop", "end:1"}));
}

TEST(ServoJStreamerExecution, TimingMetricsIncludeSdkAndMutexDelay)
{
  MockRobot robot;
  FakeClock clock;
  robot.clock = &clock;
  robot.servo_duration_nanoseconds = 9000000LL;
  robot.lock_wait_nanoseconds = 1500000LL;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 1U);
  EXPECT_EQ(result.missed_deadlines, 1U);
  EXPECT_EQ(robot.calls, (std::vector<std::string>{"start:1", "servo:1", "stop", "end:1"}));
  EXPECT_NE(
    result.message.find("SDK command completed after maximum lateness"), std::string::npos);
  EXPECT_NE(result.message.find("sdk_call_ms=9.000"), std::string::npos);
  EXPECT_NE(result.message.find("lock_wait_ms=1.500"), std::string::npos);
}

TEST(ServoJStreamerExecution, StartFailureStillStopsThenEnds)
{
  MockRobot robot;
  robot.start_error = 7;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_EQ(result.controller_error, 7);
  EXPECT_EQ(robot.calls, (std::vector<std::string>{"start:1", "stop", "end:1"}));
}

TEST(ServoJStreamerExecution, EndFailureStopsThenRetriesEnd)
{
  MockRobot robot;
  robot.end_error = 8;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request(1);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));

  const auto result = streamer.run_reserved(request);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.controller_error, 8);
  EXPECT_EQ(
    robot.calls,
    (std::vector<std::string>{"start:1", "servo:1", "end:1", "stop", "end:1"}));
}

TEST(ServoJStreamerExecution, LatchesRosTimeAfterFirstSendAndRepeatsAcrossFeedback)
{
  MockRobot robot;
  FakeClock clock;
  robot.clock = &clock;
  // Model the observed late worker start without any debug instrumentation.
  clock.now += 868000000LL;
  robot.servo_duration_nanoseconds = 1000000LL;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request(40);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  const int64_t ros_epoch = 1788791974000000000LL;
  std::vector<int64_t> starts;
  int clock_reads = 0;
  const auto result = streamer.run_reserved(
    request,
    [&starts](uint64_t, uint64_t, int64_t stream_start) {starts.push_back(stream_start);},
    [&]() {++clock_reads; return ros_epoch + clock.now;});

  ASSERT_TRUE(result.success);
  ASSERT_GT(starts.size(), 1U);
  EXPECT_EQ(clock_reads, 1);
  for (const auto start : starts) {
    EXPECT_EQ(start, ros_epoch + 1869000000LL);
  }

  // A following goal gets its own origin, not the previous goal's timestamp.
  ASSERT_TRUE(streamer.reserve(request, reason));
  const auto previous_start = starts.back();
  starts.clear();
  ASSERT_TRUE(streamer.run_reserved(
    request,
      [&starts](uint64_t, uint64_t, int64_t start) {starts.push_back(start);},
      [&]() {++clock_reads; return ros_epoch + clock.now;}).success);
  EXPECT_EQ(clock_reads, 2);
  EXPECT_GT(starts.front(), previous_start);
}

TEST(ServoJStreamerExecution, FailedFirstSendDoesNotAnnounceStreamStart)
{
  MockRobot robot;
  FakeClock clock;
  robot.servo_error = 7;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  const auto request = valid_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  int clock_reads = 0;
  int feedback_count = 0;
  const auto result = streamer.run_reserved(
    request,
    [&](uint64_t, uint64_t, int64_t) {++feedback_count;},
    [&]() {++clock_reads; return 123456789LL;});
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 0U);
  EXPECT_EQ(clock_reads, 0);
  EXPECT_EQ(feedback_count, 0);
}


TEST(ServoJStreamerExecution, FutureRevisionPreservesPrefixAndSingleMotionSession)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  auto request = valid_request(100);
  request.goal_id = "root";
  std::string reason;
  uint64_t revision = 0;
  ASSERT_TRUE(streamer.reserve(request, reason));
  auto longer = valid_request(150);
  std::vector<double> tail(longer.joints_deg.begin() + 60 * 6, longer.joints_deg.end());
  const auto result = streamer.run_reserved(request, [&](uint64_t sent, uint64_t, int64_t) {
        if (sent == 1) {
          EXPECT_FALSE(streamer.replace_tail("wrong", 0, 60, tail, revision, reason));
          EXPECT_TRUE(streamer.replace_tail("root", 0, 60, tail, revision, reason));
          EXPECT_EQ(revision, 1U);
          EXPECT_FALSE(streamer.replace_tail("root", 0, 60, tail, revision, reason));
          auto bad = tail;
          bad[0] += 10;
          EXPECT_FALSE(streamer.replace_tail("root", 1, 60, bad, revision, reason));
          EXPECT_FALSE(streamer.replace_tail("root", 1, 2, tail, revision, reason));
        }
  });
  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.samples_sent, 150U);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "start:1"), 1);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "end:1"), 1);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 0);
  for (size_t i = 0; i < robot.targets.size(); ++i) {
    EXPECT_DOUBLE_EQ(robot.targets[i][0], longer.joints_deg[i * 6]);
  }
  EXPECT_FALSE(streamer.replace_tail("root", 1, 60, tail, revision, reason));
}

TEST(ServoJStreamerExecution, RejectedRevisionKeepsOriginalFallback)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  auto request = valid_request(80);
  request.goal_id = "root";
  std::string reason;
  uint64_t revision = 0;
  ASSERT_TRUE(streamer.reserve(request, reason));
  const auto result = streamer.run_reserved(request, [&](uint64_t sent, uint64_t, int64_t) {
        if (sent == 1) {
          EXPECT_FALSE(streamer.replace_tail("root", 0, 60, {NAN}, revision, reason));
        }
  });
  EXPECT_TRUE(result.success);
  ASSERT_EQ(robot.targets.size(), 80U);
  EXPECT_DOUBLE_EQ(robot.targets.back()[0], request.joints_deg[79 * 6]);
}


TEST(ServoJStreamerExecution, RollingRevisionsKeepGlobalSampleClock)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  auto request = valid_request(100);
  request.goal_id = "rolling";
  auto full = valid_request(300);
  std::string reason;
  uint64_t revision = 0;
  ASSERT_TRUE(streamer.reserve(request, reason));
  const auto result = streamer.run_reserved(request, [&](uint64_t sent, uint64_t, int64_t) {
        if (revision == 0 && sent == 1) {
          std::vector<double> tail(full.joints_deg.begin() + 60 * 6,
          full.joints_deg.begin() + 180 * 6);
          ASSERT_TRUE(streamer.replace_tail("rolling", 0, 60, tail, revision, reason));
        } else if (revision == 1 && sent > 60) {
          std::vector<double> tail(full.joints_deg.begin() + 150 * 6, full.joints_deg.end());
          ASSERT_TRUE(streamer.replace_tail("rolling", 1, 150, tail, revision, reason));
        }
  });
  ASSERT_TRUE(result.success);
  ASSERT_EQ(revision, 2U);
  ASSERT_EQ(result.samples_sent, 300U);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "start:1"), 1);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 0);
  for (size_t i = 0; i < robot.targets.size(); ++i) {
    EXPECT_DOUBLE_EQ(robot.targets[i][0], full.joints_deg[i * 6]);
  }
}

TEST(ServoJStreamerDiagnostics, BoundedRingRetainsSentSamplesAfterTailRevisionAndCancel)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamerConfig config;
  config.trace_capacity = 4;
  config.feedback_period_sec = 0;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  auto request = valid_request(100);
  request.goal_id = "trace-goal";
  auto revised = valid_request(150);
  std::string reason;
  uint64_t revision = 0;
  ASSERT_TRUE(streamer.reserve(request, reason));
  auto result = streamer.run_reserved(request, [&](uint64_t sent, uint64_t, int64_t) {
        if (sent == 1) {
          std::vector<double> tail(revised.joints_deg.begin() + 60 * 6, revised.joints_deg.end());
          ASSERT_TRUE(streamer.replace_tail(request.goal_id, 0, 60, tail, revision, reason));
        }
        if (sent == 70) {streamer.request_cancel();}
  }, []() {return 123456789LL;});
  ASSERT_TRUE(result.cancelled);
  ASSERT_EQ(result.samples_sent, 70U);
  ASSERT_EQ(robot.targets.size(), 70U);
  std::ostringstream out;
  streamer.write_trace(out, request, result);
  const auto trace = out.str();
  EXPECT_NE(trace.find("\"stream_start_ros_ns\":123456789"), std::string::npos);
  EXPECT_NE(trace.find("\"trace_records_overwritten\":66"), std::string::npos);
  EXPECT_EQ(trace.find("\"sample_index\":65,"), std::string::npos);
  EXPECT_NE(trace.find("\"sample_index\":66,\"buffer_revision\":1,\"command_id\":67"),
      std::string::npos);
  EXPECT_NE(trace.find("\"sample_index\":69,\"buffer_revision\":1,\"command_id\":70"),
      std::string::npos);
  EXPECT_NE(trace.find("\"joints_deg\":[34.5,35.5,36.5,37.5,38.5,39.5]"), std::string::npos);
  EXPECT_EQ(std::count(trace.begin(), trace.end(), '\n'), 5);
  // Existing absolute pacing and cleanup order are unchanged by capture.
  EXPECT_EQ(clock.deadlines.back(), 1000000000LL + 69 * 4000000LL);
  EXPECT_EQ(robot.calls[robot.calls.size() - 2], "stop");
  EXPECT_EQ(robot.calls.back(), "end:1");
}

TEST(ServoJStreamerDiagnostics, DistinguishesFailedSdkAttemptFromUnsentLateSample)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamerConfig config;
  config.trace_capacity = 2;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  const auto request = valid_request();
  std::string reason;
  robot.servo_error = 7;
  ASSERT_TRUE(streamer.reserve(request, reason));
  auto result = streamer.run_reserved(request);
  std::ostringstream failed;
  streamer.write_trace(failed, request, result);
  EXPECT_NE(failed.str().find("\"sdk_attempted\":true,\"sdk_error\":7"), std::string::npos);
  EXPECT_NE(failed.str().find("\"samples_sent\":0"), std::string::npos);

  robot.servo_error = 0;
  clock.lateness = 9000000;
  ASSERT_TRUE(streamer.reserve(request, reason));
  result = streamer.run_reserved(request);
  std::ostringstream late;
  streamer.write_trace(late, request, result);
  EXPECT_NE(late.str().find("\"command_id\":-1,\"sdk_attempted\":false"), std::string::npos);
  EXPECT_NE(late.str().find("\"trace_records_total\":1"), std::string::npos);
  EXPECT_EQ(robot.targets.size(), 1U);  // No late command reached the SDK.
}

TEST(ServoJStreamerDiagnostics, DisabledCaptureAndSummaryDoNotDumpSamples)
{
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamer streamer(robot, clock);
  auto request = valid_request();
  request.goal_id = "quoted\"goal\n";
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  const auto result = streamer.run_reserved(request);
  std::ostringstream out;
  streamer.write_trace(out, request, result);
  EXPECT_NE(out.str().find("quoted\\\"goal\\u000a"), std::string::npos);
  EXPECT_EQ(out.str().find("\"event\":\"servo_sample\""), std::string::npos);
  EXPECT_NE(out.str().find("\"trace_capacity\":0"), std::string::npos);
}

TEST(ServoJStreamerDiagnostics, BlockedWriterDropsExcessAndDrainsOnShutdown)
{
  std::promise<void> writing, release;
  auto gate = release.get_future().share();
  size_t written = 0;
  {
    fairino_hardware::AsyncStateTrace trace([&](const auto &) {
        if (!written++) {writing.set_value(); gate.wait();}
        return true;
      });
    auto started = writing.get_future();
    while (!trace.offer("first")) {std::this_thread::yield();}
    const auto initial_drops = trace.dropped();
    if (started.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
      release.set_value();
      FAIL() << "trace writer did not start";
    }
    for (int i = 0; i < 150; ++i) {trace.offer("row");}
    EXPECT_EQ(trace.dropped() - initial_drops, 22U);
    release.set_value();
  }
  EXPECT_EQ(written, 129U);
}

TEST(ServoJStreamerDiagnostics, JsonFileRotationBoundsRetentionAndNonfiniteIsNull)
{
  char directory[] = "/tmp/servo-diagnostics-XXXXXX";
  ASSERT_NE(mkdtemp(directory), nullptr);
  const std::filesystem::path path = std::filesystem::path(directory) / "state.jsonl";
  fairino_hardware::BoundedJsonlFile writer(path.string(), 16);
  EXPECT_TRUE(writer.append("{\"row\":1}"));
  EXPECT_TRUE(writer.append("{\"row\":2}"));
  EXPECT_TRUE(writer.append("{\"row\":3}"));
  EXPECT_FALSE(writer.append(std::string(17, 'x')));
  std::ifstream current(path), previous(path.string() + ".1");
  std::string value;
  std::getline(current, value);
  EXPECT_EQ(value, "{\"row\":3}");
  std::getline(previous, value);
  EXPECT_EQ(value, "{\"row\":2}");
  EXPECT_LE(std::filesystem::file_size(path), 16U);
  std::ostringstream number;
  fairino_hardware::json_number(number, NAN);
  EXPECT_EQ(number.str(), "null");
  std::filesystem::remove_all(directory);
}

TEST(ServoJFeedback, StalledPublisherAllowsCompletionAndDoesNotRelabelNextSession)
{
  fairino_hardware::ServoJFeedbackPublisher publisher;
  StalledCall stalled;
  auto old_calls = std::make_shared<std::atomic<int>>(0);
  auto new_calls = std::make_shared<std::atomic<int>>(0);
  auto old = publisher.start([old_calls, block = stalled.callback()](
      uint64_t sent, uint64_t command, int64_t start) {
      EXPECT_EQ(sent, 1U);
      EXPECT_EQ(command, 11U);
      EXPECT_EQ(start, 111);
      ++*old_calls;
      block();
    });
  old->offer(1, 11, 111);
  ASSERT_TRUE(stalled.wait_entered());
  MockRobot robot;
  FakeClock clock;
  fairino_hardware::ServoJStreamerConfig config;
  config.feedback_period_sec = 0;
  config.trace_capacity = 4;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  auto request = valid_request(1000);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  auto sender = std::async(std::launch::async, [&]() {
      return streamer.run_reserved(request, [&](uint64_t n, uint64_t id, int64_t start) {
          old->offer(n, id, start);
        }, []() {return 222;});
    });
  const auto status = sender.wait_for(std::chrono::seconds(2));
  if (status != std::future_status::ready) {stalled.release();}
  ASSERT_EQ(status, std::future_status::ready);
  auto result = sender.get();
  result.feedback_publication = old->close();
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.samples_sent, 1000U);
  EXPECT_EQ(result.last_command_id, 1000U);
  EXPECT_EQ(result.missed_deadlines, 0U);
  EXPECT_DOUBLE_EQ(result.maximum_interval_sec, request.period_sec);
  EXPECT_GT(result.feedback_publication.coalesced, 900U);
  EXPECT_GT(result.feedback_publication.publication_begin_ns,
    result.feedback_publication.publication_end_ns);
  std::ostringstream trace;
  streamer.write_trace(trace, request, result);
  EXPECT_NE(trace.str().find("\"in_flight_at_close\":true"), std::string::npos);

  // A new stream and its result finish while the old goal is still publishing.
  auto next = publisher.start([new_calls](uint64_t, uint64_t, int64_t) {++*new_calls;});
  ASSERT_TRUE(streamer.reserve(valid_request(2), reason));
  const auto second = streamer.run_reserved(valid_request(2),
    [&](uint64_t n, uint64_t id, int64_t start) {next->offer(n, id, start);});
  next->close();
  EXPECT_TRUE(second.success);
  EXPECT_EQ(second.last_command_id, 1002U);
  EXPECT_EQ(new_calls->load(), 0);
  stalled.release();
  publisher.shutdown();
  EXPECT_EQ(old_calls->load(), 1);
  EXPECT_EQ(new_calls->load(), 0);  // Closed sessions do not flush pending progress.
}

TEST(ServoJFeedback, CoalescesToLatestValueAndContainsPublisherExceptions)
{
  fairino_hardware::ServoJFeedbackPublisher publisher;
  StalledCall stalled;
  auto old = publisher.start([block = stalled.callback()](uint64_t, uint64_t, int64_t) {block();});
  old->offer(1, 1, 1);
  ASSERT_TRUE(stalled.wait_entered());
  old->close();
  auto delivered = std::make_shared<std::promise<void>>();
  auto delivery = delivered->get_future();
  auto next = publisher.start([delivered](uint64_t sent, uint64_t command, int64_t start) {
      EXPECT_EQ(sent, 300U);
      EXPECT_EQ(command, 400U);
      EXPECT_EQ(start, 500);
      delivered->set_value();
      throw std::runtime_error("mock DDS failure");
    });
  next->offer(100, 200, 500);
  next->offer(300, 400, 500);
  stalled.release();
  ASSERT_EQ(delivery.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  publisher.shutdown();
  const auto stats = next->close();
  EXPECT_EQ(stats.coalesced, 1U);
  EXPECT_EQ(stats.exceptions, 1U);
  EXPECT_EQ(stats.published, 0U);
  EXPECT_GE(stats.publication_end_ns, stats.publication_begin_ns);
}

TEST(ServoJFeedback, StalledPublicationDoesNotDelayCancelOrSdkFaultResults)
{
  for (const bool cancel : {false, true}) {
    fairino_hardware::ServoJFeedbackPublisher publisher;
    StalledCall stalled;
    auto session = publisher.start([block = stalled.callback()](uint64_t, uint64_t, int64_t) {block();});
    session->offer(1, 1, 1);
    ASSERT_TRUE(stalled.wait_entered());
    MockRobot robot;
    FakeClock clock;
    fairino_hardware::ServoJStreamerConfig config;
    config.feedback_period_sec = 0;
    fairino_hardware::ServoJStreamer streamer(robot, clock, config);
    auto request = valid_request(20);
    std::string reason;
    ASSERT_TRUE(streamer.reserve(request, reason));
    auto sender = std::async(std::launch::async, [&]() {
        return streamer.run_reserved(request, [&](uint64_t n, uint64_t id, int64_t start) {
            session->offer(n, id, start);
            if (n == 2) {
              // State-fault/staleness watchdogs and action cancel use this same stop path.
              if (cancel) {streamer.cancel_and_stop();} else {robot.servo_error = 42;}
            }
          });
      });
    const auto status = sender.wait_for(std::chrono::seconds(2));
    if (status != std::future_status::ready) {stalled.release();}
    ASSERT_EQ(status, std::future_status::ready);
    const auto result = sender.get();
    session->close();
    EXPECT_FALSE(result.success);
    EXPECT_EQ(result.cancelled, cancel);
    EXPECT_EQ(result.samples_sent, 2U);
    EXPECT_EQ(result.controller_error, cancel ? 0 : 42);
    ASSERT_GE(robot.calls.size(), 2U);
    EXPECT_EQ(robot.calls[robot.calls.size() - 2], "stop");
    EXPECT_EQ(robot.calls.back(), "end:1");
  }
}

TEST(ServoJFeedback, SdkStallStillTripsDeadlineAndRecordsSendStage)
{
  class StalledRobot : public MockRobot
  {
  public:
    std::function<void()> stall;
    int servo_j(const std::array<double, 6> & q, float period, int id, int type) override
    {
      stall();
      return MockRobot::servo_j(q, period, id, type);
    }
  } robot;
  StalledCall sdk;
  robot.stall = sdk.callback();
  FakeClock clock;
  robot.clock = &clock;
  robot.servo_duration_nanoseconds = 325090000;
  fairino_hardware::ServoJStreamerConfig config;
  config.trace_capacity = 4;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  auto request = valid_request(10);
  request.period_sec = 0.006;
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  auto sender = std::async(std::launch::async, [&]() {return streamer.run_reserved(request);});
  const bool entered = sdk.wait_entered();
  if (!entered) {sdk.release();}
  ASSERT_TRUE(entered);
  EXPECT_EQ(sender.wait_for(std::chrono::milliseconds(10)), std::future_status::timeout);
  sdk.release();
  const auto result = sender.get();
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 1U);
  EXPECT_EQ(result.missed_deadlines, 1U);
  EXPECT_NE(result.message.find("SDK command completed after maximum lateness"), std::string::npos);
  EXPECT_EQ(robot.calls, (std::vector<std::string>{"start:1", "servo:1", "stop", "end:1"}));
  std::ostringstream out;
  streamer.write_trace(out, request, result);
  EXPECT_NE(out.str().find("\"sdk_enter_mono_ns\":1000000000"), std::string::npos);
  EXPECT_NE(out.str().find("\"sdk_return_mono_ns\":1325090000"), std::string::npos);
  EXPECT_NE(out.str().find("\"feedback_handoff_begin_mono_ns\":0"), std::string::npos);
}

TEST(ServoJStreamerDiagnostics, SeparatesFirstRosClockReadFromSdkAndHandoff)
{
  MockRobot robot;
  FakeClock clock;
  robot.clock = &clock;
  robot.servo_duration_nanoseconds = 1000000;
  fairino_hardware::ServoJStreamerConfig config;
  config.trace_capacity = 1;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  const auto request = valid_request(1);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  const auto result = streamer.run_reserved(request,
    [&](uint64_t, uint64_t, int64_t) {clock.now += 10000;},
    [&]() {clock.now += 2000000; return 123;});
  ASSERT_TRUE(result.success);
  std::ostringstream out;
  streamer.write_trace(out, request, result);
  EXPECT_NE(out.str().find("\"sdk_return_mono_ns\":1001000000"), std::string::npos);
  EXPECT_NE(out.str().find("\"return_mono_ns\":1003000000"), std::string::npos);
  EXPECT_NE(out.str().find("\"feedback_handoff_begin_mono_ns\":1003000000"), std::string::npos);
  EXPECT_NE(out.str().find("\"feedback_handoff_end_mono_ns\":1003010000"), std::string::npos);
  EXPECT_NE(out.str().find("\"loop_end_mono_ns\":1003010000"), std::string::npos);
}

class QueueModelRobot : public MockRobot
{
public:
  explicit QueueModelRobot(FakeClock & source) : origin(source.now) {clock = &source;}
  int servo_move_start(int communication_type,
    const fairino_hardware::ServoStartSettings & settings) override
  {
    started_at = clock->now;
    clock->now += start_duration_ns;
    return MockRobot::servo_move_start(communication_type, settings);
  }
  int servo_j(const std::array<double, 6> & joints, float period, int id, int type) override
  {
    const auto sent = clock->now;
    const auto arrival = std::max(sent, last_arrival) + transport_service_ns;
    last_arrival = arrival;
    arrivals.push_back(arrival);
    maximum_reply_ns = std::max(maximum_reply_ns, arrival - sent);
    execution_end = std::max(execution_end, arrival) + consumption_ns * std::llround(period / .006);
    commands.emplace_back(sent, execution_end);
    return MockRobot::servo_j(joints, period, id, type);
  }
  int servo_move_end(int type) override
  {
    ended_at = clock->now;
    return MockRobot::servo_move_end(type);
  }
  bool read(fairino_hardware::ServoJQueueSnapshot & out)
  {
    const int64_t arrival = origin + ((clock->now - origin) / 10000000LL) * 10000000LL;
    if (arrival != snapshot.received_mono_ns) {
      snapshot.received_mono_ns = arrival;
      snapshot.sequence = 1 + static_cast<uint64_t>((arrival - origin) / 10000000LL);
      snapshot.queue_length = 0;
      for (size_t i = 0; i < commands.size(); ++i) {
        if (arrivals[i] < arrival && commands[i].second > arrival) {++snapshot.queue_length;}
      }
    }
    out = snapshot;
    if (alter) {alter(out);}
    return available;
  }
  fairino_hardware::ServoJStreamerConfig config()
  {
    fairino_hardware::ServoJStreamerConfig result;
    result.sdk_cmdt_override_sec = .006;
    result.trace_capacity = 512;
    result.queue.enabled = true;
    result.queue.read = [this](auto & snapshot) {return read(snapshot);};
    return result;
  }
  int64_t origin, execution_end{0}, ended_at{0}, consumption_ns{6006000};
  int64_t last_arrival{0}, transport_service_ns{0}, maximum_reply_ns{0};
  std::vector<int64_t> arrivals;
  int64_t started_at{0}, start_duration_ns{0};
  bool available{true};
  fairino_hardware::ServoJQueueSnapshot snapshot{};
  std::vector<std::pair<int64_t, int64_t>> commands;
  std::function<void(fairino_hardware::ServoJQueueSnapshot &)> alter;
};

fairino_hardware::ServoJStreamRequest queue_request()
{
  auto request = valid_request(400);
  request.period_sec = .006006;
  for (size_t index = 0; index < request.joints_deg.size(); ++index) {
    request.joints_deg[index] = index / 6 < 100 ? 0.0 : .001 * (index / 6 - 99);
  }
  return request;
}

TEST(ServoJQueue, PrimesRegulatesAndDrainsBeforeEnd)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  const auto request = queue_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason)) << reason;
  const auto result = streamer.run_reserved(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_TRUE(result.queue_primed);
  EXPECT_EQ(result.samples_sent, 400U);
  EXPECT_EQ(result.queue_drain_frames, 2U);
  EXPECT_GE(robot.ended_at, robot.execution_end + 10000000LL);
  EXPECT_LT(result.queue_drain_ns, 200000000LL);
  EXPECT_EQ(robot.commands[1].first - robot.commands[0].first, 4000000LL);
  for (size_t index = 100; index < robot.commands.size(); ++index) {
    const auto interval = robot.commands[index].first - robot.commands[index - 1].first;
    EXPECT_GE(interval, 5946000LL);
    EXPECT_LE(interval, 6066000LL);
  }
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 0);
  std::ostringstream trace;
  streamer.write_trace(trace, request, result);
  EXPECT_NE(trace.str().find("\"queue_regulation_enabled\":true"), std::string::npos);
  EXPECT_NE(trace.str().find("\"queue_phase\":1"), std::string::npos);
  EXPECT_NE(trace.str().find("\"queue_phase\":2"), std::string::npos);
}

TEST(ServoJQueue, PairedPrefixKeepsExecutionTimeAndMovingSamples)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  config.queue.pair_stationary_prefix = true;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  const auto request = queue_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason)) << reason;
  const auto result = streamer.run_reserved(request);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(robot.commands.size(), 367U);
  ASSERT_EQ(result.samples_sent, 400U);
  for (size_t i = 0; i < 33; ++i) {
    EXPECT_NEAR(robot.periods[i], .012, 1e-8);
    EXPECT_EQ(robot.commands[i].first, robot.origin + static_cast<int64_t>(i) * 8008000);
    EXPECT_EQ(robot.commands[i].second, robot.origin + static_cast<int64_t>(i+1) * 12012000);
  }
  EXPECT_EQ(robot.commands[33].first, robot.origin + 264264000);
  EXPECT_EQ(robot.commands[67].second, robot.origin + 101 * 6006000LL);
  for (size_t i = 33; i < robot.commands.size(); ++i) {
    EXPECT_NEAR(robot.periods[i], .006, 1e-8);
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_EQ(robot.targets[i][j], request.joints_deg[(i+33)*6+j]);
    }
  }
  EXPECT_EQ(robot.execution_end, robot.origin + 400 * 6006000LL);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 0);
}

TEST(ServoJQueue, PairedPrefixAvoidsReplyBacklogAtFiveAndAHalfMillisecondService)
{
  for (const bool paired : {false, true}) {
    FakeClock clock;
    QueueModelRobot robot(clock);
    robot.transport_service_ns = 5500000;
    auto config = robot.config();
    config.queue.pair_stationary_prefix = paired;
    fairino_hardware::ServoJStreamer streamer(robot, clock, config);
    std::string reason;
    ASSERT_TRUE(streamer.reserve(queue_request(), reason));
    const auto result = streamer.run_reserved(queue_request());
    if (paired) {
      ASSERT_TRUE(result.success) << result.message;
      EXPECT_EQ(robot.maximum_reply_ns, 5500000);
      EXPECT_EQ(robot.execution_end, robot.origin + 5500000 + 400*6006000LL);
    } else {
      EXPECT_GT(robot.maximum_reply_ns, 50000000);
      EXPECT_FALSE(result.success);
    }
  }
}

TEST(ServoJQueue, PairedPrefixRetainsFourMillisecondFatalLatenessAndSdkBounds)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  config.queue.pair_stationary_prefix = true;
  config.maximum_period_sec = .008;
  fairino_hardware::ServoJStreamer invalid(robot, clock, config);
  std::string reason;
  EXPECT_FALSE(invalid.reserve(queue_request(), reason));
  EXPECT_TRUE(robot.calls.empty());
  config.maximum_period_sec = .016;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  robot.servo_duration_nanoseconds = 5000000;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 2U);
  EXPECT_EQ(robot.commands.size(), 1U);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
}

TEST(ServoJQueue, PairedPrefixPreservesLogicalIndicesForPipelineTailUpdates)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  config.queue.pair_stationary_prefix = true;
  config.feedback_period_sec = 0;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  auto request = queue_request();
  request.goal_id = "goal";
  double position = 0;
  for (size_t sample = 100; sample < 400; ++sample) {
    position += .02 * std::min({sample - 99, 400 - sample, size_t{5}});
    std::fill_n(request.joints_deg.begin() + sample*6, 6, position);
  }
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  auto expected = request.joints_deg;
  uint64_t revision = 0;
  const auto result = streamer.run_reserved(request, [&](uint64_t sent, uint64_t, int64_t) {
      if (revision >= 2 || sent < (revision == 0 ? 32U : 230U)) {return;}
      const auto previous = revision;
      const size_t splice = previous == 0 ? 200 : 300;
      std::vector<double> tail(expected.begin() + splice*6, expected.end());
      auto unsafe_tail = tail;
      for (auto & value : unsafe_tail) {value += .05;}
      EXPECT_FALSE(streamer.replace_tail("goal", previous, splice, unsafe_tail, revision, reason));
      EXPECT_NE(reason.find("Rounded ServoJ setpoints"), std::string::npos);
      EXPECT_EQ(revision, previous);
      for (auto & value : tail) {value += previous == 0 ? .01 : -.005;}
      ASSERT_TRUE(streamer.replace_tail("goal", previous, splice, tail, revision, reason)) << reason;
      EXPECT_EQ(revision, previous + 1);
      EXPECT_FALSE(streamer.replace_tail("goal", previous, splice, tail, revision, reason));
      EXPECT_FALSE(streamer.replace_tail("goal", revision, sent, tail, revision, reason));
      std::copy(tail.begin(), tail.end(), expected.begin() + splice*6);
    });
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(revision, 2U);
  ASSERT_EQ(result.samples_sent, 400U);
  ASSERT_EQ(robot.targets.size(), 367U);
  for (size_t i = 33; i < robot.targets.size(); ++i) {
    for (size_t j = 0; j < 6; ++j) {
      EXPECT_DOUBLE_EQ(robot.targets[i][j], expected[(i+33)*6+j]);
    }
  }
  EXPECT_EQ(robot.execution_end, robot.origin + 400 * 6006000LL);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "start:1"), 1);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "end:1"), 1);
}

TEST(ServoJQueue, RejectsUnvalidatedConfigurationPrefixAndTail)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  auto request = queue_request();
  std::string reason;
  request.joints_deg[60] = .01;
  EXPECT_FALSE(streamer.reserve(request, reason));
  request = queue_request();
  request.period_sec = .006;
  EXPECT_FALSE(streamer.reserve(request, reason));
  request = queue_request();
  ASSERT_TRUE(streamer.reserve(request, reason));
  uint64_t revision = 0;
  EXPECT_FALSE(streamer.replace_tail("goal", 0, 50, {0, 0, 0, 0, 0, 0}, revision, reason));
  streamer.request_cancel();
  EXPECT_TRUE(streamer.run_reserved(request).cancelled);
  EXPECT_TRUE(robot.calls.empty());
}

TEST(ServoJQueue, RejectsNonemptyStartBeforeServoMoveStart)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  robot.alter = [](auto & snapshot) {snapshot.queue_length = 1;};
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  EXPECT_FALSE(streamer.run_reserved(queue_request()).success);
  EXPECT_TRUE(robot.calls.empty());
}

TEST(ServoJQueue, NeverFilledPrefixCannotReachMovingSamples)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  robot.alter = [](auto & snapshot) {snapshot.queue_length = 0;};
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 100U);
  EXPECT_FALSE(result.queue_primed);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
}

TEST(ServoJQueue, RejectsOverflowStaleFutureMissingAndNonmonotonicFeedback)
{
  for (unsigned kind = 0; kind < 7; ++kind) {
    SCOPED_TRACE(kind);
    FakeClock clock;
    QueueModelRobot robot(clock);
    robot.alter = [&](auto & snapshot) {
        if (clock.now - robot.origin < 20000000LL) {return;}
        switch (kind) {
          case 0: snapshot.queue_length = 33; break;
          case 1: snapshot.received_mono_ns = clock.now - 50000001LL; break;
          case 2: snapshot.received_mono_ns = clock.now + 1; break;
          case 3: snapshot.sequence = 1; break;
          case 4: robot.available = false; break;
          case 5: snapshot.queue_length = -1; break;
          case 6: snapshot.received_mono_ns = robot.origin; break;
        }
      };
    fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
    std::string reason;
    ASSERT_TRUE(streamer.reserve(queue_request(), reason));
    const auto result = streamer.run_reserved(queue_request());
    EXPECT_FALSE(result.success);
    EXPECT_LE(result.samples_sent, 6U);
    EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
  }
}

TEST(ServoJQueue, UnchangedFrameExpiresRatherThanBeingRestamped)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  robot.alter = [&](auto & snapshot) {snapshot = {0, robot.origin, 1};};
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("older than 50 ms"), std::string::npos);
  EXPECT_GT(result.stale_age_ns, 50000000);
  EXPECT_EQ(result.stale_queue_length, 0);
  fairino_hardware::RegulatedQueueFeedback guard;
  guard.arm({}, robot.origin, robot.origin);
  guard.record_poll(robot.origin, robot.origin + 20000, true);
  const auto detail = guard.describe_stale(result, 3);
  EXPECT_NE(detail.find("max_sdk_read_ms=0.02"), std::string::npos);
  EXPECT_NE(detail.find("invalid=1"), std::string::npos);
  EXPECT_NE(detail.find("trace_drops_total=3"), std::string::npos);
  EXPECT_EQ(result.samples_sent, 13U);
}

TEST(ServoJQueue, PreviousSessionZeroCannotAdmitNextSession)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  ASSERT_TRUE(streamer.run_reserved(queue_request()).success);
  const auto calls = robot.calls.size();
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  EXPECT_FALSE(streamer.run_reserved(queue_request()).success);
  EXPECT_EQ(robot.calls.size(), calls);
  clock.now += 10000000LL;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  EXPECT_TRUE(streamer.run_reserved(queue_request()).success);
}

TEST(ServoJQueue, OneFrozenZeroFrameCannotCompleteDrain)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  fairino_hardware::ServoJQueueSnapshot frozen{};
  robot.alter = [&](auto & snapshot) {
      if (robot.commands.size() == 400 && snapshot.queue_length == 0 && frozen.sequence == 0) {
        frozen = snapshot;
      }
      if (frozen.sequence != 0) {snapshot = frozen;}
    };
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 400U);
  EXPECT_EQ(result.queue_drain_frames, 1U);
  EXPECT_NE(result.message.find("older than 50 ms"), std::string::npos);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
}

TEST(ServoJQueue, BoundedCorrectionRespondsToFasterAndSlowerConsumption)
{
  for (const int64_t consumption : {5950000LL, 6066000LL}) {
    SCOPED_TRACE(consumption);
    FakeClock clock;
    QueueModelRobot robot(clock);
    robot.consumption_ns = consumption;
    fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
    auto request = queue_request();
    request.joints_deg.resize(3000 * 6, request.joints_deg.back());
    std::string reason;
    ASSERT_TRUE(streamer.reserve(request, reason));
    const auto result = streamer.run_reserved(request);
    ASSERT_TRUE(result.success) << result.message;
    bool corrected = false;
    for (size_t index = 100; index < robot.commands.size(); ++index) {
      const auto interval = robot.commands[index].first - robot.commands[index - 1].first;
      EXPECT_GE(interval, 5946000LL);
      EXPECT_LE(interval, 6066000LL);
      corrected |= consumption < 6006000 ? interval < 6006000 : interval > 6006000;
    }
    EXPECT_TRUE(corrected);
  }
}

TEST(ServoJQueue, CancellationDuringPrefillOrMotionPreventsNextSend)
{
  for (const size_t sent : {5U, 150U}) {
    FakeClock clock;
    QueueModelRobot robot(clock);
    fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
    robot.alter = [&](auto &) {if (robot.commands.size() == sent) {streamer.request_cancel();}};
    std::string reason;
    ASSERT_TRUE(streamer.reserve(queue_request(), reason));
    const auto result = streamer.run_reserved(queue_request());
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(result.cancelled);
    EXPECT_EQ(result.samples_sent, sent);
    EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
    EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "end:1"), 1);
  }
}

TEST(ServoJQueue, FreshNonzeroDrainTimesOutWithoutSuccessfulResult)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  robot.alter = [&](auto & snapshot) {
      if (snapshot.queue_length == 0 && robot.commands.size() == 400) {snapshot.queue_length = 1;}
    };
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("exceeded 1 second"), std::string::npos);
  EXPECT_EQ(result.samples_sent, 400U);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
}

TEST(ServoJQueue, CancellationDuringDrainStillStopsAndEndsOnce)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  robot.alter = [&](auto &) {
      if (robot.commands.size() == 400) {streamer.request_cancel();}
    };
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.cancelled);
  EXPECT_EQ(result.samples_sent, 400U);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "end:1"), 1);
}

TEST(ServoJQueue, FaultDuringDrainCannotReturnSuccess)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  robot.alter = [&](auto &) {if (robot.commands.size() == 400) {robot.available = false;}};
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 400U);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "end:1"), 1);
}

TEST(ServoJQueue, StalledPublisherDoesNotDelayQueueDrainOrResult)
{
  fairino_hardware::ServoJFeedbackPublisher publisher;
  StalledCall stalled;
  auto session = publisher.start([block = stalled.callback()](uint64_t, uint64_t, int64_t) {block();});
  session->offer(0, 0, 0);
  ASSERT_TRUE(stalled.wait_entered());
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  config.feedback_period_sec = 0;
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  const auto request = queue_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  auto sender = std::async(std::launch::async, [&]() {
      return streamer.run_reserved(request,
        [&](uint64_t sent, uint64_t id, int64_t start) {session->offer(sent, id, start);});
    });
  const auto status = sender.wait_for(std::chrono::seconds(2));
  if (status != std::future_status::ready) {stalled.release();}
  ASSERT_EQ(status, std::future_status::ready);
  const auto result = sender.get();
  const auto feedback = session->close();
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.samples_sent, 400U);
  EXPECT_EQ(result.queue_drain_frames, 2U);
  EXPECT_GT(feedback.coalesced, 390U);
  EXPECT_TRUE(feedback.in_flight_at_close);
  stalled.release();
  publisher.shutdown();
}

TEST(ServoJQueue, SDKStallAbortsWithoutCatchupCommand)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  robot.servo_duration_nanoseconds = 5000000LL;
  fairino_hardware::ServoJStreamer streamer(robot, clock, robot.config());
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.samples_sent, 1U);
  EXPECT_EQ(robot.commands.size(), 1U);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
}

fairino_hardware::ServoJStreamRequest center_request(int64_t deadline)
{
  auto request = queue_request();
  request.first_send_deadline_mono_ns = deadline;
  for (size_t j2 = 1; j2 < request.joints_deg.size(); j2 += 6) {
    request.joints_deg[j2] -= 122.967;
  }
  return request;
}

TEST_F(StationaryStart, PrefillSpeedExcursionSettlesWithoutShiftingFirstSend)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  const auto request = center_request(deadline);
  // The prefill fault occurred on the first native observation.
  observe(6, 0.565633, -122.978);
  observe(12, -0.174);
  clock.now = origin + 12000000LL;
  ASSERT_TRUE(feedback.read(snapshot));
  ASSERT_TRUE(snapshot.settling);
  int next_ms = 18;
  config.queue.read = [&](auto & out) {
      if (clock.now >= deadline) {
        const bool ok = robot.read(out);
        out.sequence = out.received_mono_ns;
        return ok;
      }
      if (clock.now >= origin + next_ms * 1000000LL) {
        observe(next_ms, 0.1);
        next_ms += 6;
      }
      return feedback.read(out);
    };
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason)) << reason;
  const auto result = streamer.run_reserved(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(robot.started_at, deadline - 20000000LL);
  ASSERT_FALSE(robot.commands.empty());
  EXPECT_EQ(robot.commands.front().first, deadline);
}

TEST_F(StationaryStart, SustainedOrStaleSpeedExcursionNeverStarts)
{
  for (bool stale : {false, true}) {
    SCOPED_TRACE(stale);
    arm();
    FakeClock clock;
    QueueModelRobot robot(clock);
    auto config = robot.config();
    const auto request = center_request(deadline);
    observe(6, 0.1);
    observe(12, 0.1);
    clock.now = origin + 12000000LL;
    int next_ms = 18;
    config.queue.read = [&](auto & out) {
        if (clock.now >= origin + next_ms * 1000000LL && (!stale || next_ms == 18)) {
          observe(next_ms, -0.500367);
          next_ms += 6;
        }
        return feedback.read(out);
      };
    fairino_hardware::ServoJStreamer streamer(robot, clock, config);
    std::string reason;
    ASSERT_TRUE(streamer.reserve(request, reason)) << reason;
    const auto result = streamer.run_reserved(request);
    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find(stale ? "older than 50 ms" : "did not settle"), std::string::npos);
    EXPECT_TRUE(robot.calls.empty());
    EXPECT_EQ(result.samples_sent, 0U);
    EXPECT_LE(clock.now, deadline - 20000000LL);
  }
}

TEST(ServoJAbsoluteStart, FrozenDeadlineWaitsWithShortActiveSessionLead)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  const int64_t deadline = clock.now + 2000000000LL;
  unsigned reads = 0;
  config.queue.first_send_deadline_mono_ns = [&]() {++reads; return deadline;};
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  const auto request = queue_request();
  std::string reason;
  ASSERT_TRUE(streamer.reserve(request, reason));
  const auto result = streamer.run_reserved(request);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(reads, 1U);
  EXPECT_EQ(robot.started_at, deadline - 20000000LL);
  EXPECT_EQ(robot.commands.front().first, deadline);
  EXPECT_EQ(result.first_send_deadline_mono_ns, deadline);
  EXPECT_EQ(result.servo_start_begin_mono_ns, deadline - 20000000LL);
  EXPECT_EQ(result.servo_start_return_mono_ns, deadline - 20000000LL);
  std::ostringstream trace;
  streamer.write_trace(trace, request, result);
  EXPECT_NE(trace.str().find("\"deadline_origin_mono_ns\":3000000000"), std::string::npos);
  EXPECT_NE(trace.str().find("\"first_send_deadline_mono_ns\":3000000000"), std::string::npos);
}

TEST(ServoJAbsoluteStart, RejectsUnsetExpiredInsufficientAndExcessiveLead)
{
  for (const int64_t advance : {-1000000000LL, -1LL, 0LL, 19999999LL, 5000000001LL}) {
    SCOPED_TRACE(advance);
    FakeClock clock;
    QueueModelRobot robot(clock);
    auto config = robot.config();
    const auto deadline = clock.now + advance;
    config.queue.first_send_deadline_mono_ns = [=]() {return deadline;};
    fairino_hardware::ServoJStreamer streamer(robot, clock, config);
    std::string reason;
    ASSERT_TRUE(streamer.reserve(queue_request(), reason));
    EXPECT_FALSE(streamer.run_reserved(queue_request()).success);
    EXPECT_TRUE(robot.calls.empty());
  }
}

TEST(ServoJAbsoluteStart, CancelAndFeedbackFailureBeforeAndAfterStartDoNotSend)
{
  for (const bool after_start : {false, true}) {
    for (const unsigned failure : {0U, 1U, 2U, 3U}) {
      SCOPED_TRACE(after_start);
      SCOPED_TRACE(failure);
      FakeClock clock;
      QueueModelRobot robot(clock);
      auto config = robot.config();
      const auto deadline = clock.now + 2000000000LL;
      config.queue.first_send_deadline_mono_ns = [=]() {return deadline;};
      fairino_hardware::ServoJStreamer streamer(robot, clock, config);
      robot.alter = [&](auto & snapshot) {
          const bool inject = after_start ? !robot.calls.empty() : clock.now >= robot.origin + 100000000LL;
          if (!inject) {return;}
          switch (failure) {
            case 0: streamer.request_cancel(); break;
            case 1: robot.available = false; break;
            case 2: snapshot.received_mono_ns = clock.now - 50000001LL; break;
            case 3: snapshot.queue_length = 1; break;
          }
        };
      std::string reason;
      ASSERT_TRUE(streamer.reserve(queue_request(), reason));
      const auto result = streamer.run_reserved(queue_request());
      EXPECT_FALSE(result.success);
      EXPECT_EQ(result.cancelled, failure == 0);
      EXPECT_TRUE(robot.commands.empty());
      if (after_start) {
        EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
        EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "end:1"), 1);
      } else {EXPECT_TRUE(robot.calls.empty());}
    }
  }
}

TEST(ServoJAbsoluteStart, SlowStartDoesNotResetExpiredFirstDeadline)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  robot.start_duration_ns = 21000000LL;
  auto config = robot.config();
  const auto deadline = clock.now + 2000000000LL;
  config.queue.first_send_deadline_mono_ns = [=]() {return deadline;};
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(robot.commands.empty());
  EXPECT_EQ(result.first_send_deadline_mono_ns, deadline);
  EXPECT_NE(result.message.find("exceeded absolute"), std::string::npos);
  EXPECT_EQ(std::count(robot.calls.begin(), robot.calls.end(), "stop"), 1);
}

TEST(ServoJAbsoluteStart, FailedClockAtStartBoundaryDoesNotCallRobot)
{
  class BoundaryClock : public FakeClock
  {
  public:
    int64_t now_nanoseconds() override
    {
      if (now == 2980000000LL && ++boundary_reads == 3) {return -1;}
      return now;
    }
    unsigned boundary_reads{0};
  } clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  config.queue.first_send_deadline_mono_ns = []() {return 3000000000LL;};
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.servo_start_begin_mono_ns, -1);
  EXPECT_TRUE(robot.calls.empty());
}

TEST(ServoJAbsoluteStart, ExpiredDeadlineCannotBeReusedByAnotherSession)
{
  FakeClock clock;
  QueueModelRobot robot(clock);
  auto config = robot.config();
  const auto deadline = clock.now + 2000000000LL;
  config.queue.first_send_deadline_mono_ns = [=]() {return deadline;};
  fairino_hardware::ServoJStreamer streamer(robot, clock, config);
  std::string reason;
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  ASSERT_TRUE(streamer.run_reserved(queue_request()).success);
  clock.now += 10000000LL;
  const auto before = robot.calls.size();
  ASSERT_TRUE(streamer.reserve(queue_request(), reason));
  const auto result = streamer.run_reserved(queue_request());
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("lead time"), std::string::npos);
  EXPECT_EQ(robot.calls.size(), before);
}

TEST(ServoJAbsoluteStart, SixtyOneMillisecondAdvanceTranslatesEquivalentSchedule)
{
  std::vector<std::pair<int64_t, int64_t>> baseline;
  for (const int64_t advance : {0LL, 61000000LL}) {
    FakeClock clock;
    // Translate the fake feedback clock as well to retain the same sampling phase.
    clock.now -= advance;
    QueueModelRobot robot(clock);
    auto config = robot.config();
    const int64_t nominal_origin = 3000000000LL;
    config.queue.first_send_deadline_mono_ns = [=]() {return nominal_origin - advance;};
    fairino_hardware::ServoJStreamer streamer(robot, clock, config);
    std::string reason;
    ASSERT_TRUE(streamer.reserve(queue_request(), reason));
    const auto result = streamer.run_reserved(queue_request());
    ASSERT_TRUE(result.success) << result.message;
    if (advance == 0) {baseline = robot.commands;}
    else {
      ASSERT_EQ(robot.commands.size(), baseline.size());
      for (size_t i = 0; i < baseline.size(); ++i) {
        EXPECT_EQ(baseline[i].first - robot.commands[i].first, advance);
        EXPECT_EQ(baseline[i].second - robot.commands[i].second, advance);
      }
    }
  }
}

}  // namespace

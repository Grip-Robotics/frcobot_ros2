#ifndef FAIRINO_HARDWARE__SERVO_J_STREAMER_HPP_
#define FAIRINO_HARDWARE__SERVO_J_STREAMER_HPP_

#include "fairino_hardware/servo_start_settings.hpp"
#include "fairino_hardware/servo_j_feedback.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <ostream>
#include <memory>
#include <string>
#include <vector>

namespace fairino_hardware
{

struct ServoJStreamRequest
{
  std::vector<double> joints_deg;
  double period_sec{0.004};
  uint8_t communication_type{1};
  std::string goal_id;
  int64_t first_send_deadline_mono_ns{0};
};

struct ServoJStreamMetrics
{
  bool success{false};
  std::string message;
  int controller_error{0};
  uint64_t samples_requested{0};
  uint64_t samples_sent{0};
  uint64_t last_command_id{0};
  double maximum_interval_sec{0.0};
  uint64_t missed_deadlines{0};
  bool cancelled{false};
  // Result-owned so a new reservation cannot relabel the completed trace.
  double sdk_cmdt_sec{0.0};
  ServoJFeedbackStats feedback_publication{};
  bool queue_primed{false};
  uint64_t queue_drain_frames{0};
  int64_t queue_drain_ns{0};
  int64_t stale_age_ns{0};
  int64_t stale_at_ns{0};
  int stale_queue_length{0};
  int64_t first_send_deadline_mono_ns{0};
  int64_t servo_start_begin_mono_ns{0};
  int64_t servo_start_return_mono_ns{0};
};

struct ServoJQueueSnapshot
{
  int queue_length{0};
  int64_t received_mono_ns{0};
  uint64_t sequence{0};
  // Valid feedback, but startup must wait for stationary confirmation.
  bool settling{false};
};

inline constexpr int64_t kServoMoveStartLeadNs = 20000000LL;

inline constexpr double kRegulatedServoJFiveSdkSec = 0.005;
inline constexpr double kRegulatedServoJFiveHostSec = 0.005005;
inline constexpr size_t kRegulatedServoJFivePrefixSamples = 130;

struct ServoJQueueConfig
{
  bool enabled{false};
  // Coalesce identical hold targets, retaining their original logical sample indices.
  bool pair_stationary_prefix{false};
  size_t prefix_samples{100};
  int target_queue{20};
  int maximum_queue{32};
  // Verified raw reception only. Must be bounded, nonblocking and allocation-free;
  // return false on unavailable/incoherent feedback or any latched safety fault.
  std::function<bool(ServoJQueueSnapshot &)> read;
  // Optional experimental absolute start. Read exactly once per session;
  // provided callbacks must return a valid CLOCK_MONOTONIC deadline.
  std::function<int64_t()> first_send_deadline_mono_ns;
};

struct ServoJStreamerConfig
{
  ServoStartSettings servo_start{};
  double minimum_period_sec{0.001};
  double maximum_period_sec{0.016};
  double maximum_joint_step_deg{1.0};
  double maximum_joint_acceleration_deg_s2{720.0};
  double deadline_tolerance_sec{0.00025};
  // Fatal lateness budget for a single command. Best-effort hosts (Docker/CFS,
  // no RT scheduling) regularly overshoot a 4 ms deadline by several
  // milliseconds, so the default allows two 4 ms periods before aborting.
  // A non-positive value uses one command period as the fatal lateness threshold.
  double maximum_lateness_sec{0.008};
  double feedback_period_sec{0.05};
  // Startup-only experiment. Zero forwards the host period as before; a
  // positive value changes only the SDK cmdT argument, never sample timing.
  double sdk_cmdt_override_sec{0.0};
  // Preallocated once; zero disables capture. Clamped to 32768 records.
  size_t trace_capacity{0};
  ServoJQueueConfig queue{};
};

// Breakdown of the most recent servo_j() call, used to attribute a fatal
// deadline overrun to mutex contention versus the SDK/UDP call itself.
struct ServoJCallTiming
{
  int64_t lock_wait_nanoseconds{0};
  int64_t sdk_call_nanoseconds{0};
};

struct ServoJTraceSample
{
  uint64_t sample_index{0};
  uint64_t revision{0};
  int command_id{-1};  // -1 means no SDK attempt.
  int sdk_error{0};
  int64_t deadline_ns{0};
  int64_t wake_ns{0};
  int64_t return_ns{0};
  ServoJCallTiming timing{};
  std::array<double, 6> joints_deg{};
  int64_t loop_begin_ns{0};
  int64_t buffer_ready_ns{0};
  int64_t sleep_enter_ns{0};
  int64_t sdk_enter_ns{0};
  int64_t sdk_return_ns{0};
  int64_t feedback_begin_ns{0};
  int64_t feedback_end_ns{0};
  int64_t loop_end_ns{0};
  int queue_length{-1};
  int64_t queue_received_mono_ns{0};
  uint64_t queue_sequence{0};
  int64_t queue_age_ns{0};
  int64_t scheduled_interval_ns{0};
  double sdk_cmdt_sec{0.0};
  // 0=fixed timing, 1=stationary prefill, 2=queue regulation.
  unsigned queue_phase{0};
};

class ServoJRobot
{
public:
  virtual ~ServoJRobot() = default;
  virtual int servo_move_start(
    int communication_type, const ServoStartSettings & settings) = 0;
  virtual int servo_j(
    const std::array<double, 6> & joints_deg, float period_sec, int command_id,
    int communication_type) = 0;
  virtual int stop_motion() = 0;
  virtual int servo_move_end(int communication_type) = 0;
  // Timing of the most recent servo_j() call, read from the streaming thread
  // that issued it. Implementations without measurements may return zeros.
  virtual ServoJCallTiming last_servo_j_timing() const {return ServoJCallTiming{};}
  // Ordinary trace writers only. These hooks never participate in control.
  virtual void write_udp_summary(std::ostream & out) {out << "null";}
  virtual void write_udp_history(std::ostream &) {}
  virtual void disable_diagnostics() {}
};

class MonotonicClock
{
public:
  virtual ~MonotonicClock() = default;
  virtual int64_t now_nanoseconds() = 0;
  virtual int sleep_until(int64_t absolute_nanoseconds) = 0;
};

class SystemMonotonicClock : public MonotonicClock
{
public:
  int64_t now_nanoseconds() override;
  int sleep_until(int64_t absolute_nanoseconds) override;
};

class ServoJStreamer
{
public:
  // Synchronous, bounded handoff only: never publish ROS feedback here.
  using FeedbackCallback = std::function<void (uint64_t, uint64_t, int64_t)>;

  ServoJStreamer(
    ServoJRobot & robot, MonotonicClock & clock,
    ServoJStreamerConfig config = ServoJStreamerConfig{});

  bool validate(const ServoJStreamRequest & request, std::string & reason) const;
  bool reserve(const ServoJStreamRequest & request, std::string & reason);
  bool replace_tail(
    const std::string & goal_id, uint64_t expected_revision,
    uint64_t start_sample, const std::vector<double> & tail,
    uint64_t & revision, std::string & reason);
  ServoJStreamMetrics run_reserved(
    const ServoJStreamRequest & request, const FeedbackCallback & feedback = {},
    const std::function<int64_t()> & ros_now = {});

  // Sets cancellation before taking the SDK lock, so no ServoJ can be issued after StopMotion.
  int cancel_and_stop();
  void request_cancel();
  bool active() const;
  int allocate_command_id();
  // The owning worker calls only after run_reserved returns and before the
  // next worker starts. Formatting and I/O never run in the send loop.
  void write_trace(
    std::ostream & out, const ServoJStreamRequest & request,
    const ServoJStreamMetrics & metrics, bool include_samples = true) const;

private:
  bool validate_request(
    const ServoJStreamRequest & request, std::string & reason, bool initial) const;
  int stop_once();
  void record_trace(const ServoJTraceSample & sample);
  void finish_with_stop_and_end(ServoJStreamMetrics & metrics, int communication_type);
  static int64_t seconds_to_nanoseconds(double seconds);
  static std::string format_timing_failure(
    const char * prefix, const ServoJStreamMetrics & metrics, uint64_t sample_index,
    double period_sec, int64_t wake_lateness_ns, bool before_sdk_call,
    const ServoJCallTiming & call_timing);

  ServoJRobot & robot_;
  MonotonicClock & clock_;
  ServoJStreamerConfig config_;
  std::atomic_bool active_{false};
  std::atomic_bool cancel_requested_{false};
  std::mutex buffer_mutex_;
  std::shared_ptr<const std::vector<double>> buffer_;
  std::string goal_id_;
  bool sealed_{false};
  uint64_t revision_{0};
  uint64_t next_sample_{0};
  uint64_t buffer_offset_{0};
  double period_sec_{0.004};
  double sdk_cmdt_sec_{0.004};
  std::mutex stop_mutex_;
  bool stop_called_{false};
  int stop_error_{0};
  std::atomic<uint64_t> next_command_id_{1};
  std::vector<ServoJTraceSample> trace_;
  uint64_t trace_count_{0};
  int64_t trace_start_mono_ns_{0};
  int64_t trace_start_ros_ns_{0};
  // Keep the watermark across sessions so an old zero cannot admit a new stream.
  ServoJQueueSnapshot last_queue_snapshot_{};
};

}  // namespace fairino_hardware

#endif  // FAIRINO_HARDWARE__SERVO_J_STREAMER_HPP_

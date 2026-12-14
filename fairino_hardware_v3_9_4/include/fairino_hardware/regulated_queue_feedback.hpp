#ifndef FAIRINO_HARDWARE__REGULATED_QUEUE_FEEDBACK_HPP_
#define FAIRINO_HARDWARE__REGULATED_QUEUE_FEEDBACK_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>

#include "fairino_hardware/servo_j_streamer.hpp"

namespace fairino_hardware
{

template<typename State>
bool valid_native_state_snapshot(const State & state)
{
  if (state.frame_head != 0x5a5a || state.data_len + 7 != sizeof(state)) {return false;}
  const auto * bytes = reinterpret_cast<const uint8_t *>(&state);
  uint16_t checksum = 0;
  for (size_t i = 0; i < sizeof(state) - sizeof(state.check_sum); ++i) {
    checksum = static_cast<uint16_t>(checksum + bytes[i]);
  }
  return checksum == state.check_sum;
}

// SDK 2.3.4 delivers the last complete native feedback frame. Repeated cache
// reads never extend its observed freshness. Only the non-RT poller writes.
class RegulatedQueueFeedback
{
public:
  enum class Fault {None, SdkRead, Reply, ControllerState, JointState};

  static const char * describe(Fault fault)
  {
    switch (fault) {
      case Fault::SdkRead: return "SDK read failed";
      case Fault::Reply: return "UDP reply validation failed";
      case Fault::ControllerState: return "controller feedback reported unsafe state";
      case Fault::JointState: return "controller feedback reported invalid joint state";
      default: return "no pending feedback fault";
    }
  }

  Fault fault() const {return fault_.load(std::memory_order_acquire);}

  // Only called after the streamer exits its realtime send loop.
  std::string describe_latched_fault() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream message;
    message << describe(fault());
    if (joint_fault_) {
      const auto & detail = *joint_fault_;
      message << " [J" << detail.joint << ": " << detail.reason
        << ", reported_speed_deg_s=" << detail.speed
        << ", position_deg=" << detail.position
        << ", controller_ms_of_day=" << detail.controller_ms
        << ", frame=" << static_cast<unsigned>(detail.frame)
        << ", queue=" << detail.queue
        << ", received_ros_ns=" << detail.received_ros_ns
        << ", received_mono_ns=" << detail.received_mono_ns << "]";
      // Format the frozen history outside the realtime send loop.
      message << " native_history(controller_ms/frame/position_deg/speed_deg_s)=[";
      const size_t first = (history_next_ + history_.size() - history_count_) % history_.size();
      for (size_t i = 0; i < history_count_; ++i) {
        const auto & sample = history_[(first + i) % history_.size()];
        const size_t axis = detail.joint - 1;
        if (i) {message << ',';}
        message << sample.ms << '/' << static_cast<unsigned>(sample.frame)
          << '/' << sample.position[axis] << '/' << sample.speed[axis];
      }
      message << ']';
    }
    return message.str();
  }

  void arm(const std::array<double, 6> & start, int64_t deadline)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    start_ = start;
    deadline_ = deadline;
    joint_fault_.reset();
    history_next_ = history_count_ = 0;
    fault_.store(Fault::None, std::memory_order_release);
    // Command bootstrap may have held the SDK lock. Require two newly
    // progressing frames to establish a fresh sequence before starting.
    have_flow_baseline_ = false;
    ready_ = false;
    publish();
  }

  void disarm(int64_t deadline)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (deadline_ == deadline) {deadline_ = 0; publish();}
  }

  void invalidate(Fault fault)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latch(fault);
    ready_ = false;
    publish();
  }

  template<typename State>
  void observe(const State & state, int64_t received_ns, int64_t received_ros_ns = 0)
  {
    // The SDK receive thread can overwrite its cache during GetRobotRealTimeState's memcpy.
    if (!valid_native_state_snapshot(state)) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & t = state.robotTime;
    const int ms = (((t.hour * 60) + t.minute) * 60 + t.second) * 1000 + t.millisecond;
    if (snapshot_.sequence && ms == last_ms_ && state.frame_cnt == last_counter_) {return;}
    const int progress = (ms - last_ms_ + 86400000) % 86400000;
    const auto gap = received_ns - snapshot_.received_mono_ns;
    const auto step = static_cast<uint8_t>(state.frame_cnt - last_counter_);
    bool valid = state.frame_head == 0x5a5a && t.hour < 24 && t.minute < 60 &&
      t.second < 60 && t.millisecond < 1000 && received_ns > 0;
    const bool progressing = have_flow_baseline_;
    if (progressing) {
      valid = valid && progress > 0 && progress <= 60 && step > 0 && step <= 10 && gap > 0 &&
        std::abs(static_cast<int64_t>(progress) * 1000000 - gap) <= 20000000LL;
    }
    // A rejected SDK cache read never restamps the last good observation.
    // The streamer stops if that observation ages out. A validated frame
    // reporting a safety fault still latches immediately.
    if (!valid) {return;}
    snapshot_ = {state.mc_queue_len, received_ns, snapshot_.sequence + 1};
    last_ms_ = ms;
    last_counter_ = state.frame_cnt;

    // Keep the last distinct accepted native frames through the first fault.
    // The recorder is bounded and never changes the decision or snapshot freshness.
    if (deadline_ && fault() == Fault::None) {
      auto & sample = history_[history_next_];
      sample.ms = ms;
      sample.frame = state.frame_cnt;
      std::copy_n(state.jt_cur_pos, start_.size(), sample.position.begin());
      std::copy_n(state.actual_qd, start_.size(), sample.speed.begin());
      history_next_ = (history_next_ + 1) % history_.size();
      history_count_ = std::min(history_count_ + 1, history_.size());
    }

    const bool controller_ok = state.main_code == 0 && state.sub_code == 0 &&
      state.EmergencyStop == 0 && state.collisionState == 0 &&
      state.safety_stop0_state == 0 && state.safety_stop1_state == 0 &&
      state.robot_mode == 0 && state.rbtEnableState == 1 &&
      (state.robot_state == 1 || state.robot_state == 2) &&
      (state.program_state == 1 || state.program_state == 2) &&
      state.mc_queue_len >= 0 && state.mc_queue_len <= 32;
    std::optional<JointFault> invalid_joint;
    for (size_t axis = 0; axis < start_.size(); ++axis) {
      const double position = state.jt_cur_pos[axis];
      const double speed = state.actual_qd[axis];
      const char * reason = nullptr;
      if (!std::isfinite(position) || !std::isfinite(speed)) {
        reason = "non-finite position or speed";
      } else if (deadline_ > received_ns &&
        (std::abs(position - start_[axis]) > 0.5 || std::abs(speed) > 0.5))
      {
        reason = "start position or speed outside stationary bounds";
      }
      if (reason) {
        invalid_joint = JointFault{axis + 1, reason, position, speed, ms, state.frame_cnt,
          state.mc_queue_len, received_ros_ns, received_ns};
        break;
      }
    }
    if (!controller_ok) {latch(Fault::ControllerState);}
    if (invalid_joint && latch(Fault::JointState)) {joint_fault_ = invalid_joint;}
    have_flow_baseline_ = controller_ok && !invalid_joint;
    ready_ = have_flow_baseline_ && progressing;
    publish();
  }

  bool read(ServoJQueueSnapshot & snapshot) const
  {
    const auto packed = published_.load(std::memory_order_acquire);
    if (packed == 0) {return false;}
    const auto stamp = packed >> kQueueBits;
    // The monotonic observation time is also a unique, increasing frame key.
    snapshot = {static_cast<int>(packed & kQueueMask), static_cast<int64_t>(stamp), stamp};
    return true;
  }

private:
  static constexpr unsigned kQueueBits = 6;
  static constexpr uint64_t kQueueMask = (1ULL << kQueueBits) - 1;

  struct JointFault
  {
    size_t joint;
    const char * reason;
    double position, speed;
    int controller_ms;
    uint8_t frame;
    int queue;
    int64_t received_ros_ns, received_mono_ns;
  };

  bool latch(Fault fault)
  {
    if (deadline_ == 0) {return false;}
    auto first = Fault::None;
    return fault_.compare_exchange_strong(first, fault);
  }

  void publish()
  {
    // One atomic snapshot keeps the RT reader independent of the feedback
    // poller even when both wake at the same instant. Zero means fail closed.
    const auto stamp = static_cast<uint64_t>(snapshot_.received_mono_ns);
    const bool encodable = stamp <= (std::numeric_limits<uint64_t>::max() >> kQueueBits);
    const auto packed = (ready_ && fault() == Fault::None && deadline_ > 0 && encodable) ?
      (stamp << kQueueBits) | static_cast<uint64_t>(snapshot_.queue_length) : 0;
    published_.store(packed, std::memory_order_release);
  }

  std::atomic<uint64_t> published_{0};
  mutable std::mutex mutex_;
  ServoJQueueSnapshot snapshot_{};
  struct NativeJointSample
  {
    int ms;
    uint8_t frame;
    std::array<double, 6> position, speed;
  };
  std::array<NativeJointSample, 8> history_{};
  size_t history_next_{0}, history_count_{0};
  std::optional<JointFault> joint_fault_;
  std::array<double, 6> start_{};
  int64_t deadline_{0};
  int last_ms_{0};
  uint8_t last_counter_{0};
  bool have_flow_baseline_{false};
  bool ready_{false};
  std::atomic<Fault> fault_{Fault::None};
};

}  // namespace fairino_hardware

#endif  // FAIRINO_HARDWARE__REGULATED_QUEUE_FEEDBACK_HPP_

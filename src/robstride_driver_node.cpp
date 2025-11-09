#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <poll.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float32.h>
#include <std_srvs/Trigger.h>
#include <string>
#include <thread>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>
#include <diagnostic_msgs/KeyValue.h>
#include "robstride_driver/Disable.h"
#include "robstride_driver/SetRunMode.h"
#include "robstride_driver/can_interface.h"

namespace {

constexpr uint8_t kTypeFeedback = 0x02;
constexpr uint8_t kTypeEnable = 0x03;
constexpr uint8_t kTypeDisable = 0x04;
constexpr uint8_t kTypeZero = 0x06;
constexpr uint8_t kTypeWriteParam = 0x12;
constexpr uint8_t kDefaultHostId = 0xFD;
constexpr double kDefaultAutoDisableDelayMs = 200.0;
constexpr double kDefaultDiagnosticsHz = 10.0;
constexpr double kDefaultTimeoutMs = 500.0;
constexpr uint16_t kParamRunMode = 0x7005;
constexpr uint16_t kParamIqRef = 0x7006;
constexpr uint16_t kParamLimitSpd = 0x7008;
constexpr uint16_t kParamSpdRef = 0x700A;
constexpr uint16_t kParamLimitTorque = 0x700B;
constexpr uint16_t kParamLimitCur = 0x7018;

uint32_t MakeCanId(uint8_t type, uint8_t host_field, uint8_t motor_id) {
  const uint32_t type_bits = static_cast<uint32_t>(type & 0x1F) << 24;
  const uint32_t host_bits = static_cast<uint32_t>(host_field) << 8;
  const uint32_t motor_bits = motor_id;
  return type_bits | host_bits | motor_bits;
}

uint8_t ExtractType(const can_frame& frame) {
  return static_cast<uint8_t>((frame.can_id & CAN_EFF_MASK) >> 24);
}

int16_t ReadI16BE(const can_frame& frame, size_t offset) {
  const uint16_t high = frame.data[offset];
  const uint16_t low = frame.data[offset + 1];
  return static_cast<int16_t>((high << 8) | low);
}

int16_t ReadI16LE(const can_frame& frame, size_t offset) {
  const uint16_t low = frame.data[offset];
  const uint16_t high = frame.data[offset + 1];
  return static_cast<int16_t>((high << 8) | low);
}

double ClampDouble(double value, double min_value, double max_value) {
  return std::max(min_value, std::min(max_value, value));
}

double NormalizeRaw(int16_t raw) {
  const double clamped =
      ClampDouble(static_cast<double>(raw), -32767.0, 32767.0);
  return clamped / 32767.0;
}

double MapRawToRange(int16_t raw, double min_val, double max_val) {
  const double normalized = NormalizeRaw(raw);  // [-1, 1]
  const double scaled = (normalized + 1.0) * 0.5;  // [0,1]
  return min_val + (max_val - min_val) * scaled;
}


enum class RunMode : uint8_t {
  kVelocity = 2,
  kTorque = 3,
  kPosition = 5,
};

}  // namespace

class RobstrideDriverNode {
 public:
  RobstrideDriverNode()
      : nh_(),
        private_nh_("~"),
        motor_id_(0x7F),
        host_id_(kDefaultHostId),
        angle_min_rad_(-12.57),
        angle_max_rad_(12.57),
        velocity_min_rad_s_(-20.0),
        velocity_max_rad_s_(20.0),
        torque_min_nm_(-60.0),
        torque_max_nm_(60.0),
        temperature_c_per_count_(0.1),
        auto_disable_after_enable_(false),
        auto_disable_delay_sec_(kDefaultAutoDisableDelayMs / 1000.0),
        initial_handshake_(false),
        timeout_sec_(kDefaultTimeoutMs / 1000.0),
        auto_disable_on_fault_(false),
        run_mode_default_(static_cast<uint8_t>(RunMode::kVelocity)),
        current_run_mode_(0),
        motor_enabled_(false),
        last_feedback_valid_(false),
        fault_latched_(false),
        last_raw_angle_(0),
        last_raw_velocity_(0),
        last_raw_torque_(0),
        last_raw_temperature_(0),
        vel_limit_rad_s_(20.0),
        vel_deadman_timeout_sec_(0.3),
        cmd_rate_hz_(50.0),
        target_velocity_rad_s_(0.0),
        command_active_(false),
        vel_deadman_triggered_(false),
        run_mode_written_(false),
        last_feedback_time_(0.0),
        last_cmd_time_(0.0),
        running_(false) {}

  ~RobstrideDriverNode() { Shutdown(); }

  bool Init() {
    private_nh_.param<std::string>("can_iface", can_iface_, "can0");
    private_nh_.param<std::string>("joint_name", joint_name_, "robstride_joint");

    int host_id_param = kDefaultHostId;
    private_nh_.param("host_id", host_id_param, static_cast<int>(kDefaultHostId));
    host_id_ = static_cast<uint8_t>(host_id_param & 0xFF);

    int motor_id_param = 0x7F;
    private_nh_.param("motor_id", motor_id_param, 0x7F);
    motor_id_ = static_cast<uint8_t>(motor_id_param & 0xFF);

    private_nh_.param("angle_min_rad", angle_min_rad_, -12.57);
    private_nh_.param("angle_max_rad", angle_max_rad_, 12.57);
    private_nh_.param("velocity_min_rad_s", velocity_min_rad_s_, -20.0);
    private_nh_.param("velocity_max_rad_s", velocity_max_rad_s_, 20.0);
    private_nh_.param("torque_min_nm", torque_min_nm_, -60.0);
    private_nh_.param("torque_max_nm", torque_max_nm_, 60.0);
    private_nh_.param("temperature_c_per_count", temperature_c_per_count_, 0.1);
    private_nh_.param("auto_disable_after_enable", auto_disable_after_enable_, false);
    private_nh_.param("auto_disable_on_fault", auto_disable_on_fault_, false);
    double auto_disable_delay_ms = kDefaultAutoDisableDelayMs;
    private_nh_.param("auto_disable_delay_ms", auto_disable_delay_ms, kDefaultAutoDisableDelayMs);
    double timeout_ms = kDefaultTimeoutMs;
    private_nh_.param("timeout_ms", timeout_ms, kDefaultTimeoutMs);
    private_nh_.param("initial_handshake", initial_handshake_, false);
    int run_mode_default_param = static_cast<int>(RunMode::kVelocity);
    private_nh_.param("run_mode_default", run_mode_default_param,
                      static_cast<int>(RunMode::kVelocity));
    run_mode_default_ = static_cast<uint8_t>(run_mode_default_param & 0xFF);
    private_nh_.param("vel_limit_rad_s", vel_limit_rad_s_, 20.0);
    double vel_deadman_timeout_ms = 300.0;
    private_nh_.param("vel_deadman_timeout_ms", vel_deadman_timeout_ms, 300.0);
    vel_deadman_timeout_sec_ = vel_deadman_timeout_ms / 1000.0;
    private_nh_.param("cmd_rate_hz", cmd_rate_hz_, 50.0);
    double diagnostics_hz = kDefaultDiagnosticsHz;
    private_nh_.param("diagnostics_hz", diagnostics_hz, kDefaultDiagnosticsHz);
    auto_disable_delay_sec_ = auto_disable_delay_ms / 1000.0;
    timeout_sec_ = timeout_ms / 1000.0;
    const double diagnostics_period =
        (diagnostics_hz <= 0.0) ? (1.0 / kDefaultDiagnosticsHz) : (1.0 / diagnostics_hz);

    can_interface_ = std::make_unique<robstride_driver::CanInterface>(can_iface_);
    if (!can_interface_->open()) {
      ROS_ERROR_STREAM("Failed to open CAN interface " << can_iface_);
      return false;
    }

    const std::string motor_suffix = std::to_string(static_cast<int>(motor_id_));
    const std::string base_ns = "/robstride/" + motor_suffix;
    joint_pub_ = nh_.advertise<sensor_msgs::JointState>(
        base_ns + "/feedback/joint_state", 10);
    target_vel_pub_ = nh_.advertise<std_msgs::Float32>(
        base_ns + "/command/target_vel", 10);
    cmd_vel_sub_ = nh_.subscribe<std_msgs::Float32>(
        base_ns + "/cmd_vel", 10, &RobstrideDriverNode::CmdVelCallback, this);
    diagnostics_pub_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("/diagnostics", 10);
    enable_srv_ = nh_.advertiseService("/robstride/enable",
                                       &RobstrideDriverNode::HandleEnable, this);
    disable_srv_ = nh_.advertiseService("/robstride/disable",
                                        &RobstrideDriverNode::HandleDisable, this);
    set_zero_srv_ = nh_.advertiseService("/robstride/set_zero",
                                         &RobstrideDriverNode::HandleSetZero, this);
    set_run_mode_srv_ = nh_.advertiseService(
        base_ns + "/set_run_mode", &RobstrideDriverNode::HandleSetRunMode, this);
    diagnostics_timer_ = nh_.createTimer(
        ros::Duration(diagnostics_period),
        &RobstrideDriverNode::DiagnosticsTimerCb, this);
    if (cmd_rate_hz_ > 0.0) {
      const double cmd_period = 1.0 / cmd_rate_hz_;
      cmd_publish_timer_ = nh_.createTimer(
          ros::Duration(cmd_period), &RobstrideDriverNode::CommandTimerCb, this);
    } else {
      ROS_WARN("cmd_rate_hz must be > 0 to enable command republish timer");
    }

    if (!EnsureRunMode(run_mode_default_)) {
      ROS_ERROR_STREAM("Failed to set initial run mode "
                       << static_cast<int>(run_mode_default_));
      return false;
    }

    if (initial_handshake_) {
      PerformHandshake();
    }

    if (!EnableMotor()) {
      ROS_ERROR("Failed to enable motor during startup");
      return false;
    }

    running_.store(true);
    rx_thread_ = std::thread(&RobstrideDriverNode::RxLoop, this);
    ROS_INFO_STREAM("robstride_driver_node started on " << can_iface_
                    << " motor_id=0x" << std::hex << static_cast<int>(motor_id_)
                    << std::dec);
    return true;
  }

 private:
  bool HandleEnable(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    if (EnableMotor()) {
      res.success = true;
      res.message = "Enable frame sent";
    } else {
      res.success = false;
      res.message = "Failed to send Enable";
    }
    return true;
  }

  bool HandleDisable(robstride_driver::Disable::Request& req,
                     robstride_driver::Disable::Response& res) {
    std::array<uint8_t, 8> payload{};
    payload[0] = req.clear_fault ? 1 : 0;
    if (DisableMotor(req.clear_fault)) {
      res.success = true;
      res.message = "Disable frame sent";
    } else {
      res.success = false;
      res.message = "Failed to send Disable";
    }
    return true;
  }

  bool HandleSetZero(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    std::array<uint8_t, 8> payload{};
    if (SendCommand(kTypeZero, payload)) {
      res.success = true;
      res.message = "Zero command sent";
    } else {
      res.success = false;
      res.message = "Failed to send Zero command";
    }
    return true;
  }

  bool HandleSetRunMode(robstride_driver::SetRunMode::Request& req,
                        robstride_driver::SetRunMode::Response& res) {
    if (!IsSupportedRunMode(req.mode)) {
      res.success = false;
      res.message = "Unsupported run mode";
      return true;
    }

    ZeroOutputsForMode(current_run_mode_);
    if (!DisableMotor(false)) {
      res.success = false;
      res.message = "Failed to disable before switching mode";
      return true;
    }

    if (!EnsureRunMode(req.mode)) {
      res.success = false;
      res.message = "Failed to set run mode";
      return true;
    }

    if (req.keep_enabled) {
      if (!EnableMotor()) {
        res.success = false;
        res.message = "Failed to re-enable after mode change";
        return true;
      }
    }

    res.success = true;
    res.message = "Run mode updated";
    return true;
  }

  bool SendCommand(uint8_t type, const std::array<uint8_t, 8>& payload) {
    if (!can_interface_) {
      ROS_ERROR("CAN interface is not initialized");
      return false;
    }
    const uint32_t can_id = MakeCanId(type, host_id_, motor_id_);
    return can_interface_->sendFrame(can_id, payload);
  }

  bool EnableMotor() {
    std::array<uint8_t, 8> payload{};
    if (!SendCommand(kTypeEnable, payload)) {
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      motor_enabled_ = true;
      fault_latched_ = false;
    }
    ScheduleAutoDisable();
    return true;
  }

  bool DisableMotor(bool clear_fault) {
    StopAutoDisableTimer();
    std::array<uint8_t, 8> payload{};
    payload[0] = clear_fault ? 1 : 0;
    if (!SendCommand(kTypeDisable, payload)) {
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      motor_enabled_ = false;
      fault_latched_ = false;
    }
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      command_active_ = false;
    }
    return true;
  }

  bool EnsureMotorEnabled() {
    bool need_enable = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      need_enable = !motor_enabled_;
    }
    if (need_enable) {
      return EnableMotor();
    }
    return true;
  }

  bool IsSupportedRunMode(uint8_t mode) const {
    return mode == static_cast<uint8_t>(RunMode::kVelocity) ||
           mode == static_cast<uint8_t>(RunMode::kTorque) ||
           mode == static_cast<uint8_t>(RunMode::kPosition);
  }

  bool EnsureRunMode(uint8_t desired_mode) {
    if (!IsSupportedRunMode(desired_mode)) {
      ROS_ERROR_STREAM("Unsupported run mode requested: " << static_cast<int>(desired_mode));
      return false;
    }
    bool already = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      already = run_mode_written_ && current_run_mode_ == desired_mode;
    }
    if (already) {
      return true;
    }
    if (!WriteRunMode(desired_mode)) {
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      current_run_mode_ = desired_mode;
      run_mode_written_ = true;
    }
    return true;
  }

  bool WriteRunMode(uint8_t mode) {
    std::array<uint8_t, 4> value_bytes{};
    value_bytes[0] = mode;
    const bool ok = SendWriteParam(kParamRunMode, value_bytes);
    if (!ok) {
      ROS_ERROR_STREAM("Failed to write run mode param " << static_cast<int>(mode));
    }
    return ok;
  }

  bool SendVelocityCommand(double rad_s) {
    const double clamped = ClampDouble(rad_s, -vel_limit_rad_s_, vel_limit_rad_s_);
    const float as_float = static_cast<float>(clamped);
    if (!SendWriteParamFloat(kParamSpdRef, as_float)) {
      ROS_ERROR_STREAM_THROTTLE(1.0, "Failed to send velocity command");
      return false;
    }
    PublishTargetVelocity(clamped);
    return true;
  }

  bool SendWriteParam(uint16_t param_id,
                      const std::array<uint8_t, 4>& value_bytes) {
    std::array<uint8_t, 8> payload{};
    // Parameter index: little-endian (low byte first)
    payload[0] = static_cast<uint8_t>(param_id & 0xFF);
    payload[1] = static_cast<uint8_t>((param_id >> 8) & 0xFF);
    // Spec reserves bytes2-3 (set to zero)
    payload[2] = 0x00;
    payload[3] = 0x00;
    std::copy(value_bytes.begin(), value_bytes.end(), payload.begin() + 4);
    return SendCommand(kTypeWriteParam, payload);
  }

  bool SendWriteParamFloat(uint16_t param_id, float value) {
    std::array<uint8_t, 4> bytes{};
    static_assert(sizeof(float) == 4, "float must be 4 bytes");
    std::memcpy(bytes.data(), &value, sizeof(float));
    return SendWriteParam(param_id, bytes);
  }

  void ZeroOutputsForMode(uint8_t mode) {
    if (mode == static_cast<uint8_t>(RunMode::kVelocity)) {
      SendVelocityCommand(0.0);
    }
  }

  void PublishTargetVelocity(double value) {
    if (!target_vel_pub_) {
      return;
    }
    std_msgs::Float32 msg;
    msg.data = static_cast<float>(value);
    target_vel_pub_.publish(msg);
  }

  void CmdVelCallback(const std_msgs::Float32::ConstPtr& msg) {
    const double desired = msg ? msg->data : 0.0;
    const double clamped =
        ClampDouble(desired, -vel_limit_rad_s_, vel_limit_rad_s_);

    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      target_velocity_rad_s_ = clamped;
      last_cmd_time_ = ros::Time::now();
      command_active_ = true;
      vel_deadman_triggered_ = false;
    }

    if (!EnsureRunMode(static_cast<uint8_t>(RunMode::kVelocity))) {
      return;
    }
    if (!WriteVelocityLimit()) {
      ROS_WARN_THROTTLE(5.0, "Failed to program velocity limit");
    }
    if (!EnsureMotorEnabled()) {
      ROS_WARN_THROTTLE(1.0, "Motor enable failed, cannot send velocity command");
      return;
    }
    SendVelocityCommand(clamped);
  }

  void CommandTimerCb(const ros::TimerEvent&) {
    double target = 0.0;
    ros::Time last_time;
    bool active = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      target = target_velocity_rad_s_;
      last_time = last_cmd_time_;
      active = command_active_;
    }
    if (!active) {
      return;
    }
    if (vel_deadman_timeout_sec_ > 0.0) {
      const double age = (ros::Time::now() - last_time).toSec();
      if (age > vel_deadman_timeout_sec_) {
        HandleVelDeadmanTimeout();
        return;
      }
    }
    if (!EnsureRunMode(static_cast<uint8_t>(RunMode::kVelocity))) {
      return;
    }
    WriteVelocityLimit();
    if (!EnsureMotorEnabled()) {
      return;
    }
    SendVelocityCommand(target);
  }

  void HandleVelDeadmanTimeout() {
    bool already_triggered = false;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      already_triggered = vel_deadman_triggered_;
      vel_deadman_triggered_ = true;
      command_active_ = false;
      target_velocity_rad_s_ = 0.0;
    }
    if (already_triggered) {
      return;
    }
    ROS_WARN("cmd_vel deadman timeout reached. Sending zero and disabling motor.");
    SendVelocityCommand(0.0);
    DisableMotor(false);
  }

  bool WriteVelocityLimit() {
    return SendWriteParamFloat(kParamLimitSpd,
                               static_cast<float>(vel_limit_rad_s_));
  }

  void ScheduleAutoDisable() {
    if (!auto_disable_after_enable_) {
      return;
    }
    StopAutoDisableTimer();
    auto_disable_timer_ = nh_.createTimer(
        ros::Duration(auto_disable_delay_sec_),
        &RobstrideDriverNode::AutoDisableTimerCb, this, true);
  }

  void AutoDisableTimerCb(const ros::TimerEvent&) {
    if (DisableMotor(false)) {
      ROS_INFO("Auto disable sent after enable");
    }
  }

  void PerformHandshake() {
    std::array<uint8_t, 8> payload{};
    if (!SendCommand(kTypeEnable, payload)) {
      ROS_WARN("Initial handshake: Enable failed");
      return;
    }
    ros::Duration(auto_disable_delay_sec_).sleep();
    payload.fill(0);
    if (!SendCommand(kTypeDisable, payload)) {
      ROS_WARN("Initial handshake: Disable failed");
    }
  }

  void RxLoop() {
    const int fd = can_interface_->nativeHandle();
    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;

    while (ros::ok() && running_.load()) {
      const int ret = ::poll(&pfd, 1, 200);
      if (ret < 0) {
        if (errno == EINTR) {
          continue;
        }
        ROS_ERROR_STREAM("poll error: " << strerror(errno));
        break;
      }
      if (ret == 0) {
        continue;
      }
      if (pfd.revents & POLLIN) {
        can_frame frame{};
        if (!can_interface_->readFrame(frame)) {
          continue;
        }
        const uint8_t type = ExtractType(frame);
        if (type == kTypeFeedback) {
          PublishJointState(frame);
        }
      }
    }
  }

  void PublishJointState(const can_frame& frame) {
    const int16_t raw_angle = ReadI16BE(frame, 0);
    const int16_t raw_velocity = ReadI16BE(frame, 2);
    const int16_t raw_torque = ReadI16BE(frame, 4);
    const int16_t raw_temperature = ReadI16BE(frame, 6);
    const double angle = MapRawToRange(raw_angle, angle_min_rad_, angle_max_rad_);
    const double velocity =
        MapRawToRange(raw_velocity, velocity_min_rad_s_, velocity_max_rad_s_);
    const double torque =
        MapRawToRange(raw_torque, torque_min_nm_, torque_max_nm_);
    const double temperature_c =
        static_cast<double>(raw_temperature) * temperature_c_per_count_;

    sensor_msgs::JointState msg;
    msg.header.stamp = ros::Time::now();
    msg.name.push_back(joint_name_);
    msg.position.push_back(angle);
    msg.velocity.push_back(velocity);
    msg.effort.push_back(torque);

    ROS_DEBUG_STREAM("Temp raw " << raw_temperature << " => "
                     << temperature_c << " degC");

    joint_pub_.publish(msg);

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_raw_angle_ = raw_angle;
      last_raw_velocity_ = raw_velocity;
      last_raw_torque_ = raw_torque;
      last_raw_temperature_ = raw_temperature;
      last_feedback_time_ = msg.header.stamp;
      last_feedback_valid_ = true;
    }
  }

  void DiagnosticsTimerCb(const ros::TimerEvent&) {
    if (!diagnostics_pub_) {
      return;
    }
    diagnostic_msgs::DiagnosticArray array;
    array.header.stamp = ros::Time::now();

    diagnostic_msgs::DiagnosticStatus status;
    status.name = "robstride_motor_" + std::to_string(static_cast<int>(motor_id_));
    status.hardware_id =
        "robstride_" + std::to_string(static_cast<int>(motor_id_));

    double age_ms = std::numeric_limits<double>::infinity();
    bool motor_enabled = false;
    bool has_feedback = false;
    int16_t raw_angle = 0;
    int16_t raw_velocity = 0;
    int16_t raw_torque = 0;
    int16_t raw_temperature = 0;
    uint8_t run_mode_snapshot = current_run_mode_;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      motor_enabled = motor_enabled_;
      has_feedback = last_feedback_valid_;
      raw_angle = last_raw_angle_;
      raw_velocity = last_raw_velocity_;
      raw_torque = last_raw_torque_;
      raw_temperature = last_raw_temperature_;
      run_mode_snapshot = current_run_mode_;
      if (last_feedback_valid_) {
        age_ms = (array.header.stamp - last_feedback_time_).toSec() * 1000.0;
      }
    }
    const double angle = MapRawToRange(raw_angle, angle_min_rad_, angle_max_rad_);
    const double velocity =
        MapRawToRange(raw_velocity, velocity_min_rad_s_, velocity_max_rad_s_);
    const double torque =
        MapRawToRange(raw_torque, torque_min_nm_, torque_max_nm_);
    const double temperature_c =
        static_cast<double>(raw_temperature) * temperature_c_per_count_;

    const bool timed_out = !has_feedback || (age_ms > timeout_sec_ * 1000.0);
    if (timed_out) {
      status.level = diagnostic_msgs::DiagnosticStatus::ERROR;
      status.message = "TIMEOUT";
    } else if (!motor_enabled) {
      status.level = diagnostic_msgs::DiagnosticStatus::WARN;
      status.message = "DISABLED";
    } else {
      status.level = diagnostic_msgs::DiagnosticStatus::OK;
      status.message = "ENABLED";
    }

    auto make_value = [](const std::string& key, const std::string& value) {
      diagnostic_msgs::KeyValue kv;
      kv.key = key;
      kv.value = value;
      return kv;
    };

    status.values.push_back(make_value("motor_enabled", motor_enabled ? "true" : "false"));
    status.values.push_back(make_value("last_feedback_ms",
                                       has_feedback ? std::to_string(age_ms) : "n/a"));
    status.values.push_back(make_value("timeout_ms", std::to_string(timeout_sec_ * 1000.0)));
    status.values.push_back(make_value("angle_raw", std::to_string(raw_angle)));
    status.values.push_back(make_value("velocity_raw", std::to_string(raw_velocity)));
    status.values.push_back(make_value("torque_raw", std::to_string(raw_torque)));
    status.values.push_back(make_value("temperature_raw", std::to_string(raw_temperature)));
    status.values.push_back(
        make_value("run_mode", std::to_string(static_cast<int>(run_mode_snapshot))));
    status.values.push_back(make_value("angle", std::to_string(angle)));
    status.values.push_back(make_value("velocity", std::to_string(velocity)));
    status.values.push_back(make_value("torque", std::to_string(torque)));
    status.values.push_back(
        make_value("temperature_degC", std::to_string(temperature_c)));

    array.status.push_back(status);
    diagnostics_pub_.publish(array);

    if (timed_out) {
      MaybeAutoDisableOnFault("timeout");
    } else {
      std::lock_guard<std::mutex> lock(state_mutex_);
      fault_latched_ = false;
    }
  }

  void MaybeAutoDisableOnFault(const std::string& reason) {
    if (!auto_disable_on_fault_) {
      return;
    }

    bool should_disable = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (fault_latched_ || !motor_enabled_) {
        return;
      }
      fault_latched_ = true;
      should_disable = true;
    }

    if (!should_disable) {
      return;
    }

    std::array<uint8_t, 8> payload{};
    if (SendCommand(kTypeDisable, payload)) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        motor_enabled_ = false;
      }
      StopAutoDisableTimer();
      ROS_WARN_STREAM("Auto disable triggered due to " << reason);
    }
  }

  void Shutdown() {
    if (running_.exchange(false)) {
      if (rx_thread_.joinable()) {
        rx_thread_.join();
      }
    }
    StopAutoDisableTimer();
    if (diagnostics_timer_.isValid()) {
      diagnostics_timer_.stop();
    }
    if (cmd_publish_timer_.isValid()) {
      cmd_publish_timer_.stop();
    }
    if (can_interface_) {
      can_interface_->close();
    }
  }

  void StopAutoDisableTimer() {
    if (auto_disable_timer_.isValid()) {
      auto_disable_timer_.stop();
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::string can_iface_;
  std::string joint_name_;
  uint8_t motor_id_;
  uint8_t host_id_;
  double angle_min_rad_;
  double angle_max_rad_;
  double velocity_min_rad_s_;
  double velocity_max_rad_s_;
  double torque_min_nm_;
  double torque_max_nm_;
  double temperature_c_per_count_;

  ros::Publisher joint_pub_;
  ros::Publisher target_vel_pub_;
  ros::Publisher diagnostics_pub_;
  ros::ServiceServer enable_srv_;
  ros::ServiceServer disable_srv_;
  ros::ServiceServer set_zero_srv_;
  ros::ServiceServer set_run_mode_srv_;
  ros::Timer auto_disable_timer_;
  ros::Timer diagnostics_timer_;
  ros::Timer cmd_publish_timer_;
  ros::Subscriber cmd_vel_sub_;

  std::unique_ptr<robstride_driver::CanInterface> can_interface_;
  std::thread rx_thread_;
  bool auto_disable_after_enable_;
  double auto_disable_delay_sec_;
  bool initial_handshake_;
  double timeout_sec_;
  bool auto_disable_on_fault_;
  uint8_t run_mode_default_;
  uint8_t current_run_mode_;
  bool run_mode_written_;

  bool motor_enabled_;
  bool last_feedback_valid_;
  bool fault_latched_;
  ros::Time last_feedback_time_;
  int16_t last_raw_angle_;
  int16_t last_raw_velocity_;
  int16_t last_raw_torque_;
  int16_t last_raw_temperature_;
  std::mutex state_mutex_;
  double vel_limit_rad_s_;
  double vel_deadman_timeout_sec_;
  double cmd_rate_hz_;
  double target_velocity_rad_s_;
  bool command_active_;
  bool vel_deadman_triggered_;
  ros::Time last_cmd_time_;
  std::mutex command_mutex_;

  std::atomic_bool running_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "robstride_driver_node");

  RobstrideDriverNode node;
  if (!node.Init()) {
    return 1;
  }

  ros::spin();
  return 0;
}

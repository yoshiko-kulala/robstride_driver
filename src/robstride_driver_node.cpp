#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <poll.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_srvs/Trigger.h>
#include <string>
#include <thread>

#include "robstride_driver/Disable.h"
#include "robstride_driver/can_interface.h"

namespace {

constexpr uint8_t kTypeFeedback = 0x02;
constexpr uint8_t kTypeEnable = 0x03;
constexpr uint8_t kTypeDisable = 0x04;
constexpr uint8_t kTypeZero = 0x06;
constexpr uint8_t kDefaultHostId = 0xFD;
constexpr double kDefaultAutoDisableDelayMs = 200.0;

uint32_t MakeCanId(uint8_t type, uint8_t host_field, uint8_t motor_id) {
  const uint32_t type_bits = static_cast<uint32_t>(type & 0x1F) << 24;
  const uint32_t host_bits = static_cast<uint32_t>(host_field) << 8;
  const uint32_t motor_bits = motor_id;
  return type_bits | host_bits | motor_bits;
}

uint8_t ExtractType(const can_frame& frame) {
  return static_cast<uint8_t>((frame.can_id & CAN_EFF_MASK) >> 24);
}

int16_t ReadI16LE(const can_frame& frame, size_t offset) {
  const uint16_t low = frame.data[offset];
  const uint16_t high = frame.data[offset + 1];
  return static_cast<int16_t>((high << 8) | low);
}

}  // namespace

class RobstrideDriverNode {
 public:
  RobstrideDriverNode()
      : nh_(),
        private_nh_("~"),
        motor_id_(0x7F),
        host_id_(kDefaultHostId),
        angle_scale_(0.001),
        velocity_scale_(0.001),
        torque_scale_(0.001),
        temperature_scale_(0.1),
        auto_disable_after_enable_(true),
        auto_disable_delay_sec_(kDefaultAutoDisableDelayMs / 1000.0),
        initial_handshake_(true),
        motor_enabled_(false),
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

    private_nh_.param("angle_scale", angle_scale_, 0.001);
    private_nh_.param("velocity_scale", velocity_scale_, 0.001);
    private_nh_.param("torque_scale", torque_scale_, 0.001);
    private_nh_.param("temperature_scale", temperature_scale_, 0.1);
    private_nh_.param("auto_disable_after_enable", auto_disable_after_enable_, true);
    double auto_disable_delay_ms = kDefaultAutoDisableDelayMs;
    private_nh_.param("auto_disable_delay_ms", auto_disable_delay_ms, kDefaultAutoDisableDelayMs);
    private_nh_.param("initial_handshake", initial_handshake_, true);
    auto_disable_delay_sec_ = auto_disable_delay_ms / 1000.0;

    can_interface_ = std::make_unique<robstride_driver::CanInterface>(can_iface_);
    if (!can_interface_->open()) {
      ROS_ERROR_STREAM("Failed to open CAN interface " << can_iface_);
      return false;
    }

    joint_pub_ = nh_.advertise<sensor_msgs::JointState>("/robstride/joint_state", 10);
    enable_srv_ = nh_.advertiseService("/robstride/enable",
                                       &RobstrideDriverNode::HandleEnable, this);
    disable_srv_ = nh_.advertiseService("/robstride/disable",
                                        &RobstrideDriverNode::HandleDisable, this);
    set_zero_srv_ = nh_.advertiseService("/robstride/set_zero",
                                         &RobstrideDriverNode::HandleSetZero, this);

    if (initial_handshake_) {
      PerformHandshake();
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
    std::array<uint8_t, 8> payload{};
    if (SendCommand(kTypeEnable, payload)) {
      motor_enabled_ = true;
      ScheduleAutoDisable();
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
    if (SendCommand(kTypeDisable, payload)) {
      motor_enabled_ = false;
      auto_disable_timer_.stop();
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

  bool SendCommand(uint8_t type, const std::array<uint8_t, 8>& payload) {
    if (!can_interface_) {
      ROS_ERROR("CAN interface is not initialized");
      return false;
    }
    const uint32_t can_id = MakeCanId(type, host_id_, motor_id_);
    return can_interface_->sendFrame(can_id, payload);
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
    StopAutoDisableTimer();
    std::array<uint8_t, 8> payload{};
    if (SendCommand(kTypeDisable, payload)) {
      motor_enabled_ = false;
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
    const int16_t raw_angle = ReadI16LE(frame, 0);
    const int16_t raw_velocity = ReadI16LE(frame, 2);
    const int16_t raw_torque = ReadI16LE(frame, 4);
    const int16_t raw_temperature = ReadI16LE(frame, 6);

    sensor_msgs::JointState msg;
    msg.header.stamp = ros::Time::now();
    msg.name.push_back(joint_name_);
    msg.position.push_back(static_cast<double>(raw_angle) * angle_scale_);
    msg.velocity.push_back(static_cast<double>(raw_velocity) * velocity_scale_);
    msg.effort.push_back(static_cast<double>(raw_torque) * torque_scale_);

    // 温度は effort 配列に載せられないのでログとして表示
    ROS_DEBUG_STREAM("Temp raw " << raw_temperature << " => "
                     << static_cast<double>(raw_temperature) * temperature_scale_);

    joint_pub_.publish(msg);
  }

  void Shutdown() {
    if (running_.exchange(false)) {
      if (rx_thread_.joinable()) {
        rx_thread_.join();
      }
    }
    StopAutoDisableTimer();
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
  double angle_scale_;
  double velocity_scale_;
  double torque_scale_;
  double temperature_scale_;

  ros::Publisher joint_pub_;
  ros::ServiceServer enable_srv_;
  ros::ServiceServer disable_srv_;
  ros::ServiceServer set_zero_srv_;
  ros::Timer auto_disable_timer_;

  std::unique_ptr<robstride_driver::CanInterface> can_interface_;
  std::thread rx_thread_;
  bool auto_disable_after_enable_;
  double auto_disable_delay_sec_;
  bool initial_handshake_;
  bool motor_enabled_;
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

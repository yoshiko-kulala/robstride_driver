#include <array>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <string>
#include <thread>
#include <stdexcept>

#include "robstride_driver/can_interface.h"

using robstride_driver::CanInterface;

namespace {

constexpr uint8_t kDefaultHostId = 0xFD;
constexpr uint8_t kDefaultMotorId = 0x7F;  // 実機補足値
constexpr uint8_t kTypeEnable = 0x03;
constexpr uint8_t kTypeDisable = 0x04;
constexpr uint8_t kTypeFeedback = 0x02;

std::atomic_bool keep_running{true};

struct Options {
  std::string ifname = "can0";
  uint8_t host_id = kDefaultHostId;
  uint8_t motor_id = kDefaultMotorId;
  bool clear_fault_on_disable = false;
};

void SignalHandler(int) { keep_running = false; }

uint32_t MakeCanId(uint8_t type, uint8_t host_field, uint8_t motor_id) {
  const uint32_t type_bits = static_cast<uint32_t>(type & 0x1F) << 24;
  const uint32_t host_bits = static_cast<uint32_t>(host_field) << 8;
  const uint32_t motor_bits = motor_id;
  return type_bits | host_bits | motor_bits;
}

uint8_t ExtractType(const can_frame& frame) {
  return static_cast<uint8_t>((frame.can_id & CAN_EFF_MASK) >> 24);
}

std::string DescribeFrame(const can_frame& frame) {
  std::ostringstream oss;
  const uint32_t raw_id = frame.can_id & CAN_EFF_MASK;
  oss << "CAN ID 0x" << std::hex << std::setw(8) << std::setfill('0') << raw_id
      << " type=0x" << std::setw(2) << static_cast<int>(ExtractType(frame))
      << std::dec << " data:";
  for (int i = 0; i < frame.can_dlc; ++i) {
    oss << ' ' << std::hex << std::setw(2) << std::setfill('0')
        << static_cast<int>(frame.data[i]);
  }
  return oss.str();
}

int16_t ReadI16LE(const can_frame& frame, size_t offset) {
  const uint16_t low = frame.data[offset];
  const uint16_t high = frame.data[offset + 1];
  return static_cast<int16_t>((high << 8) | low);
}

void PrintFeedback(const can_frame& frame) {
  const int16_t angle = ReadI16LE(frame, 0);
  const int16_t velocity = ReadI16LE(frame, 2);
  const int16_t torque = ReadI16LE(frame, 4);
  const int16_t temperature = ReadI16LE(frame, 6);

  std::cout << "[Type2] angle(raw)=" << angle << " velocity(raw)=" << velocity
            << " torque(raw)=" << torque
            << " temperature(raw)=" << temperature << '\n';
}

void SendCommand(CanInterface& can, uint8_t type,
                 const std::array<uint8_t, 8>& payload, const Options& opt) {
  const uint32_t can_id = MakeCanId(type, opt.host_id, opt.motor_id);
  if (!can.sendFrame(can_id, payload)) {
    throw std::runtime_error("Failed to send CAN frame");
  }
}

Options ParseArgs(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--if" && i + 1 < argc) {
      opt.ifname = argv[++i];
    } else if (arg == "--host" && i + 1 < argc) {
      opt.host_id = static_cast<uint8_t>(std::stoi(argv[++i], nullptr, 0));
    } else if (arg == "--motor" && i + 1 < argc) {
      opt.motor_id = static_cast<uint8_t>(std::stoi(argv[++i], nullptr, 0));
    } else if (arg == "--clear-fault") {
      opt.clear_fault_on_disable = true;
    } else if (arg == "--help") {
      std::cout << "Usage: rosrun robstride_driver robstride_minimal "
                   "[--if canX] [--host 0xFD] [--motor 0x7F] "
                   "[--clear-fault]\n";
      std::exit(0);
    } else {
      std::cerr << "Unknown argument: " << arg << '\n';
      std::exit(1);
    }
  }
  return opt;
}

}  // namespace

int main(int argc, char** argv) {
  const Options opt = ParseArgs(argc, argv);

  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  CanInterface can(opt.ifname);
  if (!can.open()) {
    std::cerr << "Failed to open CAN interface " << opt.ifname << '\n';
    return 1;
  }

  std::cout << "Sending Enable (type=3) to motor 0x" << std::hex
            << static_cast<int>(opt.motor_id) << std::dec << '\n';
  std::array<uint8_t, 8> payload{};
  try {
    SendCommand(can, kTypeEnable, payload, opt);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  payload.fill(0);
  payload[0] = opt.clear_fault_on_disable ? 1 : 0;
  std::cout << "Sending Disable (type=4) data0=" << static_cast<int>(payload[0])
            << '\n';
  try {
    SendCommand(can, kTypeDisable, payload, opt);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }

  std::cout << "Listening for Type2 feedback... (Ctrl+C to exit)\n";
  const int fd = can.nativeHandle();

  while (keep_running.load()) {
    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;
    const int ret = ::poll(&pfd, 1, 200);
    if (ret < 0) {
      if (errno == EINTR) {
        continue;
      }
      std::perror("poll");
      return 1;
    }
    if (ret == 0) {
      continue;
    }
    if (pfd.revents & POLLIN) {
      can_frame frame{};
      if (!can.readFrame(frame)) {
        if (!keep_running.load()) {
          break;
        }
        std::cerr << "Failed to read frame\n";
        return 1;
      }
      const uint8_t type = ExtractType(frame);
      if (type == kTypeFeedback) {
        PrintFeedback(frame);
      } else {
        std::cout << DescribeFrame(frame) << '\n';
      }
    }
  }

  std::cout << "Exiting robstride_minimal\n";
  return 0;
}

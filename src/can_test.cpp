#include <array>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <poll.h>
#include <sstream>

#include "robstride_driver/can_interface.h"

using robstride_driver::CanInterface;

namespace {
std::atomic_bool keep_running{true};

void SignalHandler(int) { keep_running = false; }

std::string FormatFrame(const can_frame& frame) {
  std::ostringstream oss;
  const bool is_extended = (frame.can_id & CAN_EFF_FLAG) != 0;
  const uint32_t id = frame.can_id & (is_extended ? CAN_EFF_MASK : CAN_SFF_MASK);
  oss << (is_extended ? "EFF" : "SFF") << " ID 0x" << std::hex << std::uppercase
      << std::setw(is_extended ? 8 : 3) << std::setfill('0') << id << " Data:";
  oss << std::dec << std::setfill(' ');
  for (size_t i = 0; i < frame.can_dlc; ++i) {
    oss << ' ' << std::setw(2) << std::setfill('0') << std::hex
        << static_cast<int>(frame.data[i] & 0xFF);
  }
  return oss.str();
}
}  // namespace

int main(int argc, char** argv) {
  const std::string ifname = (argc > 1) ? argv[1] : "can0";

  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  CanInterface can(ifname);
  if (!can.open()) {
    std::cerr << "Failed to open CAN interface " << ifname << '\n';
    return 1;
  }

  std::array<uint8_t, 8> zeros{};
  constexpr uint32_t kTestId = 0x00000000;

  std::cout << "Sending test frame on " << ifname << "...\n";
  if (!can.sendFrame(kTestId, zeros)) {
    std::cerr << "Failed to send test frame\n";
    return 1;
  }
  std::cout << "Test frame sent. Listening for frames (Ctrl+C to exit).\n";

  const int fd = can.nativeHandle();
  while (keep_running.load()) {
    pollfd pfd {};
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
      continue;  // timeout: re-check keep_running
    }
    if (pfd.revents & POLLIN) {
      can_frame frame {};
      if (!can.readFrame(frame)) {
        if (!keep_running.load()) {
          break;
        }
        std::cerr << "Failed to read frame\n";
        return 1;
      }
      std::cout << FormatFrame(frame) << std::endl;
    }
  }

  std::cout << "Exiting can_test.\n";
  return 0;
}

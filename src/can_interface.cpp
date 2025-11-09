#include "robstride_driver/can_interface.h"

#include <cerrno>
#include <cstring>
#include <iostream>

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace robstride_driver {

namespace {
constexpr int kInvalidSocket = -1;
}

CanInterface::CanInterface(std::string ifname)
    : ifname_(std::move(ifname)), socket_fd_(kInvalidSocket) {}

CanInterface::~CanInterface() { close(); }

bool CanInterface::open() {
  if (isOpen()) {
    return true;
  }

  socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    std::perror("socket");
    return false;
  }

  ifreq ifr {};
  std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", ifname_.c_str());
  if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    std::perror("ioctl");
    close();
    return false;
  }

  sockaddr_can addr {};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(socket_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    std::perror("bind");
    close();
    return false;
  }

  return true;
}

void CanInterface::close() {
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = kInvalidSocket;
  }
}

bool CanInterface::sendFrame(uint32_t can_id,
                             const std::array<uint8_t, 8>& data) {
  if (!isOpen()) {
    std::cerr << "CAN socket is not open\n";
    return false;
  }

  can_frame frame {};
  frame.can_id = can_id | CAN_EFF_FLAG;
  frame.can_dlc = 8;
  std::memcpy(frame.data, data.data(), frame.can_dlc);

  const ssize_t bytes = ::write(socket_fd_, &frame, sizeof(frame));
  if (bytes != static_cast<ssize_t>(sizeof(frame))) {
    std::perror("write");
    return false;
  }
  return true;
}

bool CanInterface::readFrame(can_frame& frame) {
  if (!isOpen()) {
    std::cerr << "CAN socket is not open\n";
    return false;
  }

  while (true) {
    const ssize_t bytes = ::read(socket_fd_, &frame, sizeof(frame));
    if (bytes < 0) {
      if (errno == EINTR) {
        continue;  // interrupted by signal, retry read
      }
      std::perror("read");
      return false;
    }
    if (bytes != static_cast<ssize_t>(sizeof(frame))) {
      std::cerr << "Short read from CAN socket\n";
      return false;
    }
    return true;
  }
}

}  // namespace robstride_driver

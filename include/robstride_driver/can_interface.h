#pragma once

#include <array>
#include <cstdint>
#include <string>

#include <linux/can.h>

namespace robstride_driver {

class CanInterface {
 public:
  explicit CanInterface(std::string ifname);
  ~CanInterface();

  bool open();
  void close();
  bool isOpen() const { return socket_fd_ >= 0; }
  int nativeHandle() const { return socket_fd_; }

  bool sendFrame(uint32_t can_id, const std::array<uint8_t, 8>& data);
  bool readFrame(can_frame& frame);

 private:
  std::string ifname_;
  int socket_fd_;
};

}  // namespace robstride_driver

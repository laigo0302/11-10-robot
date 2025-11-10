#include "newarm_hardware/socketcan_client.hpp"

#ifdef __linux__
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <iostream>

namespace newarm_hardware
{

class SocketCanClientLinux : public SocketCanClient
{
public:
  SocketCanClientLinux() = default;
  ~SocketCanClientLinux() override { if (fd_ >= 0) ::close(fd_); }

  bool open(const std::string & ifname) override
  {
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) return false;

    struct ifreq ifr;
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    if (ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) return false;

    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0) return false;
    return true;
  }

  bool send(const CanFrame & f) override
  {
    struct can_frame frame{};
    frame.can_id = f.can_id | (f.is_extended ? CAN_EFF_FLAG : 0);
    frame.can_dlc = f.dlc;
    std::memcpy(frame.data, f.data, f.dlc);
    int nbytes = ::write(fd_, &frame, sizeof(frame));
    return nbytes == sizeof(frame);
  }

  std::optional<CanFrame> receive(int timeout_ms) override
  {
    fd_set read_fds; FD_ZERO(&read_fds); FD_SET(fd_, &read_fds);
    struct timeval tv; tv.tv_sec = timeout_ms / 1000; tv.tv_usec = (timeout_ms % 1000) * 1000;
    int ret = ::select(fd_ + 1, &read_fds, nullptr, nullptr, &tv);
    if (ret <= 0) return std::nullopt;
    struct can_frame frame{}; int nbytes = ::read(fd_, &frame, sizeof(frame));
    if (nbytes != sizeof(frame)) return std::nullopt;
    CanFrame out; out.can_id = frame.can_id & CAN_EFF_MASK; out.is_extended = (frame.can_id & CAN_EFF_FLAG);
    out.dlc = frame.can_dlc; std::memcpy(out.data, frame.data, out.dlc); return out;
  }

private:
  int fd_{-1};
};

std::shared_ptr<SocketCanClient> create_socketcan_client()
{
  return std::make_shared<SocketCanClientLinux>();
}

} // namespace newarm_hardware

#else

namespace newarm_hardware
{
class SocketCanClientDummy : public SocketCanClient
{
public:
  bool open(const std::string &) override { return false; }
  bool send(const CanFrame &) override { return false; }
  std::optional<CanFrame> receive(int) override { return std::nullopt; }
};

std::shared_ptr<SocketCanClient> create_socketcan_client()
{
  return std::make_shared<SocketCanClientDummy>();
}
} // namespace newarm_hardware

#endif
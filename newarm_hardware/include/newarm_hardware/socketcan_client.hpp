#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include <optional>
#include <memory>

namespace newarm_hardware
{

struct CanFrame
{
  uint32_t can_id{0}; // 29-bit extended id allowed
  bool is_extended{true};
  uint8_t dlc{0};
  uint8_t data[8]{};
};

class SocketCanClient
{
public:
  virtual ~SocketCanClient() = default;
  virtual bool open(const std::string & ifname) = 0;
  virtual bool send(const CanFrame & frame) = 0;
  virtual std::optional<CanFrame> receive(int timeout_ms) = 0;
};

// Linux implementation placeholder (Windows needs a different backend or WSL)
std::shared_ptr<SocketCanClient> create_socketcan_client();

} // namespace newarm_hardware

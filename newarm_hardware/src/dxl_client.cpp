#include "newarm_hardware/dxl_client.hpp"
#include "dynamixel_sdk/dynamixel_sdk.h"
#include <cmath>
#include <unordered_map>
#include <algorithm>

namespace newarm_hardware
{

// Conversion constants from AAA2 (dxl_communication.h)
static constexpr double RAD2DEG = 57.2957795130823208768;
// XL320
static constexpr double XL320_TOTAL_ANGLE_DEG = 296.67;
static constexpr uint32_t XL320_TOTAL_RANGE_POS = 1023; // 0..1022 used to get middle
static constexpr uint32_t XL320_MIDDLE_POS = 511;
static constexpr uint16_t XL320_ADDR_TORQUE_ENABLE = 24;
static constexpr uint16_t XL320_ADDR_GOAL_POSITION = 30;
static constexpr uint16_t XL320_ADDR_PRESENT_POSITION = 37;
static constexpr uint16_t XL320_ADDR_PRESENT_SPEED = 39;
// XL430
static constexpr double XL430_TOTAL_ANGLE_DEG = 360.36;
static constexpr uint32_t XL430_TOTAL_RANGE_POS = 4095; // 0..4094 used to get middle
static constexpr uint32_t XL430_MIDDLE_POS = 2047;
static constexpr uint16_t XL430_ADDR_TORQUE_ENABLE = 64;
static constexpr uint16_t XL430_ADDR_GOAL_POSITION = 116;
static constexpr uint16_t XL430_ADDR_PRESENT_VELOCITY = 128;
static constexpr uint16_t XL430_ADDR_PRESENT_POSITION = 132;
static constexpr uint16_t XL430_ADDR_PROFILE_VELOCITY = 112;
static constexpr uint16_t XL430_ADDR_PROFILE_ACCELERATION = 108;

class DxlClientSDK : public DxlClient
{
public:
  bool open(const std::string & port, int baudrate) override
  {
    portHandler_ = std::unique_ptr<dynamixel::PortHandler>(dynamixel::PortHandler::getPortHandler(port.c_str()));
    packetHandler_ = std::unique_ptr<dynamixel::PacketHandler>(dynamixel::PacketHandler::getPacketHandler(2.0));
    if (!portHandler_->openPort()) return false;
    if (!portHandler_->setBaudRate(baudrate)) return false;
    return true;
  }

  void register_servo(int id, DxlModel model) override { id_model_[id] = model; }

  bool torque_enable(int id, bool on) override
  {
    auto it = id_model_.find(id);
    if (it == id_model_.end()) return false;
    uint16_t addr = (it->second == DxlModel::XL430) ? XL430_ADDR_TORQUE_ENABLE : XL320_ADDR_TORQUE_ENABLE;
    uint8_t value = on ? 1 : 0;
    int rc = packetHandler_->write1ByteTxRx(portHandler_.get(), id, addr, value, &dxl_error_);
    return rc == COMM_SUCCESS && dxl_error_ == 0;
  }

  bool set_profile_velocity(int id, int ticks) override
  {
    auto it = id_model_.find(id);
    if (it == id_model_.end()) return false;
    if (it->second != DxlModel::XL430) return true; // no-op for XL320
    uint32_t v = static_cast<uint32_t>(std::max(0, ticks));
    int rc = packetHandler_->write4ByteTxRx(portHandler_.get(), id, XL430_ADDR_PROFILE_VELOCITY, v, &dxl_error_);
    return rc == COMM_SUCCESS && dxl_error_ == 0;
  }

  bool set_profile_acceleration(int id, int ticks) override
  {
    auto it = id_model_.find(id);
    if (it == id_model_.end()) return false;
    if (it->second != DxlModel::XL430) return true; // no-op for XL320
    uint32_t a = static_cast<uint32_t>(std::max(0, ticks));
    int rc = packetHandler_->write4ByteTxRx(portHandler_.get(), id, XL430_ADDR_PROFILE_ACCELERATION, a, &dxl_error_);
    return rc == COMM_SUCCESS && dxl_error_ == 0;
  }

  bool set_position(int id, double rad) override
  {
    // Use batch operation for single servo to maintain consistency
    return set_positions_batch({id}, {rad});
  }

  bool set_positions_batch(const std::vector<int>& ids, const std::vector<double>& rads) override
  {
    if (ids.size() != rads.size() || ids.empty()) return false;

    // Separate XL430 and XL320 servos for different sync write operations
    std::vector<uint8_t> xl430_ids, xl320_ids;
    std::vector<uint32_t> xl430_positions, xl320_positions;

    for (size_t i = 0; i < ids.size(); ++i)
    {
      auto it = id_model_.find(ids[i]);
      if (it == id_model_.end()) continue;

      if (it->second == DxlModel::XL430)
      {
        double tick_d = XL430_MIDDLE_POS + (rads[i] * RAD2DEG * static_cast<double>(XL430_TOTAL_RANGE_POS)) / XL430_TOTAL_ANGLE_DEG;
        uint32_t ticks = static_cast<uint32_t>(std::round(std::clamp(tick_d, 0.0, 4094.0)));
        xl430_ids.push_back(static_cast<uint8_t>(ids[i]));
        xl430_positions.push_back(ticks);
      }
      else // XL320
      {
        double tick_d = XL320_MIDDLE_POS + (rads[i] * RAD2DEG * static_cast<double>(XL320_TOTAL_RANGE_POS)) / XL320_TOTAL_ANGLE_DEG;
        uint32_t ticks = static_cast<uint32_t>(std::round(std::clamp(tick_d, 0.0, 1022.0)));
        xl320_ids.push_back(static_cast<uint8_t>(ids[i]));
        xl320_positions.push_back(ticks);
      }
    }

    bool success = true;

    // Sync write for XL430 servos (4-byte positions)
    if (!xl430_ids.empty())
    {
      dynamixel::GroupSyncWrite groupSyncWrite(portHandler_.get(), packetHandler_.get(), XL430_ADDR_GOAL_POSITION, 4);
      
      for (size_t i = 0; i < xl430_ids.size(); ++i)
      {
        uint8_t params[4] = {
          static_cast<uint8_t>(xl430_positions[i] & 0xFF),
          static_cast<uint8_t>((xl430_positions[i] >> 8) & 0xFF),
          static_cast<uint8_t>((xl430_positions[i] >> 16) & 0xFF),
          static_cast<uint8_t>((xl430_positions[i] >> 24) & 0xFF)
        };
        if (!groupSyncWrite.addParam(xl430_ids[i], params))
        {
          groupSyncWrite.clearParam();
          success = false;
          break;
        }
      }
      
      if (success)
      {
        int result = groupSyncWrite.txPacket();
        success = (result == COMM_SUCCESS);
      }
      groupSyncWrite.clearParam();
    }

    // Sync write for XL320 servos (2-byte positions)
    if (success && !xl320_ids.empty())
    {
      dynamixel::GroupSyncWrite groupSyncWrite(portHandler_.get(), packetHandler_.get(), XL320_ADDR_GOAL_POSITION, 2);
      
      for (size_t i = 0; i < xl320_ids.size(); ++i)
      {
        uint8_t params[2] = {
          static_cast<uint8_t>(xl320_positions[i] & 0xFF),
          static_cast<uint8_t>((xl320_positions[i] >> 8) & 0xFF)
        };
        if (!groupSyncWrite.addParam(xl320_ids[i], params))
        {
          groupSyncWrite.clearParam();
          success = false;
          break;
        }
      }
      
      if (success)
      {
        int result = groupSyncWrite.txPacket();
        success = (result == COMM_SUCCESS);
      }
      groupSyncWrite.clearParam();
    }

    return success;
  }

  bool get_state(int id, double & pos_rad, double & vel_rad_s) override
  {
    auto it = id_model_.find(id);
    if (it == id_model_.end()) return false;

    if (it->second == DxlModel::XL430)
    {
      uint32_t pos = 0; uint32_t vel_raw = 0;
      int rc = packetHandler_->read4ByteTxRx(portHandler_.get(), id, XL430_ADDR_PRESENT_POSITION, &pos, &dxl_error_);
      if (rc != COMM_SUCCESS) return false;
      rc = packetHandler_->read4ByteTxRx(portHandler_.get(), id, XL430_ADDR_PRESENT_VELOCITY, &vel_raw, &dxl_error_);
      if (rc != COMM_SUCCESS) return false;
      // position
      pos_rad = ((static_cast<double>(pos) - static_cast<double>(XL430_MIDDLE_POS)) * XL430_TOTAL_ANGLE_DEG) / (RAD2DEG * static_cast<double>(XL430_TOTAL_RANGE_POS));
      // velocity: XL430 unit = 0.229 rpm per tick (signed)
      int32_t vel_signed = static_cast<int32_t>(vel_raw);
      double rpm = 0.229 * static_cast<double>(vel_signed);
      vel_rad_s = rpm * (2.0 * M_PI) / 60.0;
      return true;
    }
    else // XL320
    {
      uint16_t pos = 0; uint16_t spd = 0;
      int rc = packetHandler_->read2ByteTxRx(portHandler_.get(), id, XL320_ADDR_PRESENT_POSITION, &pos, &dxl_error_);
      if (rc != COMM_SUCCESS) return false;
      rc = packetHandler_->read2ByteTxRx(portHandler_.get(), id, XL320_ADDR_PRESENT_SPEED, &spd, &dxl_error_);
      if (rc != COMM_SUCCESS) return false;
      pos_rad = ((static_cast<double>(pos) - static_cast<double>(XL320_MIDDLE_POS)) * XL320_TOTAL_ANGLE_DEG) / (RAD2DEG * static_cast<double>(XL320_TOTAL_RANGE_POS));
      // XL320 speed unit ≈ 0.111 rpm per unit (direction handling varies by model; provide magnitude only)
      double rpm = 0.111 * static_cast<double>(spd & 0x3FF); // keep 10-bit magnitude
      vel_rad_s = rpm * (2.0 * M_PI) / 60.0;
      return true;
    }
  }

private:
  std::unique_ptr<dynamixel::PortHandler> portHandler_;
  std::unique_ptr<dynamixel::PacketHandler> packetHandler_;
  uint8_t dxl_error_{0};
  std::unordered_map<int, DxlModel> id_model_;
};

std::shared_ptr<DxlClient> create_dxl_client()
{
  return std::make_shared<DxlClientSDK>();
}

} // namespace newarm_hardware



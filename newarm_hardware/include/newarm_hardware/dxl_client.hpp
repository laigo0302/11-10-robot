#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include <optional>
#include <memory>

namespace newarm_hardware
{

enum class DxlModel { XL430, XL320 };

class DxlClient
{
public:
  virtual ~DxlClient() = default;
  virtual bool open(const std::string & port, int baudrate) = 0;
  // Register servo model for a given ID (must be called before set/get on that ID)
  virtual void register_servo(int id, DxlModel model) = 0;
  // Enable/disable torque for a given ID
  virtual bool torque_enable(int id, bool on) = 0;
  virtual bool set_position(int id, double rad) = 0;
  virtual bool get_state(int id, double & pos_rad, double & vel_rad_s) = 0;
  // Batch operations for better performance and stability
  virtual bool set_positions_batch(const std::vector<int>& ids, const std::vector<double>& rads) = 0;
  // Optional motion profile configuration (applies to XL430; XL320 will no-op and return true)
  virtual bool set_profile_velocity(int id, int ticks) = 0;
  virtual bool set_profile_acceleration(int id, int ticks) = 0;
};

std::shared_ptr<DxlClient> create_dxl_client();

} // namespace newarm_hardware

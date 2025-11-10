#pragma once
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/visibility_control.h"

namespace newarm_hardware
{

struct StepperCommand
{
  double position_rad{0.0};
  double velocity_rpm{0.0};
  double acceleration{50.0};
  bool relative{false};
  bool sync{false};
};

class SocketCanClient;
class DxlClient;

class NewarmSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(NewarmSystemHardware)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  std::shared_ptr<SocketCanClient> can_client_;
  std::shared_ptr<DxlClient> dxl_client_;

  std::vector<double> positions_;
  std::vector<double> velocities_;
  std::vector<double> commands_;

  // mapping: joint index -> {type, id}
  struct JointInfo{ std::string type; int id; double gear_ratio{1.0}; };
  std::vector<JointInfo> joints_;

  // Keep track of Dynamixel IDs that have torque successfully enabled
  std::unordered_set<int> dxl_enabled_ids_;

  // helper: convert rad -> stepper protocol fields
  static void rad_to_stepper(double rad, uint8_t & dir, uint32_t & pulses, double pulses_per_rad);

  // send CAN command frames (fragment large payloads)
  void send_can_cmd(const std::vector<uint8_t> & cmd);

  // send sync broadcast to trigger simultaneous motion on steppers
  void send_sync_broadcast();

  // NEW: Read current absolute position from stepper motor
  std::optional<double> read_stepper_current_position(uint8_t motor_addr);

  // NEW: Smooth emergency stop using absolute position mode with zero pulses
  bool smooth_emergency_stop(uint8_t motor_addr, uint8_t acceleration = 20);

  // Configuration parameters (can be overridden via ros2_control hardware parameters)
  double pulses_per_rad_{200.0 * 16.0 / (2.0 * 3.141592653589793)}; // example: 200 PPR * microstep / 2pi
  double min_rpm_{1.0};
  double max_rpm_{3000.0};
  uint8_t stepper_accel_{100}; // driver-specific acceleration byte
  // NEW: Per-joint max RPM and acceleration settings (if empty, use global defaults)
  std::vector<double> joint_max_rpm_{}; // Per-joint max RPM override
  std::vector<uint8_t> joint_stepper_accel_{}; // Per-joint acceleration override
  uint32_t min_pulses_deadband_{2};
  bool stepper_sync_enabled_{false};
  bool stepper_absolute_mode_{false};
  bool invert_ra_flag_{false}; // Optional raF inversion for firmware variants
  // NEW: Use commanded trajectory derivative to compute stepper speed (RPM) instead of position error
  bool stepper_speed_from_cmd_{false};
  // NEW: Per-joint direction sign mapping (+1 normal, -1 inverted). Size equals number of joints.
  std::vector<int> joint_sign_{};

  // Sync gating configuration
  // Minimum period between two sync broadcasts (ms). <=0 disables period gating.
  int stepper_sync_min_period_ms_{20};
  // Minimum pulses change (or converted from angle) required to trigger a sync when period condition is met.
  uint32_t stepper_sync_min_pulses_{15};
  // Optional: if > 0, convert from rad to pulses per joint and take max(threshold_by_rad, stepper_sync_min_pulses_)
  double stepper_sync_min_rad_{-1.0};
  // Maximum period to force a sync even if magnitude threshold is not met (ms). <=0 disables.
  int stepper_sync_max_period_ms_{0};
   // NEW: Always send sync broadcast each write() cycle (bypass period/magnitude gating)
   bool stepper_sync_every_cycle_{false};

  // Cache last commanded pulses (per joint) to decide if targets changed (for cmd gating)
  std::vector<uint32_t> last_stepper_pulses_;
  // Cache last "synced" pulses (per joint) to decide whether to trigger broadcast by threshold
  std::vector<uint32_t> last_synced_pulses_;
  // Last time we sent a sync broadcast (for min-period gating)
  rclcpp::Time last_sync_time_;

  // Optional Dynamixel motion profile settings (XL430 only); negative => ignore
  int dxl_profile_velocity_tick_{-1};
  int dxl_profile_acceleration_tick_{-1};

  // --- Stepper motor absolute angle unwrapping (to avoid modulo-2pi jumps in feedback) ---
  // Raw motor angle at last read (radians in motor space, as decoded from CAN 0x36)
  std::vector<double> stepper_prev_motor_raw_;
  // Accumulated offset (+/- 2*pi*k) to reconstruct continuous motor angle
  std::vector<double> stepper_unwrap_offset_;
  // Flag indicates whether prev value has been initialized for each stepper joint
  std::vector<bool> stepper_has_prev_;

  // NEW: cache previous commanded joint positions to estimate desired velocity from trajectory
  std::vector<double> prev_commands_;

  // --- Startup velocity stabilization ---
  // Force sync broadcast every cycle during startup (ms, <=0 disables)
  int startup_force_sync_ms_{150};
  // Ramp up velocity during startup (ms, <=0 disables)
  int startup_velocity_ramp_ms_{100};
  // Time when current motion started (for startup stabilization)
  rclcpp::Time motion_start_time_;
  // Previous joint positions for velocity estimation
  std::vector<double> prev_positions_;
  // Previous dt for velocity estimation
  double prev_dt_{0.0};
  // Previous velocity estimates for filtering
  std::vector<double> prev_velocities_;

  // --- Command deadband for absolute mode ---
  // Minimum pulse change between consecutive absolute commands to actually send (to avoid tiny chattering)
  uint32_t absolute_cmd_deadband_pulses_{4};

  // --- RPM smoothing & slew rate limiting ---
  // Maximum allowed RPM change rate (RPM per second). Can be overridden via parameter "rpm_slew_rate_limit".
  double rpm_slew_rate_limit_{6000.0};
  // Cache previous motor RPM command per joint for smoothing/limiting
  std::vector<double> prev_rpms_;
  // Low-pass filter coefficient for RPM smoothing (0..1, higher = slower changes)
  double rpm_filter_alpha_{0.6};
  
  // NEW: Enhanced emergency smooth stop parameters
  bool enable_smooth_emergency_stop_{false}; // Default disabled to avoid micro-stops
  double emergency_stop_threshold_rad_{0.08}; // Threshold to trigger emergency stop (rad)
  uint8_t emergency_stop_acceleration_{35}; // Acceleration for emergency stop
};

} // namespace newarm_hardware







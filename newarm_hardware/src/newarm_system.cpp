#include "newarm_hardware/newarm_system.hpp"
#include "newarm_hardware/socketcan_client.hpp"
#include "newarm_hardware/dxl_client.hpp"
#include <cmath>
#include <chrono>
#include <unordered_map>
#include <algorithm>
#include <optional>
#include "pluginlib/class_list_macros.hpp"

namespace newarm_hardware
{

hardware_interface::CallbackReturn NewarmSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
    return hardware_interface::CallbackReturn::ERROR;

  joints_.resize(info_.joints.size());
  positions_.resize(info_.joints.size(), 0.0);
  velocities_.resize(info_.joints.size(), 0.0);
  commands_.resize(info_.joints.size(), 0.0);
  // 缓存脉冲初始化（用于同步广播节流），使用哨兵值强制首次发送
  last_stepper_pulses_.assign(info_.joints.size(), 0xFFFFFFFFu);
  // 同步参考脉冲初始化（用于阈值判断）
  last_synced_pulses_.assign(info_.joints.size(), 0xFFFFFFFFu);
  
  // 新增：步进电机角度展开（unwrap）缓存初始化
  stepper_prev_motor_raw_.assign(info_.joints.size(), 0.0);
  stepper_unwrap_offset_.assign(info_.joints.size(), 0.0);
  stepper_has_prev_.assign(info_.joints.size(), false);
  // 新增：缓存上一周期的指令位置（用于估计轨迹速度）
  prev_commands_.assign(info_.joints.size(), 0.0);
  // 新增：每关节方向映射（+1 正向，-1 反向），默认 +1
  joint_sign_.assign(info_.joints.size(), 1);
  
  // Optional parameters for tuning
  if (auto it = info_.hardware_parameters.find("pulses_per_rad"); it != info_.hardware_parameters.end())
  {
    try { pulses_per_rad_ = std::stod(it->second); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("min_rpm"); it != info_.hardware_parameters.end())
  {
    try { min_rpm_ = std::stod(it->second); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("max_rpm"); it != info_.hardware_parameters.end())
  {
    try { max_rpm_ = std::stod(it->second); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("stepper_accel"); it != info_.hardware_parameters.end())
  {
    try { stepper_accel_ = static_cast<uint8_t>(std::stoi(it->second)); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("min_pulses_deadband"); it != info_.hardware_parameters.end())
  {
    try { min_pulses_deadband_ = static_cast<uint32_t>(std::stoul(it->second)); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("stepper_sync_enabled"); it != info_.hardware_parameters.end())
  {
    stepper_sync_enabled_ = (it->second == "true" || it->second == "1");
  }
  if (auto it = info_.hardware_parameters.find("stepper_absolute_mode"); it != info_.hardware_parameters.end())
  {
    stepper_absolute_mode_ = (it->second == "true" || it->second == "1");
  }
  // 新增：可选 raF 适配参数（部分固件可能 0/1 定义相反）
  if (auto it = info_.hardware_parameters.find("invert_ra_flag"); it != info_.hardware_parameters.end())
  {
    invert_ra_flag_ = (it->second == "true" || it->second == "1");
  }
  // 新增：同步限流参数（最小周期、最小脉冲阈值、可选最小角度阈值）
  if (auto it = info_.hardware_parameters.find("stepper_sync_min_period_ms"); it != info_.hardware_parameters.end())
  {
    try { stepper_sync_min_period_ms_ = std::stoi(it->second); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("stepper_sync_min_pulses"); it != info_.hardware_parameters.end())
  {
    try { stepper_sync_min_pulses_ = static_cast<uint32_t>(std::stoul(it->second)); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("stepper_sync_min_rad"); it != info_.hardware_parameters.end())
  {
    try { stepper_sync_min_rad_ = std::stod(it->second); } catch (...) {}
  }
  // New: optional max period to force sync (ms)
  if (auto it = info_.hardware_parameters.find("stepper_sync_max_period_ms"); it != info_.hardware_parameters.end())
  {
    try { stepper_sync_max_period_ms_ = std::stoi(it->second); } catch (...) {}
  }
   if (auto it = info_.hardware_parameters.find("stepper_sync_every_cycle"); it != info_.hardware_parameters.end())
   {
     stepper_sync_every_cycle_ = (it->second == "true" || it->second == "1");
   }
  // Optional DXL profile settings (XL430)
  if (auto it = info_.hardware_parameters.find("dxl_profile_velocity_tick"); it != info_.hardware_parameters.end())
  {
    try { dxl_profile_velocity_tick_ = std::stoi(it->second); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("dxl_profile_acceleration_tick"); it != info_.hardware_parameters.end())
  {
    try { dxl_profile_acceleration_tick_ = std::stoi(it->second); } catch (...) {}
  }
  // NEW: whether to compute speed from commanded trajectory derivative
  if (auto it = info_.hardware_parameters.find("stepper_speed_from_cmd"); it != info_.hardware_parameters.end())
  {
    stepper_speed_from_cmd_ = (it->second == "true" || it->second == "1");
  }

  // NEW: startup velocity stabilization parameters
  if (auto it = info_.hardware_parameters.find("startup_force_sync_ms"); it != info_.hardware_parameters.end())
  {
    try { startup_force_sync_ms_ = std::stoi(it->second); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("startup_velocity_ramp_ms"); it != info_.hardware_parameters.end())
  {
    try { startup_velocity_ramp_ms_ = std::stoi(it->second); } catch (...) {}
  }
  // NEW: rpm slew rate limit parameter (RPM per second)
  if (auto it = info_.hardware_parameters.find("rpm_slew_rate_limit"); it != info_.hardware_parameters.end())
  {
    try { rpm_slew_rate_limit_ = std::stod(it->second); } catch (...) {}
  }
  // NEW: configurable low-pass filter alpha for RPM smoothing
  if (auto it = info_.hardware_parameters.find("rpm_filter_alpha"); it != info_.hardware_parameters.end())
  {
    try { rpm_filter_alpha_ = std::stod(it->second); } catch (...) {}
  }
  
  // NEW: Emergency smooth stop parameters
  if (auto it = info_.hardware_parameters.find("enable_smooth_emergency_stop"); it != info_.hardware_parameters.end())
  {
    enable_smooth_emergency_stop_ = (it->second == "true" || it->second == "1");
  }
  if (auto it = info_.hardware_parameters.find("emergency_stop_threshold_rad"); it != info_.hardware_parameters.end())
  {
    try { emergency_stop_threshold_rad_ = std::stod(it->second); } catch (...) {}
  }
  if (auto it = info_.hardware_parameters.find("emergency_stop_acceleration"); it != info_.hardware_parameters.end())
  {
    try { emergency_stop_acceleration_ = static_cast<uint8_t>(std::stoi(it->second)); } catch (...) {}
  }
   // NEW: absolute mode command deadband (pulses)
   if (auto it = info_.hardware_parameters.find("absolute_cmd_deadband_pulses"); it != info_.hardware_parameters.end())
   {
     try { absolute_cmd_deadband_pulses_ = static_cast<uint32_t>(std::stoul(it->second)); } catch (...) {}
   }
 
   // Initialize velocity estimation buffers
   prev_positions_.assign(info_.joints.size(), 0.0);
   prev_velocities_.assign(info_.joints.size(), 0.0);
   // Initialize previous RPM buffer for smoothing/limiting
   prev_rpms_.assign(info_.joints.size(), 0.0);
   
   // Initialize per-joint parameter vectors
   joint_max_rpm_.assign(info_.joints.size(), max_rpm_); // Default to global max_rpm
   joint_stepper_accel_.assign(info_.joints.size(), stepper_accel_); // Default to global stepper_accel

  // Parse joint mapping (joint_<N>_type, joint_<N>_id, optional joint_<N>_gear_ratio)
  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    std::string type_key = "joint_" + std::to_string(i + 1) + "_type";
    std::string id_key = "joint_" + std::to_string(i + 1) + "_id";
    std::string gr_key = "joint_" + std::to_string(i + 1) + "_gear_ratio";
    
    auto type_it = info_.hardware_parameters.find(type_key);
    auto id_it = info_.hardware_parameters.find(id_key);
    auto gr_it = info_.hardware_parameters.find(gr_key);
    
    if (type_it == info_.hardware_parameters.end() || id_it == info_.hardware_parameters.end())
    {
      RCLCPP_ERROR(rclcpp::get_logger("NewarmSystemHardware"), "Missing config for joint %zu", i);
      return hardware_interface::CallbackReturn::ERROR;
    }
    
    joints_[i].type = type_it->second;
    joints_[i].id = std::stoi(id_it->second);
    if (gr_it != info_.hardware_parameters.end())
    {
      try {
        double gr = std::stod(gr_it->second);
        if (gr < 0.0)
        {
          if (i >= joint_sign_.size()) joint_sign_.assign(info_.joints.size(), 1);
          joint_sign_[i] = -1;
          gr = std::abs(gr);
        }
        joints_[i].gear_ratio = gr;
      } catch (...) {}
    }
    // 可选：每关节方向覆盖（joint_<N>_sign，-1/1 或 "invert"）
    {
      std::string sign_key = "joint_" + std::to_string(i + 1) + "_sign";
      auto sign_it = info_.hardware_parameters.find(sign_key);
      if (sign_it != info_.hardware_parameters.end())
      {
        int s = 1;
        try { s = std::stoi(sign_it->second); } catch (...) { if (sign_it->second == std::string("invert")) s = -1; }
        if (i >= joint_sign_.size()) joint_sign_.assign(info_.joints.size(), 1);
        joint_sign_[i] = (s < 0 ? -1 : 1);
      }
    }
    
    // Parse per-joint max RPM and acceleration parameters
    {
      std::string max_rpm_key = "joint_" + std::to_string(i + 1) + "_max_rpm";
      auto max_rpm_it = info_.hardware_parameters.find(max_rpm_key);
      if (max_rpm_it != info_.hardware_parameters.end())
      {
        try {
          joint_max_rpm_[i] = std::stod(max_rpm_it->second);
          RCLCPP_INFO(rclcpp::get_logger("NewarmSystemHardware"), 
                      "Joint %zu: using custom max_rpm=%.1f", i, joint_max_rpm_[i]);
        } catch (...) {}
      }
      
      std::string accel_key = "joint_" + std::to_string(i + 1) + "_stepper_accel";
      auto accel_it = info_.hardware_parameters.find(accel_key);
      if (accel_it != info_.hardware_parameters.end())
      {
        try {
          joint_stepper_accel_[i] = static_cast<uint8_t>(std::stoi(accel_it->second));
          RCLCPP_INFO(rclcpp::get_logger("NewarmSystemHardware"), 
                      "Joint %zu: using custom stepper_accel=%d", i, joint_stepper_accel_[i]);
        } catch (...) {}
      }
    }
    
    RCLCPP_INFO(rclcpp::get_logger("NewarmSystemHardware"), 
                "Joint %zu: type=%s, id=%d, gear_ratio=%.6f", i, joints_[i].type.c_str(), joints_[i].id, joints_[i].gear_ratio);
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> NewarmSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &positions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocities_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> NewarmSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &commands_[i]));
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn NewarmSystemHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("NewarmSystemHardware"), "Activating hardware...");

  can_client_ = create_socketcan_client();
  auto can_interface = info_.hardware_parameters.find("can_interface");
  if (can_interface != info_.hardware_parameters.end())
  {
    if (!can_client_->open(can_interface->second))
    {
      RCLCPP_WARN(rclcpp::get_logger("NewarmSystemHardware"), "Failed to open CAN interface");
    }
  }

  dxl_client_ = create_dxl_client();
  auto dxl_port = info_.hardware_parameters.find("dynamixel_port");
  auto dxl_baud = info_.hardware_parameters.find("dynamixel_baudrate");
  if (dxl_port != info_.hardware_parameters.end() && dxl_baud != info_.hardware_parameters.end())
  {
    if (!dxl_client_->open(dxl_port->second, std::stoi(dxl_baud->second)))
    {
      RCLCPP_WARN(rclcpp::get_logger("NewarmSystemHardware"), "Failed to open Dynamixel port");
    }
    else
    {
      // Register DXL models according to user hardware: J4,J5=XL430, J6=XL320
      for (size_t i = 0; i < joints_.size(); ++i)
      {
        if (joints_[i].type == "dynamixel")
        {
          int joint_number = static_cast<int>(i) + 1; // 1-based
          DxlModel model = DxlModel::XL430; // default
          if (joint_number == 6)
            model = DxlModel::XL320;
          else if (joint_number == 4 || joint_number == 5)
            model = DxlModel::XL430;
          else
            RCLCPP_WARN(rclcpp::get_logger("NewarmSystemHardware"),
                        "Dynamixel joint %d not in {4,5,6}, defaulting to XL430 model", joint_number);

          dxl_client_->register_servo(joints_[i].id, model);

          // Configure motion profile if requested (applies to XL430; XL320 no-op)
          if (dxl_profile_acceleration_tick_ >= 0)
          {
            if (!dxl_client_->set_profile_acceleration(joints_[i].id, dxl_profile_acceleration_tick_))
            {
              RCLCPP_WARN(rclcpp::get_logger("NewarmSystemHardware"),
                          "Failed to set DXL profile acceleration for id %d (joint %d)", joints_[i].id, joint_number);
            }
          }
          if (dxl_profile_velocity_tick_ >= 0)
          {
            if (!dxl_client_->set_profile_velocity(joints_[i].id, dxl_profile_velocity_tick_))
            {
              RCLCPP_WARN(rclcpp::get_logger("NewarmSystemHardware"),
                          "Failed to set DXL profile velocity for id %d (joint %d)", joints_[i].id, joint_number);
            }
          }

          // Enable torque
          if (!dxl_client_->torque_enable(joints_[i].id, true))
          {
            RCLCPP_WARN(rclcpp::get_logger("NewarmSystemHardware"),
                        "Failed to enable torque for DXL id %d (joint %d)", joints_[i].id, joint_number);
          }
          else
          {
            dxl_enabled_ids_.insert(joints_[i].id);
          }
        }
      }
    }
  }

  // Initialize positions from commands
  for (std::size_t i = 0; i < positions_.size(); i++)
  {
    positions_[i] = commands_[i];
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn NewarmSystemHardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("NewarmSystemHardware"), "Deactivating hardware...");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type NewarmSystemHardware::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Simple per-call inbox to avoid dropping frames across joints
  std::vector<CanFrame> frame_inbox;
  
  // Read current states from hardware
  for (size_t i = 0; i < joints_.size(); ++i)
  {
    if (joints_[i].type == "dynamixel")
    {
      double pos, vel;
      if (dxl_client_ && dxl_enabled_ids_.count(joints_[i].id) && dxl_client_->get_state(joints_[i].id, pos, vel))
      {
        const int sgn = (i < joint_sign_.size() ? joint_sign_[i] : 1);
        positions_[i] = static_cast<double>(sgn) * pos;
        velocities_[i] = static_cast<double>(sgn) * vel;
      }
    }
    else if (joints_[i].type == "stepper")
    {
      // Real feedback via Emm_V5 Read System Params over CAN
      // S_CPOS (0x36): response dlc=7, data[0]=0x36, data[1]=sign(0:positive,1:negative), data[2..5]=uint32 pos_units (0..65535 => full turn)
      // S_VEL  (0x35): response dlc=5, data[0]=0x35, data[1]=sign(0:positive,1:negative), data[2..3]=uint16 vel_rpm
      if (!can_client_)
      {
        continue; // No CAN backend available
      }

      const uint8_t addr = static_cast<uint8_t>(joints_[i].id);
      // Send read requests: current position and velocity
      {
        std::vector<uint8_t> cmd_pos{addr, 0x36, 0x6B};
        send_can_cmd(cmd_pos);
        std::vector<uint8_t> cmd_vel{addr, 0x35, 0x6B};
        send_can_cmd(cmd_vel);
      }

      bool got_pos = false, got_vel = false;
      double motor_pos_rad = 0.0;
      double motor_vel_rads = 0.0;
      const int sgn = (i < joint_sign_.size() ? joint_sign_[i] : 1);
      auto try_process_frame = [&](const CanFrame & frame){
        uint8_t resp_addr = static_cast<uint8_t>((frame.can_id >> 8) & 0xFF);
        if (resp_addr != addr) return false; // not our motor
        if (frame.dlc < 1) return false;
        uint8_t opcode = frame.data[0];
        if (opcode == 0x36 && frame.dlc == 7 && !got_pos)
        {
          uint8_t sign = frame.data[1];
          uint32_t pos_units = (static_cast<uint32_t>(frame.data[2]) << 24) |
                               (static_cast<uint32_t>(frame.data[3]) << 16) |
                               (static_cast<uint32_t>(frame.data[4]) << 8)  |
                               (static_cast<uint32_t>(frame.data[5]) << 0);
          const double TWO_PI = 6.283185307179586;
          double angle_rad = static_cast<double>(pos_units) * TWO_PI / 65536.0;
          if (sign) angle_rad = -angle_rad;
          motor_pos_rad = angle_rad;
          got_pos = true;
          return true;
        }
        if (opcode == 0x35 && frame.dlc == 5 && !got_vel)
        {
          uint8_t sign = frame.data[1];
          uint16_t vel_rpm = (static_cast<uint16_t>(frame.data[2]) << 8) |
                             (static_cast<uint16_t>(frame.data[3]) << 0);
          const double TWO_PI = 6.283185307179586;
          double vel_rads = static_cast<double>(vel_rpm) * TWO_PI / 60.0;
          if (sign) vel_rads = -vel_rads;
          motor_vel_rads = vel_rads;
          got_vel = true;
          return true;
        }
        return false;
      };

      // Try to collect responses with a short bounded wait
      for (int attempt = 0; attempt < 6 && (!got_pos || !got_vel); ++attempt)
      {
        // First, check if inbox already has a frame for this addr
        bool used_from_inbox = false;
        for (auto it = frame_inbox.begin(); it != frame_inbox.end(); ++it)
        {
          if (try_process_frame(*it))
          {
            frame_inbox.erase(it);
            used_from_inbox = true;
            break;
          }
        }
        if (used_from_inbox) continue;

        auto fr = can_client_->receive(3); // ~3ms per poll
        if (!fr.has_value())
          continue;
        const auto & frame = *fr;
        if (!try_process_frame(frame))
        {
          // Not for this joint yet, keep it for later joints
          frame_inbox.push_back(frame);
        }
      }

      // Apply gear ratio to convert motor -> joint space
      const double gear = (joints_[i].gear_ratio <= 0.0 ? 1.0 : joints_[i].gear_ratio);
      if (got_pos)
      {
        // 角度展开：将驱动返回的单圈角度(及符号)展开为连续角度，避免跨越±pi时出现跳变
        const double TWO_PI = 6.283185307179586;
        double motor_raw = motor_pos_rad;
        if (i < stepper_has_prev_.size())
        {
          if (!stepper_has_prev_[i])
          {
            stepper_prev_motor_raw_[i] = motor_raw;
            stepper_unwrap_offset_[i] = 0.0;
            stepper_has_prev_[i] = true;
          }
          else
          {
            double delta = motor_raw - stepper_prev_motor_raw_[i];
            // 若发生跨圈跳变，按最近原则修正offset
            if (delta > 3.141592653589793)
              stepper_unwrap_offset_[i] -= TWO_PI;
            else if (delta < -3.141592653589793)
              stepper_unwrap_offset_[i] += TWO_PI;
            stepper_prev_motor_raw_[i] = motor_raw;
          }
          motor_raw += stepper_unwrap_offset_[i];
        }
        positions_[i] = static_cast<double>(sgn) * (motor_raw / gear);
      }
      if (got_vel)
      {
        velocities_[i] = static_cast<double>(sgn) * (motor_vel_rads / gear);
      }
      // If not received, keep previous values (avoid forcing to zero)
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type NewarmSystemHardware::write(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // 限制最小周期以避免速度估计不稳定
  const double dt = std::max(0.001, std::min(0.1, period.seconds()));
  const double TWO_PI = 6.283185307179586;

  // 禁用运动开始检测，避免重新设置motion_start_time_
  /*
  bool motion_started = false;
  if (prev_commands_.size() == commands_.size())
  {
    for (size_t i = 0; i < commands_.size(); ++i)
    {
      if (std::abs(commands_[i] - prev_commands_[i]) > 1e-6)
      {
        motion_started = true;
        motion_start_time_ = time;
        break;
      }
    }
  }
  */

  // Collect all Dynamixel commands for batch operation
  std::vector<int> dxl_ids;
  std::vector<double> dxl_commands;
  
  // 仅当任一步进电机目标更新时才触发同步广播
  bool stepper_targets_updated = false;
  // 相对模式下，本拍累计的脉冲数（用于阈值判断）
  uint64_t rel_pulses_this_cycle_sum = 0;

  // 关节同步机制：计算各关节的协调速度，确保同时到达目标位置
  std::vector<double> sync_speed_factors(joints_.size(), 1.0);
  double max_time_to_target = 0.0;
  
  // 第一遍：计算各关节到达目标所需的最大时间
  for (size_t i = 0; i < joints_.size(); ++i)
  {
    if (joints_[i].type == "stepper")
    {
      double target_rad = commands_[i];
      double delta_rad = target_rad - positions_[i];
      double distance_to_target = std::abs(delta_rad);
      
      if (distance_to_target > 1e-6) // 只考虑有显著运动的关节
      {
        // 估算该关节的基础速度（不考虑减速）
        double base_speed_rads = std::abs(delta_rad) / dt; // rad/s
        double estimated_time = distance_to_target / std::max(0.1, base_speed_rads);
        max_time_to_target = std::max(max_time_to_target, estimated_time);
      }
    }
  }
  
  // 第二遍：计算各关节的同步速度因子
  if (max_time_to_target > 1e-6)
  {
    for (size_t i = 0; i < joints_.size(); ++i)
    {
      if (joints_[i].type == "stepper")
      {
        double target_rad = commands_[i];
        double delta_rad = target_rad - positions_[i];
        double distance_to_target = std::abs(delta_rad);
        
        if (distance_to_target > 1e-6)
        {
          double base_speed_rads = std::abs(delta_rad) / dt;
          double joint_time = distance_to_target / std::max(0.1, base_speed_rads);
          
          // 计算同步因子：较快的关节需要减速以等待较慢的关节
          sync_speed_factors[i] = std::min(1.0, joint_time / max_time_to_target);
          
          // 避免过度减速，保持最小速度比例
          sync_speed_factors[i] = std::max(0.3, sync_speed_factors[i]);
        }
      }
    }
  }

  // Send commands to hardware
  for (size_t i = 0; i < joints_.size(); ++i)
  {
    if (joints_[i].type == "dynamixel")
    {
      if (dxl_client_ && dxl_enabled_ids_.count(joints_[i].id))
      {
        dxl_ids.push_back(joints_[i].id);
        const int sgn = (i < joint_sign_.size() ? joint_sign_[i] : 1);
        dxl_commands.push_back(static_cast<double>(sgn) * commands_[i]);
      }
    }
    else if (joints_[i].type == "stepper")
    {
      const double gear = joints_[i].gear_ratio <= 0.0 ? 1.0 : joints_[i].gear_ratio;

      // Determine target based on mode (joint-space radians)
      double target_rad = commands_[i];
      double delta_rad = target_rad - positions_[i];

      // Convert joint radians to motor pulses (apply gear ratio and joint sign)
      uint8_t dir; uint32_t pulses; 
      const int sgn = (i < joint_sign_.size() ? joint_sign_[i] : 1);
      double rad_motor = (stepper_absolute_mode_ ? target_rad : delta_rad) * static_cast<double>(sgn);
      rad_to_stepper(rad_motor, dir, pulses, pulses_per_rad_ * gear);

      // 在相对模式下的死区过滤（减少总线负载）
      if (!stepper_absolute_mode_ && pulses < min_pulses_deadband_)
      {
        continue;
      }

      // 绝对模式下的指令死区判断，避免微小变化导致抖动
       if (stepper_absolute_mode_)
       {
         if (i < last_stepper_pulses_.size() && pulses == last_stepper_pulses_[i])
         {
           // 目标脉冲未变化，跳过
           continue;
         }
         if (i < last_stepper_pulses_.size())
         {
           uint32_t diff = (pulses > last_stepper_pulses_[i]) ? (pulses - last_stepper_pulses_[i]) : (last_stepper_pulses_[i] - pulses);
           if (diff < absolute_cmd_deadband_pulses_)
           {
             // 跳过过小变化，等待更明确的目标，抑制启动期"细碎"追随动作
             continue;
           }
         }
       }

      // NEW: Enhanced emergency smooth stop detection
      // Check if we need to trigger emergency smooth stop
      if (enable_smooth_emergency_stop_ && stepper_absolute_mode_)
      {
        double position_change = std::abs(delta_rad);
        double current_velocity = (i < velocities_.size()) ? std::abs(velocities_[i]) : 0.0;
        
        // Enhanced trigger conditions for better stopping performance
        bool high_velocity_stop = (current_velocity > 0.8 && position_change < emergency_stop_threshold_rad_);
        bool precision_stop = (position_change < emergency_stop_threshold_rad_ * 0.6 && current_velocity > 0.6);
        bool rapid_deceleration = (position_change < emergency_stop_threshold_rad_ * 1.2 && current_velocity > 2.0);
        bool fine_positioning = (position_change < emergency_stop_threshold_rad_ * 0.4);
        
        if (high_velocity_stop || rapid_deceleration || (precision_stop && fine_positioning))
        {
          // Use enhanced smooth emergency stop method
          uint8_t motor_addr = static_cast<uint8_t>(joints_[i].id);
          // Use higher acceleration for better stopping performance
          uint8_t stop_acceleration = std::max(emergency_stop_acceleration_, static_cast<uint8_t>(30));
          if (smooth_emergency_stop(motor_addr, stop_acceleration))
          {
            RCLCPP_DEBUG(rclcpp::get_logger("NewarmSystemHardware"), 
                        "Applied enhanced smooth stop to joint %zu (motor %d), pos_change=%.4f, velocity=%.4f", 
                        i, static_cast<int>(motor_addr), position_change, current_velocity);
            continue; // Skip normal control for this joint
          }
        }
      }
      // 速度估算（RPM）与起步爬升
      double rpm_joint;
      if (stepper_speed_from_cmd_)
      {
        // 使用轨迹指令导数估计期望关节速度（rad/s）

         double cmd_vel;
         if (prev_commands_.size() == commands_.size() && prev_dt_ > 1e-6)
         {
           // 使用适度的速度平滑，避免过度敏感导致抖动
         const double raw_vel = (commands_[i] - prev_commands_[i]) / prev_dt_;
         if (i < prev_velocities_.size())
         {
           const double prev_v = prev_velocities_[i];
           cmd_vel = 0.6 * prev_v + 0.4 * raw_vel; // 适度平滑，保持响应性
           prev_velocities_[i] = cmd_vel;
         }
         else
         {
           cmd_vel = raw_vel;
         }
         }
         else
         {
           // 首拍使用位置差分
           cmd_vel = delta_rad / dt;
         }
         rpm_joint = std::abs(cmd_vel) * 60.0 / TWO_PI; // joint rad/s -> RPM

         // 彻底禁用启动速度爬升算法，直接使用目标速度
         // 注释掉原有的启动爬升逻辑，避免低速抖动
         /*
         if (startup_velocity_ramp_ms_ > 0 && motion_start_time_.nanoseconds() != 0)
         {
           double elapsed_ms = (time - motion_start_time_).seconds() * 1000.0;
           if (elapsed_ms < startup_velocity_ramp_ms_)
           {
             double ramp_ratio = std::pow(elapsed_ms / startup_velocity_ramp_ms_, 2);
             rpm_joint = rpm_joint * (0.2 + 0.8 * ramp_ratio);
           }
         }
         */
      }
      else
      {
        // 兼容旧逻辑：用当前位置误差估算速度
        rpm_joint = std::abs(delta_rad) / dt * 60.0 / TWO_PI; // joint rad/s -> RPM
      }



      double rpm = rpm_joint * gear; // motor RPM
      // 彻底移除min_rpm强制限制，允许真正的低速运行
      // if (rpm < min_rpm_) rpm = min_rpm_;
      // 使用每关节独立的最大RPM限制
      double joint_max_rpm = (i < joint_max_rpm_.size()) ? joint_max_rpm_[i] : max_rpm_;
      if (rpm > joint_max_rpm) rpm = joint_max_rpm;
      // 基本RPM平滑处理
      if (i >= prev_rpms_.size()) prev_rpms_.assign(joints_.size(), 0.0);
      double prev_rpm = prev_rpms_[i];
      if (prev_rpm <= 1e-6) prev_rpm = rpm; // 第一次不限制

      // 先进行斜率限制（基于周期，单位：RPM/s）
      const double dt_sec = period.seconds();
      if (dt_sec > 0.0 && rpm_slew_rate_limit_ > 0.0)
      {
        const double max_delta = rpm_slew_rate_limit_ * dt_sec;
        const double delta = rpm - prev_rpm;
        if (delta > max_delta)      rpm = prev_rpm + max_delta;
        else if (delta < -max_delta) rpm = prev_rpm - max_delta;
      }
      
      // 一阶低通滤波（alpha 越大越平滑，响应越慢）
      const double smooth_factor = std::clamp(rpm_filter_alpha_, 0.0, 0.99);
      rpm = smooth_factor * prev_rpm + (1.0 - smooth_factor) * rpm;
      
      // 应用关节同步速度因子，确保各关节协调运动
      if (i < sync_speed_factors.size())
      {
        rpm *= sync_speed_factors[i];
      }
      
      prev_rpms_[i] = rpm;
       uint16_t rpm_u16 = static_cast<uint16_t>(rpm);

       // Build Emm_V5 position control frame
       std::vector<uint8_t> cmd(13);
      cmd[0] = joints_[i].id;               // address
      cmd[1] = 0xFD;                         // POS control
      cmd[2] = dir;                          // direction (0=CW, non-zero=CCW)
      cmd[3] = static_cast<uint8_t>((rpm_u16 >> 8) & 0xFF); // speed H
      cmd[4] = static_cast<uint8_t>(rpm_u16 & 0xFF);        // speed L
      // 使用每关节独立的加速度参数
      uint8_t joint_accel = (i < joint_stepper_accel_.size()) ? joint_stepper_accel_[i] : stepper_accel_;
      cmd[5] = joint_accel;               // acceleration 0..255 (0=direct)
      cmd[6] = static_cast<uint8_t>((pulses >> 24) & 0xFF); // clk bit24-31
      cmd[7] = static_cast<uint8_t>((pulses >> 16) & 0xFF); // clk bit16-23
      cmd[8] = static_cast<uint8_t>((pulses >> 8) & 0xFF);  // clk bit8-15
      cmd[9] = static_cast<uint8_t>(pulses & 0xFF);         // clk bit0-7
      // raF: 1=absolute,0=relative（可选反转以适配不同固件）
      uint8_t raF = stepper_absolute_mode_ ? 1 : 0;
      if (invert_ra_flag_) raF = raF ? 0 : 1;
      cmd[10] = raF;
      cmd[11] = stepper_sync_enabled_ ? 1 : 0;              // sync flag
      cmd[12] = 0x6B;                        // checksum per protocol

      send_can_cmd(cmd);

      // 若成功下发了步进目标，则标记将需要一次同步广播
      stepper_targets_updated = stepper_targets_updated || stepper_sync_enabled_;

      // 相对模式累计本拍脉冲数（用于同步阈值判断）
      if (!stepper_absolute_mode_)
      {
        rel_pulses_this_cycle_sum += pulses;
      }

      // 更新内部跟踪与缓存
      if (stepper_absolute_mode_)
      {
        // 不再在绝对模式下直接把positions_设为目标，等待read()的真实反馈更新，避免控制器误判已到位
        if (i >= last_stepper_pulses_.size()) last_stepper_pulses_.resize(joints_.size(), 0u);
        last_stepper_pulses_[i] = pulses;
      }
      else
      {
        const double motor_sign = (dir ? -1.0 : 1.0);
        const double s_double = (i < joint_sign_.size() ? (joint_sign_[i] >= 0 ? 1.0 : -1.0) : 1.0);
        positions_[i] += s_double * motor_sign * (static_cast<double>(pulses) / (pulses_per_rad_ * gear));
      }
    }
  }

  // 在本周期结束时，缓存本次指令位置用于下一周期速度估计
  if (prev_commands_.size() == commands_.size())
  {
    prev_commands_ = commands_;
    prev_dt_ = dt;
  }

  // Batch send dynamixel goals for smoother update
  if (dxl_client_ && !dxl_ids.empty())
  {
    dxl_client_->set_positions_batch(dxl_ids, dxl_commands);
  }

  // 仅当目标更新时触发同步广播（叠加最小周期 + 最小脉冲/角度阈值）
  if (stepper_sync_enabled_ && stepper_targets_updated)
   if (stepper_sync_enabled_ && stepper_targets_updated)
   {
     // 如果开启每周期同步，直接发同步广播（用于定位“分段同步”导致的抖动）
     if (stepper_sync_every_cycle_)
     {
       send_sync_broadcast();
       last_sync_time_ = time;
       // 更新“已同步脉冲”参考
       if (stepper_absolute_mode_)
       {
         if (last_synced_pulses_.size() < joints_.size()) last_synced_pulses_.assign(joints_.size(), 0xFFFFFFFFu);
         for (size_t i = 0; i < joints_.size(); ++i)
         {
           if (joints_[i].type != "stepper") continue;
           last_synced_pulses_[i] = (i < last_stepper_pulses_.size() ? last_stepper_pulses_[i] : 0xFFFFFFFFu);
         }
       }
       return hardware_interface::return_type::OK;
     }
    bool period_ok = true;
    if (stepper_sync_min_period_ms_ > 0)
    {
      if (last_sync_time_.nanoseconds() != 0)
      {
        double elapsed_ms = (time - last_sync_time_).seconds() * 1000.0;
        period_ok = elapsed_ms >= static_cast<double>(stepper_sync_min_period_ms_);
      }
      else
      {
        period_ok = true; // 第一次允许立即同步
      }
    }

    // 彻底禁用起步阶段强制同步，避免启动抖动
    bool force_sync = false;
    /*
    if (startup_force_sync_ms_ > 0 && motion_start_time_.nanoseconds() != 0)
    {
      double elapsed_ms = (time - motion_start_time_).seconds() * 1000.0;
      if (elapsed_ms < startup_force_sync_ms_)
      {
        force_sync = true;
      }
    }
    */
    // 超过最大周期也强制同步
    if (!force_sync && stepper_sync_max_period_ms_ > 0 && last_sync_time_.nanoseconds() != 0)
    {
      double elapsed_ms = (time - last_sync_time_).seconds() * 1000.0;
      force_sync = elapsed_ms >= static_cast<double>(stepper_sync_max_period_ms_);
    }

    bool magnitude_ok = true;
    if (stepper_absolute_mode_)
    {
      magnitude_ok = false;
      if (last_synced_pulses_.size() < joints_.size()) last_synced_pulses_.assign(joints_.size(), 0xFFFFFFFFu);

      for (size_t i = 0; i < joints_.size(); ++i)
      {
        if (joints_[i].type != "stepper") continue;

        uint32_t cur = (i < last_stepper_pulses_.size() ? last_stepper_pulses_[i] : 0xFFFFFFFFu);
        uint32_t prev = last_synced_pulses_[i];

        // 若尚未同步过且已有有效目标，则允许触发
        if (prev == 0xFFFFFFFFu)
        {
          if (cur != 0xFFFFFFFFu)
          {
            magnitude_ok = true;
            break;
          }
          else
          {
            continue;
          }
        }

        uint32_t delta = (cur > prev) ? (cur - prev) : (prev - cur);
        uint32_t joint_thr = stepper_sync_min_pulses_;
        if (stepper_sync_min_rad_ > 0.0)
        {
          const double gear = joints_[i].gear_ratio <= 0.0 ? 1.0 : joints_[i].gear_ratio;
          uint32_t from_rad = static_cast<uint32_t>(std::llround(std::abs(stepper_sync_min_rad_) * pulses_per_rad_ * gear));
          if (from_rad > joint_thr) joint_thr = from_rad;
        }
        if (delta >= joint_thr)
        {
          magnitude_ok = true;
          break;
        }
      }
    }
    else
    {
      // 相对模式：本拍累计脉冲超过阈值才触发
      magnitude_ok = rel_pulses_this_cycle_sum >= static_cast<uint64_t>(stepper_sync_min_pulses_);
    }

    if ((period_ok && magnitude_ok) || force_sync)
    {
      // Debug (throttled) why we are syncing
      static rclcpp::Clock throttle_clock(RCL_SYSTEM_TIME);
      double elapsed_ms_all = (last_sync_time_.nanoseconds() == 0) ? -1.0 : (time - last_sync_time_).seconds() * 1000.0;
      RCLCPP_DEBUG_THROTTLE(rclcpp::get_logger("NewarmSystemHardware"), throttle_clock, 2000,
                            "Sync broadcast: period_ok=%d magnitude_ok=%d force_sync=%d elapsed_ms=%.1f",
                            static_cast<int>(period_ok), static_cast<int>(magnitude_ok), static_cast<int>(force_sync), elapsed_ms_all);

      send_sync_broadcast();
      last_sync_time_ = time;

      // 绝对模式：广播后将"已同步脉冲"更新为当前指令脉冲
      if (stepper_absolute_mode_)
      {
        if (last_synced_pulses_.size() < joints_.size()) last_synced_pulses_.assign(joints_.size(), 0xFFFFFFFFu);
        for (size_t i = 0; i < joints_.size(); ++i)
        {
          if (joints_[i].type != "stepper") continue;
          last_synced_pulses_[i] = (i < last_stepper_pulses_.size() ? last_stepper_pulses_[i] : 0xFFFFFFFFu);
        }
      }
    }
  }

  return hardware_interface::return_type::OK;
}

void NewarmSystemHardware::rad_to_stepper(double rad, uint8_t & dir, uint32_t & pulses, double pulses_per_rad)
{
  dir = (rad >= 0.0) ? 0x00 : 0x01; // 0: CW/forward, 1: CCW/reverse (depends on driver convention)
  pulses = static_cast<uint32_t>(std::llround(std::abs(rad) * pulses_per_rad));
}

void NewarmSystemHardware::send_can_cmd(const std::vector<uint8_t> & cmd)
{
  if (!can_client_ || cmd.size() < 2) return;

  uint8_t addr = cmd[0];
  size_t data_len = cmd.size() - 2;  // exclude addr and checksum
  size_t i = 0; uint8_t pack_num = 0;

  while (i < data_len)
  {
    CanFrame frame{};
    frame.can_id = (static_cast<uint32_t>(addr) << 8) | pack_num; // addr in high byte, pack index in low byte
    frame.is_extended = true;

    // First data byte is command code
    frame.data[0] = cmd[1];

    size_t remaining = data_len - i;
    size_t chunk_size = std::min(remaining, static_cast<size_t>(7));

    for (size_t j = 0; j < chunk_size; ++j)
    {
      frame.data[j + 1] = cmd[i + j + 2]; // skip addr + cmd bytes
    }

    frame.dlc = static_cast<uint8_t>(chunk_size + 1);
    can_client_->send(frame);

    i += chunk_size;
    ++pack_num;
  }
}

void NewarmSystemHardware::send_sync_broadcast()
{
  if (!can_client_) return;
  // Build sync broadcast frame content and reuse send_can_cmd() for packing
  std::vector<uint8_t> cmd(4);
  cmd[0] = 0x00; // broadcast address
  cmd[1] = 0xFF; // sync command
  cmd[2] = 0x66; // sync sub-command
  cmd[3] = 0x6B; // checksum (per device protocol)
  send_can_cmd(cmd);
}

std::optional<double> NewarmSystemHardware::read_stepper_current_position(uint8_t motor_addr)
{
  if (!can_client_) return std::nullopt;
  
  // Send 0x36 command to read current absolute position
  std::vector<uint8_t> cmd_pos{motor_addr, 0x36, 0x6B};
  send_can_cmd(cmd_pos);
  
  // Wait for response with timeout
  for (int attempt = 0; attempt < 10; ++attempt)
  {
    auto frame_opt = can_client_->receive(30); // 30ms timeout per attempt
    if (!frame_opt.has_value()) continue;
    
    const auto & frame = *frame_opt;
    uint8_t resp_addr = static_cast<uint8_t>((frame.can_id >> 8) & 0xFF);
    if (resp_addr != motor_addr) continue; // not our motor
    if (frame.dlc < 7) continue; // invalid response length
    
    uint8_t opcode = frame.data[0];
    if (opcode == 0x36) // position response
    {
      uint8_t sign = frame.data[1];
      uint32_t pos_units = (static_cast<uint32_t>(frame.data[2]) << 24) |
                           (static_cast<uint32_t>(frame.data[3]) << 16) |
                           (static_cast<uint32_t>(frame.data[4]) << 8)  |
                           (static_cast<uint32_t>(frame.data[5]) << 0);
      
      const double TWO_PI = 6.283185307179586;
      double angle_rad = static_cast<double>(pos_units) * TWO_PI / 65536.0;
      if (sign) angle_rad = -angle_rad;
      
      return angle_rad;
    }
  }
  
  return std::nullopt; // timeout or no valid response
}

bool NewarmSystemHardware::smooth_emergency_stop(uint8_t motor_addr, uint8_t acceleration)
{
  if (!can_client_) return false;
  
  // Step 1: Read current absolute position
  auto current_pos = read_stepper_current_position(motor_addr);
  if (!current_pos.has_value())
  {
    RCLCPP_ERROR(rclcpp::get_logger("NewarmSystemHardware"), 
                 "Failed to read current position for motor %d", static_cast<int>(motor_addr));
    return false;
  }
  
  RCLCPP_INFO(rclcpp::get_logger("NewarmSystemHardware"), 
              "Motor %d current position: %.4f rad", static_cast<int>(motor_addr), *current_pos);
  
  // Step 2: Send absolute position command with zero pulses (stay at current position)
  // This will cause the motor to smoothly decelerate to the current position
  std::vector<uint8_t> cmd(13);
  cmd[0] = motor_addr;                    // address
  cmd[1] = 0xFD;                         // position control command
  cmd[2] = 0x00;                         // direction (doesn't matter for zero pulses)
  cmd[3] = 0x02;                         // speed H (700 RPM = 0x02BC)
  cmd[4] = 0xBC;                         // speed L
  cmd[5] = acceleration;                 // acceleration (20 = 0x14 as suggested)
  cmd[6] = 0x00;                         // pulses bit24-31 (zero pulses)
  cmd[7] = 0x00;                         // pulses bit16-23
  cmd[8] = 0x00;                         // pulses bit8-15
  cmd[9] = 0x00;                         // pulses bit0-7
  cmd[10] = 0x01;                        // absolute mode flag
  cmd[11] = 0x00;                        // sync flag (no sync for emergency stop)
  cmd[12] = 0x6B;                        // checksum
  
  send_can_cmd(cmd);
  
  RCLCPP_INFO(rclcpp::get_logger("NewarmSystemHardware"), 
              "Smooth emergency stop command sent to motor %d with acceleration %d", 
              static_cast<int>(motor_addr), static_cast<int>(acceleration));
  
  return true;
}

} // namespace newarm_hardware

PLUGINLIB_EXPORT_CLASS(newarm_hardware::NewarmSystemHardware, hardware_interface::SystemInterface)









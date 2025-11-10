#include <cmath>
#include <cstdint>
#include <vector>
#include <string>
#include <iostream>
#include <thread>
#include <chrono>
#include <optional>
#include <functional>
#include <iomanip>
#include <mutex>
#include <atomic>
#include <deque>
#include <sstream>
#include <algorithm>
#include "newarm_hardware/socketcan_client.hpp"

using namespace std::chrono_literals;
using newarm_hardware::CanFrame;
using newarm_hardware::SocketCanClient;
using newarm_hardware::create_socketcan_client;

// 全局互斥锁保护CAN总线操作
std::mutex can_mutex;
// 新增：全局收件箱，将非本线程期望的报文暂存，避免被误吞
static std::mutex inbox_mutex;
static std::deque<newarm_hardware::CanFrame> frame_inbox;
static constexpr size_t kInboxMaxSize = 256;
static std::atomic<uint32_t> g_resp_timeout_ms{300};

// 辅助函数声明
static int to_ms(std::chrono::milliseconds duration);
static bool emm_send_cmd(SocketCanClient& client, const std::vector<uint8_t>& cmd);
static std::optional<std::vector<uint8_t>> emm_receive_response(
    SocketCanClient& client,
    uint8_t expected_addr,
    uint8_t expected_cmd,
    std::chrono::milliseconds timeout);
static std::optional<uint16_t> read_phase_current(SocketCanClient& client, uint8_t addr);
static std::optional<uint8_t> read_status_flags(SocketCanClient& client, uint8_t addr);
static std::vector<uint8_t> build_en_control(uint8_t addr, bool enable, bool sync_flag);
static std::vector<uint8_t> build_vel_ctrl(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc, bool sync_flag);
static std::vector<uint8_t> build_pos_ctrl(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc,
                                          uint32_t pulses, bool relative, bool sync_flag);
static std::vector<uint8_t> build_emergency_stop(uint8_t addr, bool sync_flag);
static std::vector<uint8_t> build_reset_curpos_to_zero(uint8_t addr);

// 辅助函数实现
static int to_ms(std::chrono::milliseconds duration) {
    return static_cast<int>(duration.count());
}

static bool emm_send_cmd(SocketCanClient& client, const std::vector<uint8_t>& cmd) {
    std::lock_guard<std::mutex> lock(can_mutex);
    if (cmd.size() < 3) return false;
    const uint8_t addr = cmd[0];
    const uint8_t cmd_code = cmd[1];
    const size_t j = cmd.size() - 2;
    size_t i = 0; uint8_t pack_num = 0;

    while (i < j) {
        CanFrame f{};
        f.can_id = (static_cast<uint32_t>(addr) << 8) | static_cast<uint32_t>(pack_num);
        f.is_extended = true;
        f.data[0] = cmd_code;

        const size_t remaining = j - i;
        const uint8_t chunk = static_cast<uint8_t>(remaining < 8 ? remaining : 7);
        for (uint8_t l = 0; l < chunk; ++l) {
            f.data[1 + l] = cmd[i + 2];
            ++i;
        }

        f.dlc = chunk + 1;
        if (!client.send(f)) return false;
        ++pack_num;
    }
    return true;
}

static std::optional<std::vector<uint8_t>> emm_receive_response(
    SocketCanClient& client,
    uint8_t expected_addr,
    uint8_t expected_cmd,
    std::chrono::milliseconds timeout) {
    auto make_response = [](const CanFrame& frame) {
        std::vector<uint8_t> response;
        response.reserve(frame.dlc + 1);
        response.push_back(static_cast<uint8_t>((frame.can_id >> 8) & 0xFF));
        for (uint8_t i = 0; i < frame.dlc; ++i) {
            response.push_back(frame.data[i]);
        }
        return response;
    };

    auto start = std::chrono::steady_clock::now();

    // 先在收件箱中查找是否已有目标报文
    {
        std::lock_guard<std::mutex> lock(inbox_mutex);
        for (auto it = frame_inbox.begin(); it != frame_inbox.end(); ++it) {
            uint8_t resp_addr = static_cast<uint8_t>(((it->can_id) >> 8) & 0xFF);
            if (resp_addr == expected_addr && it->dlc > 0 && it->data[0] == expected_cmd) {
                CanFrame frame = *it;
                frame_inbox.erase(it);
                return make_response(frame);
            }
        }
    }

    while (std::chrono::steady_clock::now() - start < timeout) {
        // 循环内再次检查收件箱，防止目标帧已被其他线程缓存而本线程错过
        {
            std::lock_guard<std::mutex> lock(inbox_mutex);
            for (auto it = frame_inbox.begin(); it != frame_inbox.end(); ++it) {
                uint8_t resp_addr = static_cast<uint8_t>(((it->can_id) >> 8) & 0xFF);
                if (resp_addr == expected_addr && it->dlc > 0 && it->data[0] == expected_cmd) {
                    CanFrame frame = *it;
                    frame_inbox.erase(it);
                    return make_response(frame);
                }
            }
        }

        std::optional<CanFrame> frame_opt;
        {
            std::lock_guard<std::mutex> lock(can_mutex);
            frame_opt = client.receive(to_ms(10ms));
        }

        if (frame_opt) {
            CanFrame frame = *frame_opt;
            uint8_t resp_addr = static_cast<uint8_t>((frame.can_id >> 8) & 0xFF);
            if (resp_addr == expected_addr && frame.dlc > 0 && frame.data[0] == expected_cmd) {
                return make_response(frame);
            } else {
                // 非本线程需要的报文放入收件箱，供其他线程检索
                std::lock_guard<std::mutex> lock(inbox_mutex);
                if (frame_inbox.size() >= kInboxMaxSize) {
                    frame_inbox.pop_front();
                }
                frame_inbox.push_back(frame);
            }
        }
        std::this_thread::sleep_for(1ms);
    }
    return std::nullopt;
}

static std::optional<uint16_t> read_phase_current(SocketCanClient& client, uint8_t addr) {
    std::vector<uint8_t> cmd{ addr, 0x27, 0x6B };
    if (!emm_send_cmd(client, cmd)) return std::nullopt;

    auto response = emm_receive_response(client, addr, 0x27, std::chrono::milliseconds(g_resp_timeout_ms.load()));
    if (!response || response->size() < 4) return std::nullopt;

    return static_cast<uint16_t>(((*response)[2] << 8) | (*response)[3]);
}

static std::optional<uint8_t> read_status_flags(SocketCanClient& client, uint8_t addr) {
    std::vector<uint8_t> cmd{ addr, 0x3A, 0x6B };
    if (!emm_send_cmd(client, cmd)) return std::nullopt;

    auto response = emm_receive_response(client, addr, 0x3A, std::chrono::milliseconds(g_resp_timeout_ms.load()));
    if (!response || response->size() < 3) return std::nullopt;

    return (*response)[2];
}

static std::vector<uint8_t> build_en_control(uint8_t addr, bool enable, bool sync_flag) {
    return { addr, 0xF3, 0xAB, static_cast<uint8_t>(enable), static_cast<uint8_t>(sync_flag), 0x6B };
}

static std::vector<uint8_t> build_vel_ctrl(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc, bool sync_flag) {
    return { addr, 0xF6, dir,
            static_cast<uint8_t>(rpm >> 8), static_cast<uint8_t>(rpm & 0xFF),
            acc, static_cast<uint8_t>(sync_flag), 0x6B };
}

static std::vector<uint8_t> build_pos_ctrl(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc,
    uint32_t pulses, bool relative, bool sync_flag) {
    return { addr, 0xFD, dir,
            static_cast<uint8_t>(rpm >> 8), static_cast<uint8_t>(rpm & 0xFF),
            acc,
            static_cast<uint8_t>(pulses >> 24), static_cast<uint8_t>((pulses >> 16) & 0xFF),
            static_cast<uint8_t>((pulses >> 8) & 0xFF), static_cast<uint8_t>(pulses & 0xFF),
            static_cast<uint8_t>(relative ? 0 : 1), static_cast<uint8_t>(sync_flag), 0x6B };
}

static std::vector<uint8_t> build_emergency_stop(uint8_t addr, bool sync_flag) {
    return { addr, 0xFE, 0x98, static_cast<uint8_t>(sync_flag), 0x6B };
}

static std::vector<uint8_t> build_reset_curpos_to_zero(uint8_t addr) {
    return { addr, 0x0A, 0x6D, 0x6B };
}

// 电机配置结构体
struct MotorConfig {
    uint8_t addr;
    uint16_t init_rpm;
    uint16_t reverse_rpm;
    uint8_t acc;
    double reverse_angle;
    uint16_t collision_ma;
    uint32_t timeout_ms;
    uint16_t microsteps;
    uint8_t init_dir; // 0: CW, 1: CCW
};

// 电机回零任务函数
void motor_homing_task(SocketCanClient* client, const MotorConfig& config, std::atomic<bool>& success_flag) {
    // 轻微错相，减少总线冲突
    std::this_thread::sleep_for(std::chrono::milliseconds(20 * (config.addr % 5)));
    // 1. 使能电机
    if (!emm_send_cmd(*client, build_en_control(config.addr, true, false))) {
        std::cerr << "电机" << static_cast<int>(config.addr) << "使能命令发送失败\n";
        return;
    }
    std::this_thread::sleep_for(100ms);

    // 2. 启动初始旋转
    std::cout << "电机" << static_cast<int>(config.addr) << "开始旋转(方向: " 
              << (config.init_dir ? "CCW" : "CW") << ", 速度: " << config.init_rpm << " RPM)\n";
    if (!emm_send_cmd(*client, build_vel_ctrl(config.addr, config.init_dir, config.init_rpm, config.acc, false))) {
        std::cerr << "电机" << static_cast<int>(config.addr) << "旋转命令发送失败\n";
        return;
    }

    // 3. 碰撞检测
    std::cout << "电机" << static_cast<int>(config.addr) << "碰撞检测中(阈值: " << config.collision_ma << " mA)...\n";
    auto start_time = std::chrono::steady_clock::now();
    bool collision_detected = false;

    while (std::chrono::steady_clock::now() - start_time < std::chrono::milliseconds(config.timeout_ms)) {
        auto current = read_phase_current(*client, config.addr);
        if (!current) {
            std::cerr << "电机" << static_cast<int>(config.addr) << "电流读取失败\n";
            continue;
        }
        std::cout << "电机" << static_cast<int>(config.addr) << "实时电流: " << *current << " mA\r" << std::flush;

        if (*current >= config.collision_ma) {
            std::cout << "\n电机" << static_cast<int>(config.addr) << "碰撞点检测成功(" << *current << " mA)\n";
            collision_detected = true;
            break;
        }
        std::this_thread::sleep_for(50ms);
    }

    // 4. 紧急停止
    std::cout << "电机" << static_cast<int>(config.addr) << "紧急停止...\n";
    if (!emm_send_cmd(*client, build_emergency_stop(config.addr, false))) {
        std::cerr << "电机" << static_cast<int>(config.addr) << "急停命令发送失败\n";
        return;
    }
    std::this_thread::sleep_for(100ms);

    if (!collision_detected) {
        std::cerr << "电机" << static_cast<int>(config.addr) << "错误: 未检测到碰撞\n";
        return;
    }

    // 5. 计算反向旋转脉冲数
    const uint32_t steps_per_rev = 200 * config.microsteps;
    const uint32_t pulses = static_cast<uint32_t>(std::round(fabs(config.reverse_angle) / 360.0 * steps_per_rev));
    uint8_t reverse_dir = (config.reverse_angle >= 0) ? 0 : 1;
    std::cout << "电机" << static_cast<int>(config.addr) << "准备反向旋转: " << config.reverse_angle << "° ("
        << pulses << " 脉冲)\n";

    // 6. 执行反向旋转
    if (!emm_send_cmd(*client, build_pos_ctrl(config.addr, reverse_dir, config.reverse_rpm, 
                                             config.acc, pulses, true, false))) {
        std::cerr << "电机" << static_cast<int>(config.addr) << "位置控制命令发送失败\n";
        return;
    }

    // 计算理论执行时长(含加减速冗余)
    const double revs = static_cast<double>(pulses) / static_cast<double>(steps_per_rev);
    const double motion_ms_d = (revs / static_cast<double>(config.reverse_rpm)) * 60.0 * 1000.0; // 纯匀速时间
    const uint32_t expected_move_ms = static_cast<uint32_t>(std::ceil(motion_ms_d * 1.6)) + 300; // 1.6x 冗余 + 300ms 缓冲

    // 7. 等待运动完成
    std::cout << "电机" << static_cast<int>(config.addr) << "运动执行中...\n";
    start_time = std::chrono::steady_clock::now();
    bool motion_complete = false;

    while (std::chrono::steady_clock::now() - start_time < std::chrono::milliseconds(config.timeout_ms)) {
        auto status = read_status_flags(*client, config.addr);
        if (!status) {
            std::cerr << "电机" << static_cast<int>(config.addr) << "状态读取失败\n";
        } else {
            // 位置到达检测 (bit 1)
            if (*status & 0x02) {
                std::cout << "电机" << static_cast<int>(config.addr) << "位置到达确认\n";
                motion_complete = true;
                break;
            }
        }

        // 兜底：按预计执行时长判定完成，避免个别固件不置位导致误报
        auto now = std::chrono::steady_clock::now();
        auto elapsed_ms = static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count());
        if (elapsed_ms >= expected_move_ms) {
            std::cout << "电机" << static_cast<int>(config.addr) << "按预计时长(" << expected_move_ms << " ms)判定运动完成\n";
            motion_complete = true;
            break;
        }

        std::this_thread::sleep_for(100ms);
    }

    if (!motion_complete) {
        std::cerr << "电机" << static_cast<int>(config.addr) << "错误: 运动未完成\n";
        return;
    }

    // 8. 执行位置清零
    std::cout << "电机" << static_cast<int>(config.addr) << "执行位置清零命令...\n";
    if (!emm_send_cmd(*client, build_reset_curpos_to_zero(config.addr))) {
        std::cerr << "电机" << static_cast<int>(config.addr) << "清零命令发送失败\n";
        return;
    }

    // 9. 验证零点位置（增加等待与重试，并按小端解析）
    std::this_thread::sleep_for(150ms);
    std::cout << "电机" << static_cast<int>(config.addr) << "验证零点位置...\n";

    bool verified = false;
    for (int attempt = 0; attempt < 3 && !verified; ++attempt) {
        std::vector<uint8_t> verify_cmd = { config.addr, 0x37, 0x6B };
        emm_send_cmd(*client, verify_cmd);
        auto pos_response = emm_receive_response(*client, config.addr, 0x37, std::chrono::milliseconds(g_resp_timeout_ms.load() * 2));

        if (pos_response && pos_response->size() >= 6) {
            // 小端解析：低字节在前
            int32_t position = (static_cast<int32_t>(pos_response->at(2))) |
                               (static_cast<int32_t>(pos_response->at(3)) << 8) |
                               (static_cast<int32_t>(pos_response->at(4)) << 16) |
                               (static_cast<int32_t>(pos_response->at(5)) << 24);
            double position_deg = static_cast<double>(position) * 360.0 / 65536.0;

            std::cout << "电机" << static_cast<int>(config.addr) << "当前位置: " << std::fixed << std::setprecision(2)
                      << position_deg << "°\n";

            if (fabs(position_deg) > 0.5) {
                std::cerr << "电机" << static_cast<int>(config.addr) << "警告: 位置未精确归零\n";
            } else {
                success_flag = true;
                verified = true;
            }
        } else {
            std::cerr << "电机" << static_cast<int>(config.addr) << "位置读取失败\n";
        }
        if (!verified) std::this_thread::sleep_for(120ms);
    }
}

static void usage() {
    std::cout << "Emm42_V5.0 多电机回零程序\n";
    std::cout << "文档版本: Rev1.3 (2023/11/20)\n";
    std::cout << "功能特点:\n";
    std::cout << "  - 同时控制三个电机完成回零操作\n";
    std::cout << "  - 碰撞检测回零\n";
    std::cout << "  - 精确位置清零\n";
    std::cout << "  - 保持电机使能状态\n";
    std::cout << "参数选项:\n";
    std::cout << "  --if: CAN接口名称 (默认: can1)\n";
    std::cout << "  --timeout: 超时时间ms (默认: 30000)\n";
    std::cout << "  --rx_timeout_ms: 单次响应等待时间ms (默认: 300)\n";
    std::cout << "  --concurrency: 并发电机数量(1表示顺序回零, 默认: 3)\n";
    std::cout << "  --motors: 指定参与回零的电机地址, 逗号分隔, 例如 3 或 1,3\n";
}

int main(int argc, char** argv) {
    // 默认参数
    std::string ifname = "can1";
    uint32_t timeout_ms = 30000;
    uint32_t rx_timeout_ms = 300; // 单次读响应超时
    size_t concurrency = 3;       // 默认三个电机并发
    std::string motors_str;       // 选择电机

    // 参数解析
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--if") {
            if (i + 1 < argc) ifname = argv[++i];
        }
        else if (a == "--timeout") {
            if (i + 1 < argc) timeout_ms = std::stoul(argv[++i]);
        }
        else if (a == "--rx_timeout_ms") {
            if (i + 1 < argc) rx_timeout_ms = static_cast<uint32_t>(std::stoul(argv[++i]));
        }
        else if (a == "--concurrency") {
            if (i + 1 < argc) concurrency = static_cast<size_t>(std::stoul(argv[++i]));
        }
        else if (a == "--motors") {
            if (i + 1 < argc) motors_str = argv[++i];
        }
        else if (a == "-h" || a == "--help") {
            usage();
            return 0;
        }
        else {
            std::cerr << "未知参数: " << a << "\n";
            usage();
            return 1;
        }
    }

    // 初始化CAN接口
    std::cout << "初始化CAN接口: " << ifname << std::endl;
    auto client = create_socketcan_client();
    if (!client || !client->open(ifname)) {
        std::cerr << "CAN接口初始化失败\n";
        return 1;
    }

    // 设置全局接收超时
    g_resp_timeout_ms.store(rx_timeout_ms);

    // 配置三个电机的参数
    std::vector<MotorConfig> motor_configs = {
        {1, 30, 30, 5, 1080.0, 800, timeout_ms, 16, 1},
        {2, 30, 30, 5, -778.3, 1500, timeout_ms, 16, 0},
        {3, 30, 30, 5, -620, 800, timeout_ms, 16, 0}
    };

    // 如指定 --motors, 进行过滤
    if (!motors_str.empty()) {
        std::vector<uint8_t> sel;
        std::stringstream ss(motors_str);
        std::string item;
        while (std::getline(ss, item, ',')) {
            if (!item.empty()) sel.push_back(static_cast<uint8_t>(std::stoi(item)));
        }
        std::vector<MotorConfig> filtered;
        for (const auto& mc : motor_configs) {
            if (std::find(sel.begin(), sel.end(), mc.addr) != sel.end()) filtered.push_back(mc);
        }
        motor_configs.swap(filtered);
    }

    // 并发上限保护
    if (concurrency == 0) concurrency = 1;

    std::vector<std::atomic<bool>> success_flags(motor_configs.size());
    for (auto &f : success_flags) { f.store(false); }

    std::cout << "\n====== 开始多电机回零操作 ======\n";

    size_t total = motor_configs.size();
    size_t processed = 0;
    size_t batch_idx = 0;
    while (processed < total) {
        size_t batch_size = std::min(concurrency, total - processed);
        std::vector<std::thread> threads;
        std::cout << "-- 批次" << (++batch_idx) << ": 启动" << batch_size << "台电机 --\n";
        for (size_t i = 0; i < batch_size; ++i) {
            size_t idx = processed + i;
            threads.emplace_back(motor_homing_task, client.get(), std::ref(motor_configs[idx]), std::ref(success_flags[idx]));
        }
        for (auto &t : threads) t.join();
        processed += batch_size;
    }

    // 检查所有电机是否成功回零
    bool all_success = true;
    for (size_t i = 0; i < success_flags.size(); ++i) {
        if (!success_flags[i]) {
            std::cerr << "电机" << motor_configs[i].addr << "回零失败\n";
            all_success = false;
        }
    }

    if (all_success) {
        std::cout << "\n====== 所有电机回零成功 ======\n";
        for (const auto &mc : motor_configs) {
            std::cout << "* 电机" << static_cast<int>(mc.addr) << "位置: 0.0°\n";
        }
        std::cout << "* 所有电机保持使能状态\n";
    }
    else {
        std::cerr << "\n====== 部分电机回零失败 ======\n";
        return 1;
    }

    return 0;
}


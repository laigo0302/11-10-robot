import time
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger
from std_msgs.msg import Int32, Bool

# [修改] 导入新的Action定义
from newarm_gripper_msgs.action import SmartGrasp

try:
    import serial  # pyserial
except Exception:
    serial = None


HEADER = bytes([0x12, 0x4C])


def checksum_command(id_byte: int, len_byte: int, instr: int, params: bytes) -> int:
    s = (id_byte + len_byte + instr) & 0xFF
    for b in params:
        s = (s + b) & 0xFF
    return (~s) & 0xFF


def checksum_response(id_byte: int, len_byte: int, status: int, params: bytes) -> int:
    s = (id_byte + len_byte + status) & 0xFF
    for b in params:
        s = (s + b) & 0xFF
    return (~s) & 0xFF


def make_write_goal_ticks_with_time(gripper_id: int, ticks: int, time_ms: int) -> bytes:
    length = 0x07
    instr = 0x03
    pos_hi = (ticks >> 8) & 0xFF
    pos_lo = ticks & 0xFF
    t_hi = (time_ms >> 8) & 0xFF
    t_lo = time_ms & 0xFF
    params = bytes([0x2A, pos_hi, pos_lo, t_hi, t_lo])
    cs = checksum_command(gripper_id, length, instr, params)
    return HEADER + bytes([gripper_id, length, instr]) + params + bytes([cs])


def read_exact(ser, n: int, timeout_s: float = 0.2) -> bytes:
    end = time.time() + timeout_s
    buf = bytearray()
    while len(buf) < n and time.time() < end:
        chunk = ser.read(n - len(buf))
        if chunk:
            buf.extend(chunk)
        else:
            time.sleep(0.005)
    return bytes(buf)


class GripperNode(Node):
    def __init__(self):
        super().__init__('newarm_gripper')
        
        # 参数
        self.declare_parameter('port', '/dev/arm_ch341')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('id', 7)
        self.declare_parameter('open_ticks', 0x0800)
        self.declare_parameter('close_ticks', 0x1000)
        self.declare_parameter('load_threshold', 100) # [重要] 已根据您的日志将默认值从50提高到100
        self.declare_parameter('hysteresis', 5)
        self.declare_parameter('debounce', 2)
        self.declare_parameter('query_period_ms', 50)
        self.declare_parameter('hold_repeat', 2)
        self.declare_parameter('hold_repeat_interval_ms', 25)
        self.declare_parameter('open_timeout_ms', 7000)
        self.declare_parameter('open_pos_tolerance', 20)
        self.declare_parameter('grasp_timeout_sec', 10.0) 

        self.port = self.get_parameter('port').get_parameter_value().string_value
        self.baud = int(self.get_parameter('baud').value)
        self.gid = int(self.get_parameter('id').value)

        self.open_ticks = int(self.get_parameter('open_ticks').value)
        self.close_ticks = int(self.get_parameter('close_ticks').value)
        self.load_thr = int(self.get_parameter('load_threshold').value)
        self.hys = int(self.get_parameter('hysteresis').value)
        self.debounce_need = int(self.get_parameter('debounce').value)
        self.query_period_ms = int(self.get_parameter('query_period_ms').value)
        self.hold_repeat = int(self.get_parameter('hold_repeat').value)
        self.hold_repeat_interval_ms = int(self.get_parameter('hold_repeat_interval_ms').value)
        self.open_timeout_ms = int(self.get_parameter('open_timeout_ms').value)
        self.open_pos_tolerance = int(self.get_parameter('open_pos_tolerance').value)
        self.grasp_timeout_sec = float(self.get_parameter('grasp_timeout_sec').value)

        # Serial
        if serial is None:
            raise RuntimeError('pyserial not installed')
        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        self._lock = threading.Lock() 

        # Prebuilt commands
        self.cmd_open = make_write_goal_ticks_with_time(self.gid, self.open_ticks, 0x1388) # 5000ms
        self.cmd_close = make_write_goal_ticks_with_time(self.gid, self.close_ticks, 0x1388) # 5000ms
        cs = checksum_command(self.gid, 0x04, 0x02, bytes([0x38, 0x08]))
        self.cmd_query = bytes([0x12, 0x4C, self.gid, 0x04, 0x02, 0x38, 0x08, cs])

        # Publishers
        self.pub_pos = self.create_publisher(Int32, '/gripper/position', qos_profile_sensor_data)
        self.pub_load = self.create_publisher(Int32, '/gripper/load', qos_profile_sensor_data)
        self.pub_ok = self.create_publisher(Bool, '/gripper/ok', 10)

        # Services
        self.srv_open = self.create_service(Trigger, '/gripper/open', self.on_open)
        
        # Action
        self._grasp_active = False 
        self.action_server = ActionServer(
            self,
            SmartGrasp,
            '/gripper/smart_grasp',
            execute_callback=self.execute_smart_grasp,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )
        self.get_logger().info('Gripper "open" (Service) and "smart_grasp" (Action) are ready.')

        # Timer for status
        self.timer = self.create_timer(max(0.02, self.query_period_ms / 1000.0), self._on_timer)

    def destroy_node(self):
        try:
            if self.timer:
                self.timer.cancel()
            if self.ser:
                self.ser.close()
            if self.action_server:
                self.action_server.destroy()
        except Exception:
            pass
        super().destroy_node()

    def _query_status(self) -> Optional[dict]:
        with self._lock:
            try:
                self.ser.write(self.cmd_query)
                self.ser.flush()
                resp = read_exact(self.ser, 14, timeout_s=0.3)
            except Exception as e:
                self.get_logger().warn(f"Failed to query status: {e}")
                return None
        if len(resp) < 13:
            self.get_logger().warn(f"Gripper query timeout or short response (got {len(resp)} bytes)")
            return None
        if resp[0] != 0x12 or resp[1] != 0x4C:
            self.get_logger().warn("Gripper query invalid header")
            return None
        idb = resp[2]
        ln = resp[3]
        st = resp[4]
        params = resp[5:13]
        if len(resp) >= 14:
            calc = checksum_response(idb, ln, st, params)
            if (calc & 0xFF) != (resp[13] & 0xFF):
                self.get_logger().warn("Gripper query invalid checksum")
                return None
        position = (params[0] << 8) | params[1]
        speed = (params[2] << 8) | params[3]
        load = (params[4] << 8) | params[5]
        voltage = params[6]
        temp = params[7]
        return {"position": position, "speed": speed, "load": load, "voltage": voltage, "temperature": temp}

    def _send_ticks_with_time(self, ticks: int, time_ms: int, repeat: int = 1, interval_ms: int = 0):
        pkt = make_write_goal_ticks_with_time(self.gid, ticks, time_ms)
        with self._lock:
            for _ in range(max(1, repeat)):
                try:
                    self.ser.write(pkt)
                    self.ser.flush()
                    if interval_ms > 0:
                        time.sleep(interval_ms / 1000.0)
                except Exception as e:
                    self.get_logger().error(f"Failed to send command: {e}")

    def _on_timer(self):
        st = self._query_status()
        ok = st is not None
        self.pub_ok.publish(Bool(data=ok))
        if not ok:
            return
        self.pub_pos.publish(Int32(data=int(st['position'])))
        self.pub_load.publish(Int32(data=int(st['load'])))

    # --- [已修改] ---
    # on_open 现在是 "fire-and-forget"（即发即忘）模式
    # 它会立即返回，以防止 Web UI 超时
    def on_open(self, req, resp):
        # 暂停定时器以安全地访问串口
        self.timer.cancel()
        try:
            self.get_logger().info("Opening gripper (fire-and-forget)...")
            
            # [修改] 不再等待, 仅发送指令
            with self._lock:
                self.ser.write(self.cmd_open)
                self.ser.flush()
            
            resp.success = True
            resp.message = 'Open command sent'
            self.get_logger().info("Gripper open command sent.")
            
        except Exception as e:
            resp.success = False
            resp.message = f'Open error: {e}'
            self.get_logger().error(f"Gripper open error: {e}")
        finally:
            # 无论成功还是失败，都恢复定时器
            self.timer.reset()
        return resp

    # --- [新增] Action Goal 回调 ---
    def goal_callback(self, goal_request):
        """ 接受或拒绝一个新的抓取目标 """
        if self._grasp_active:
            self.get_logger().warn("Grasp action rejected: another grasp is already active.")
            return GoalResponse.REJECT
        
        self._grasp_active = True
        self.get_logger().info("Grasp action accepted.")
        return GoalResponse.ACCEPT

    # --- [新增] Action Cancel 回调 ---
    def cancel_callback(self, goal_handle):
        """ 接受取消请求 """
        self.get_logger().info("Grasp action cancel request received.")
        return CancelResponse.ACCEPT

    # --- [新增] Action Execute (核心逻辑) ---
    async def execute_smart_grasp(self, goal_handle):
        """
        执行智能抓取动作（在单独的线程中运行）
        """
        self.get_logger().info("Executing smart grasp...")

        # 1. 暂停状态定时器 (我们之前方案A的修复)
        self.timer.cancel()

        feedback_msg = SmartGrasp.Feedback()
        result_msg = SmartGrasp.Result()
        
        try:
            # 2. 获取初始状态并发送关闭指令
            base = self._query_status()
            last_pos = base['position'] if base else self.close_ticks
            self._send_ticks_with_time(self.close_ticks, 5000) # 5秒全行程
            
            over_load_counter = 0
            t0 = time.time()
            
            timeout = self.grasp_timeout_sec
            if goal_handle.request.timeout_sec > 0.01:
                timeout = goal_handle.request.timeout_sec

            # 3. 核心循环
            while rclpy.ok() and (time.time() - t0) < timeout:
                
                # 4. 处理取消 (Cancel)
                if goal_handle.is_cancel_requested:
                    # 收到取消请求，立即停止在当前位置
                    st_cancel = self._query_status() # 获取最后一次的位置
                    last_pos_cancel = st_cancel['position'] if st_cancel else last_pos
                    self._send_ticks_with_time(last_pos_cancel, 0, repeat=self.hold_repeat, interval_ms=self.hold_repeat_interval_ms)
                    
                    goal_handle.canceled()
                    self.get_logger().info('Smart grasp canceled.')
                    result_msg.success = False
                    result_msg.message = 'Grasp canceled by user'
                    result_msg.final_position = last_pos_cancel
                    result_msg.final_load = st_cancel['load'] if st_cancel else -1
                    return result_msg

                # 查询当前状态
                st = self._query_status()
                if st is None:
                    time.sleep(0.1) 
                    continue
                
                last_pos = st['position']
                last_load = st['load']

                # 发布反馈 (Feedback)
                feedback_msg.current_position = last_pos
                feedback_msg.current_load = last_load
                goal_handle.publish_feedback(feedback_msg)

                # 检查是否抓到物体
                threshold = self.load_thr + self.hys
                if last_load >= threshold:
                    over_load_counter += 1
                else:
                    over_load_counter = 0 

                if over_load_counter >= max(1, self.debounce_need):
                    # 成功抓到物体！
                    self._send_ticks_with_time(last_pos, 0, repeat=self.hold_repeat, interval_ms=self.hold_repeat_interval_ms)
                    goal_handle.succeed()
                    self.get_logger().info(f'Smart grasp succeeded: Grasped object at pos={last_pos} load={last_load}')
                    result_msg.success = True
                    result_msg.message = f'Grasped: pos={last_pos} load={last_load}'
                    result_msg.final_position = last_pos
                    result_msg.final_load = last_load
                    return result_msg

                # 检查是否抓空（到达终点）
                if last_pos >= self.close_ticks - 2:
                    self._send_ticks_with_time(last_pos, 0, repeat=self.hold_repeat, interval_ms=self.hold_repeat_interval_ms)
                    goal_handle.succeed()
                    self.get_logger().info('Smart grasp succeeded: Reached close limit (empty).')
                    result_msg.success = True
                    result_msg.message = 'Reached close limit (empty)'
                    result_msg.final_position = last_pos
                    result_msg.final_load = last_load
                    return result_msg

                time.sleep(max(0.01, self.query_period_ms / 1000.0))
            
            # 循环结束 = 超时
            goal_handle.abort()
            self.get_logger().warn(f'Smart grasp aborted: Timeout after {timeout}s.')
            result_msg.success = False
            result_msg.message = 'Close-smart timeout'
            result_msg.final_position = last_pos
            result_msg.final_load = last_load
            return result_msg

        except Exception as e:
            goal_handle.abort()
            self.get_logger().error(f'Smart grasp aborted due to exception: {e}')
            result_msg.success = False
            result_msg.message = f'Grasping failed with error: {e}'
            return result_msg
        finally:
            # 6. 恢复状态定时器
            self.get_logger().info("Grasp execution finished, resetting timer and active flag.")
            self._grasp_active = False # 允许下一个动作
            self.timer.reset() # 恢复状态发布
            


def main():
    rclpy.init()
    node = GripperNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

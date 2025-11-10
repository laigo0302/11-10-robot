import time
import argparse
import serial
from typing import Optional, Tuple

# 协议常量
HEADER = bytes([0x12, 0x4C])
GRIPPER_ID = 0x07

# 默认参数（可用命令行覆盖部分）
DEFAULT_PORT = "COM4"
DEFAULT_BAUD = 115200

OPEN_TICKS = 0x0800
CLOSE_TICKS = 0x1000
MIN_TICKS = 0x1000

LOAD_THRESHOLD = 50  
HYSTERESIS_DELTA = 5       # 使阈值=40 时，触发阈值=45
DEBOUNCE_COUNT = 2         # 连续 N 次超阈才判定夹到

STEP_TICKS = 64            # 每步推进 ticks（更大步长，配合更长time实现更顺滑）
STEP_TIME_MS = 80          # 每步目标时间 ms（略长以平滑运动）
INTER_STEP_SLEEP_MS = 20   # 步间等待 ms（更短以提高连贯性）
QUERY_PERIOD_MS = 50       # 查询状态周期 ms（避免每步都长阻塞）

SEND_HOLD_ON_GRASP = False # True=发送保持(0ms)，False=达到阈值仅停止继续夹紧
HOLD_REPEAT = 2
HOLD_REPEAT_INTERVAL_MS = 25
HOLD_TIME_MS = 0           # 0 表示立即保持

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

def make_write_goal_ticks_with_time(ticks: int, time_ms: int) -> bytes:
    # 帧: 12 4C | ID | LEN(07) | INSTR(03) | 2A | pos_hi | pos_lo | time_hi | time_lo | CS
    idb = GRIPPER_ID
    length = 0x07
    instr = 0x03
    pos_hi = (ticks >> 8) & 0xFF
    pos_lo = ticks & 0xFF
    t_hi = (time_ms >> 8) & 0xFF
    t_lo = time_ms & 0xFF
    params = bytes([0x2A, pos_hi, pos_lo, t_hi, t_lo])
    cs = checksum_command(idb, length, instr, params)
    return HEADER + bytes([idb, length, instr]) + params + bytes([cs])

CMD_OPEN  = make_write_goal_ticks_with_time(OPEN_TICKS, 0x1388)   # 与现工程一致：5000ms
CMD_CLOSE = make_write_goal_ticks_with_time(CLOSE_TICKS, 0x1388)
CMD_QUERY = bytes([0x12, 0x4C, 0x07, 0x04, 0x02, 0x38, 0x08, 0xB2])

def read_exact(ser: serial.Serial, n: int, timeout_s: float = 0.2) -> bytes:
    """尽力读满 n 字节，超时返回已读"""
    end = time.time() + timeout_s
    buf = bytearray()
    while len(buf) < n and time.time() < end:
        chunk = ser.read(n - len(buf))
        if chunk:
            buf.extend(chunk)
        else:
            time.sleep(0.005)
    return bytes(buf)

def query_status(ser: serial.Serial) -> Optional[dict]:
    # 发送查询，期待 14 字节：12 4C | ID | LEN | STATUS | 8 PARAMS | CS
    ser.write(CMD_QUERY)
    ser.flush()
    resp = read_exact(ser, 14, timeout_s=0.3)
    if len(resp) < 13:
        return None
    if resp[0] != 0x12 or resp[1] != 0x4C:
        return None
    # 解析与校验
    idb = resp[2]
    ln = resp[3]
    st = resp[4]
    params = resp[5:13]  # 8 bytes
    if len(resp) >= 14:
        calc = checksum_response(idb, ln, st, params)
        if (calc & 0xFF) != (resp[13] & 0xFF):
            return None
    position = (params[0] << 8) | params[1]
    speed    = (params[2] << 8) | params[3]
    load     = (params[4] << 8) | params[5]
    voltage  = params[6]
    temp     = params[7]
    return {"position": position, "speed": speed, "load": load, "voltage": voltage, "temperature": temp}

def send_ticks_with_time(ser: serial.Serial, ticks: int, time_ms: int, repeat: int = 1, interval_ms: int = 0):
    pkt = make_write_goal_ticks_with_time(ticks, time_ms)
    for _ in range(max(1, repeat)):
        ser.write(pkt)
        ser.flush()
        if interval_ms > 0:
            time.sleep(interval_ms / 1000.0)

def do_open(ser: serial.Serial, open_ticks: int = OPEN_TICKS):
    ser.write(CMD_OPEN); ser.flush()
    t0 = time.time()
    while time.time() - t0 < 3.0:
        st = query_status(ser)
        if st is None:
            continue
        if st["position"] <= open_ticks + 5:
            print(f"[OPEN] pos={st['position']} done")
            return True
        time.sleep(0.05)
    print("[OPEN] timeout")
    return False

def do_close_smart(ser: serial.Serial,
                   load_thr: int = LOAD_THRESHOLD,
                   hys: int = HYSTERESIS_DELTA,
                   debounce_need: int = DEBOUNCE_COUNT,
                   hold_repeat: int = HOLD_REPEAT,
                   hold_repeat_interval_ms: int = HOLD_REPEAT_INTERVAL_MS,
                   timeout_s: float = 10.0):
    """
    直接发送完整 CLOSE，然后实时读取负载与位置；当负载达到阈值(> load_thr + hys)且去抖满足时，
    立即发送当前位置保持（time_ms=0，重复 hold_repeat 次）并停止。
    """
    # 先确保串口通讯正常，拿到基线位置
    base = query_status(ser)
    if base is None:
        print("[CLOSE_SMART] 初始无响应，重试一次查询...")
        time.sleep(0.1)
        base = query_status(ser)
    last_pos = base["position"] if base else None

    # 发送完整 CLOSE，使用 5000ms 轨迹时间（与设备默认一致）
    send_ticks_with_time(ser, CLOSE_TICKS, 5000)
    over_count = 0
    t0 = time.time()
    if last_pos is None:
        last_pos = CLOSE_TICKS  # 若未知，先假定一个上限，后续读到后会覆盖
    while time.time() - t0 < timeout_s:
        st = query_status(ser)
        if st is None:
            # 打印心跳，便于观察通讯状态
            print("[CLOSE_SMART] no resp")
            time.sleep(max(0.0, QUERY_PERIOD_MS) / 1000.0)
            continue
        last_pos = st["position"]
        load = st["load"]
        print(f"[CLOSE_SMART] pos={last_pos} load={load}")
        thr = load_thr + hys
        if load >= thr:
            over_count += 1
        else:
            over_count = 0
        if over_count >= max(1, debounce_need):
            send_ticks_with_time(ser, last_pos, 0, repeat=hold_repeat, interval_ms=hold_repeat_interval_ms)
            print("[CLOSE_SMART] 达阈值，已发送当前位置保持并停止")
            return True, st
        # 安全保护：已非常接近 CLOSE_TICKS，也主动保持一下，避免过冲
        if last_pos >= CLOSE_TICKS - 2:
            send_ticks_with_time(ser, last_pos, 0, repeat=hold_repeat, interval_ms=hold_repeat_interval_ms)
            print("[CLOSE_SMART] 触及闭合极限，已发送当前位置保持并停止")
            return True, st
        time.sleep(max(0.0, QUERY_PERIOD_MS) / 1000.0)
    print("[CLOSE_SMART] 超时未达阈值")
    return False, None

def do_step_close(ser: serial.Serial,
                  close_ticks: int = CLOSE_TICKS,
                  min_ticks: int = MIN_TICKS,
                  load_thr: int = LOAD_THRESHOLD,
                  hys: int = HYSTERESIS_DELTA,
                  debounce_need: int = DEBOUNCE_COUNT,
                  step_ticks: int = STEP_TICKS,
                  step_time_ms: int = STEP_TIME_MS,
                  inter_step_sleep_ms: int = INTER_STEP_SLEEP_MS,
                  send_hold_on_grasp: bool = SEND_HOLD_ON_GRASP,
                  hold_time_ms: int = HOLD_TIME_MS,
                  hold_repeat: int = HOLD_REPEAT,
                  hold_repeat_interval_ms: int = HOLD_REPEAT_INTERVAL_MS) -> Tuple[bool, Optional[dict]]:
    """
    细步进闭合：每步推进 step_ticks、time_ms=step_time_ms；每步后查询负载，
    连续 debounce_need 次超过 (load_thr+hys) 则立即停止推进（可选发送保持）。
    """
    over_count = 0
    t0 = time.time()
    last_pos = None
    last_step_ts = 0.0

    # 初次读取
    st = query_status(ser)
    if st is None:
        print("[STEP_CLOSE] 无法读取初始状态")
        return False, None
    last_pos = st["position"]
    # 允许立即执行第一步
    last_step_ts = time.time() - (inter_step_sleep_ms / 1000.0)

    while time.time() - t0 < 10.0:
        # 周期性查询（非阻塞等待过长）
        st = query_status(ser)
        if st is not None:
            pos = st["position"]
            load = st["load"]
            last_pos = pos
            print(f"[STEP_CLOSE] pos={pos} load={load}")

            # 去抖判据
            thr = load_thr + hys
            if load >= thr:
                over_count += 1
            else:
                over_count = 0

            if over_count >= max(1, debounce_need):
                print("[STEP_CLOSE] 负载达阈值，停止继续夹紧")
                if send_hold_on_grasp:
                    send_ticks_with_time(ser, last_pos, hold_time_ms, repeat=hold_repeat, interval_ms=hold_repeat_interval_ms)
                    print("[STEP_CLOSE] 已发送当前位置保持")
                return True, st

            # 达到行程边界
            if last_pos >= max(min_ticks, close_ticks):
                print("[STEP_CLOSE] 达到最小位或闭合位，停止")
                if send_hold_on_grasp:
                    send_ticks_with_time(ser, last_pos, hold_time_ms, repeat=hold_repeat, interval_ms=hold_repeat_interval_ms)
                return True, st

        # 定时分步推进（即便本轮未读到状态也推进）
        now = time.time()
        if (now - last_step_ts) >= (inter_step_sleep_ms / 1000.0) and last_pos is not None:
            next_ticks = min(close_ticks, last_pos + max(1, step_ticks))
            send_ticks_with_time(ser, next_ticks, max(1, step_time_ms))
            last_step_ts = now
        # 控制循环节拍
        time.sleep(max(0.0, QUERY_PERIOD_MS - 1) / 1000.0)

    print("[STEP_CLOSE] 超时未到阈值")
    return False, st

def main():
    ap = argparse.ArgumentParser(description="Windows 智能夹爪步进控制测试 (pyserial)")
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("monitor")
    sub.add_parser("open")
    sub.add_parser("close")
    sub.add_parser("close-smart")
    sub.add_parser("step-close")
    args = ap.parse_args()

    with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
        if args.cmd == "monitor":
            while True:
                st = query_status(ser)
                if st:
                    print(f"pos={st['position']} speed={st['speed']} load={st['load']} V={st['voltage']} T={st['temperature']}")
                else:
                    print("no resp")
                time.sleep(0.1)
        elif args.cmd == "open":
            ok = do_open(ser)
            print("OPEN result:", ok)
        elif args.cmd == "close":
            # 一次性 CLOSE（不建议），仅用于对比
            ser.write(CMD_CLOSE); ser.flush()
            print("sent CLOSE")
        elif args.cmd == "step-close":
            ok, st = do_step_close(ser)
            print("STEP_CLOSE result:", ok, st)
        elif args.cmd == "close-smart":
            ok, st = do_close_smart(ser)
            print("CLOSE_SMART result:", ok, st)

if __name__ == "__main__":
    main()
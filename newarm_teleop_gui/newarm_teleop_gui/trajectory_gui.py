import threading
import time
from math import pi
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

DEFAULT_JOINTS = ['_joint_1','_joint_2','_joint_3','_joint_4','_joint_5','_joint_6']
TRAJ_TOPIC = '/joint_trajectory_controller/joint_trajectory'
# Per-joint limits: [(min,max), ...]
JOINT_LIMITS = [
    (-3.0, 3.0),   # joint_1
    (-1.5, 0.6),   # joint_2
    (-1.3, 1.5),   # joint_3
    (-3.0, 3.0),   # joint_4
    (-1.7, 1.7),   # joint_5
    (-2.5, 2.5),   # joint_6
]

class TrajGuiNode(Node):
    def __init__(self, joint_names):
        super().__init__('newarm_teleop_gui')
        self.pub = self.create_publisher(JointTrajectory, TRAJ_TOPIC, 10)
        self.joint_names = joint_names
        self.js_lock = threading.Lock()
        self.current = {n: 0.0 for n in joint_names}
        # Build alias map so either "_joint_1" or "joint_1" works
        self.alias_to_cfg = {}
        for n in joint_names:
            alt = n[1:] if n.startswith('_') else '_' + n
            self.alias_to_cfg[alt] = n
        self.sub = self.create_subscription(JointState, '/joint_states', self._on_js, 10)

    def _on_js(self, msg: JointState):
        with self.js_lock:
            for n, p in zip(msg.name, msg.position):
                if n in self.current:
                    self.current[n] = float(p)
                else:
                    # try alias mapping
                    cfg = self.alias_to_cfg.get(n)
                    if cfg in self.current:
                        self.current[cfg] = float(p)

    def get_current(self):
        with self.js_lock:
            return [self.current[n] for n in self.joint_names]

    def publish_traj(self, target, duration_s: float, num_points: int = 50):
        # Smoothstep interpolation to reduce jerk
        cur = self.get_current()
        T = max(0.2, float(duration_s))
        N = max(2, int(num_points))
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names
        
        # 添加t=0的起始点锚定，避免控制器初始采样时出现大偏差
        start_pt = JointTrajectoryPoint(positions=cur)
        start_pt.time_from_start = rclpy.duration.Duration(seconds=0.0).to_msg()
        msg.points.append(start_pt)
        
        # 匀速运动：为每个关节计算恒定速度（rad/s）
        vels = [(g - c) / T for c, g in zip(cur, target)]
        for k in range(N):
            t = (k + 1) / N
            # 线性插值（匀速）
            s = t
            p = [c + (g - c) * s for c, g in zip(cur, target)]
            pt = JointTrajectoryPoint(positions=p, velocities=vels)
            pt.time_from_start = rclpy.duration.Duration(seconds=T * (k + 1) / N).to_msg()
            msg.points.append(pt)
        self.pub.publish(msg)

class TeleopGUI:
    def __init__(self, node: TrajGuiNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title('NewArm Teleop GUI')
        self.sliders = []
        self.entries = []
        self.last_moved = 0

        # Speed scaling (rad/s). Base = 1.0 rad/s
        self.speed = tk.DoubleVar(value=0.6)  # rad/s，配合更高的最小RPM实现更自然的运动

        frm_top = ttk.Frame(self.root)
        frm_top.pack(fill='x', padx=8, pady=4)

        ttk.Label(frm_top, text='Speed (rad/s):').pack(side='left')
        s = ttk.Scale(frm_top, from_=0.05, to=2.0, variable=self.speed, orient='horizontal')
        s.pack(side='left', fill='x', expand=True, padx=6)
        ttk.Label(frm_top, textvariable=self.speed, width=6).pack(side='left')

        frm = ttk.Frame(self.root)
        frm.pack(fill='both', expand=True, padx=8, pady=4)

        for i, name in enumerate(self.node.joint_names):
            row = ttk.Frame(frm)
            row.pack(fill='x', pady=3)
            ttk.Label(row, text=f'{name}', width=10).pack(side='left')
            var = tk.DoubleVar(value=0.0)
            # apply joint-specific limits if available
            if i < len(JOINT_LIMITS):
                low, high = JOINT_LIMITS[i]
            else:
                low, high = -pi, pi
            scale = ttk.Scale(row, from_=low, to=high, variable=var, orient='horizontal')
            scale.pack(side='left', fill='x', expand=True)
            scale.bind('<ButtonRelease-1>', lambda e, idx=i: self._on_slider_released(idx))
            ent = ttk.Entry(row, width=10)
            ent.insert(0, '0.0')
            ent.pack(side='left', padx=4)
            self.sliders.append(var)
            self.entries.append(ent)

        frm_btn = ttk.Frame(self.root)
        frm_btn.pack(fill='x', padx=8, pady=6)
        ttk.Button(frm_btn, text='发送全部', command=self.send_all).pack(side='left')
        ttk.Button(frm_btn, text='发送所选', command=self.send_selected).pack(side='left', padx=4)
        ttk.Button(frm_btn, text='添加路点', command=self.add_waypoint).pack(side='left', padx=12)
        ttk.Button(frm_btn, text='前往路点', command=self.go_to_waypoint).pack(side='left', padx=4)
        ttk.Button(frm_btn, text='删除路点', command=self.del_waypoint).pack(side='left', padx=4)

        self.wp_list = tk.Listbox(self.root, height=5)
        self.wp_list.pack(fill='both', expand=False, padx=8, pady=4)

        # Periodically refresh slider entries from their values
        self.root.after(100, self._update_entries)

    def _update_entries(self):
        for var, ent in zip(self.sliders, self.entries):
            try:
                val = float(ent.get())
            except Exception:
                val = var.get()
            # keep entry synced to slider value
            ent.delete(0, tk.END)
            ent.insert(0, f'{var.get():.5f}')
        self.root.after(150, self._update_entries)

    def _collect_targets(self):
        res = []
        for idx, (var, ent) in enumerate(zip(self.sliders, self.entries)):
            try:
                v = float(ent.get())
                # clamp to limits
                if idx < len(JOINT_LIMITS):
                    lo, hi = JOINT_LIMITS[idx]
                    if v < lo:
                        v = lo
                    if v > hi:
                        v = hi
                var.set(v)
                res.append(v)
            except Exception:
                res.append(var.get())
        return res

    def _on_slider_released(self, idx):
        self.last_moved = idx
        self.send_selected()

    def send_selected(self):
        targets = self._collect_targets()
        cur = self.node.get_current()
        idx = self.last_moved
        for i in range(len(targets)):
            if i != idx:
                targets[i] = cur[i]
        duration = self._compute_duration(cur, targets)
        self.node.publish_traj(targets, duration)

    def send_all(self):
        targets = self._collect_targets()
        cur = self.node.get_current()
        duration = self._compute_duration(cur, targets)
        self.node.publish_traj(targets, duration)

    def _compute_duration(self, cur, tgt):
        max_delta = max(abs(a - b) for a, b in zip(cur, tgt))
        v = max(0.05, float(self.speed.get()))  # rad/s
        # 配合更高的最小RPM，减少最小轨迹时间以缩短低速运动阶段
        T = max(0.8, min(12.0, max_delta / v))
        return T

    def add_waypoint(self):
        p = self._collect_targets()
        self.wp_list.insert(tk.END, ','.join(f'{x:.4f}' for x in p))

    def go_to_waypoint(self):
        sel = self.wp_list.curselection()
        if not sel:
            return
        parts = [float(x) for x in self.wp_list.get(sel[0]).split(',')]
        cur = self.node.get_current()
        T = self._compute_duration(cur, parts)
        self.node.publish_traj(parts, T)

    def del_waypoint(self):
        sel = self.wp_list.curselection()
        if sel:
            self.wp_list.delete(sel[0])

    def run(self):
        self.root.protocol('WM_DELETE_WINDOW', self.root.quit)
        self.root.mainloop()


def main():
    rclpy.init()
    node = TrajGuiNode(DEFAULT_JOINTS)

    # Spin in separate thread so GUI remains responsive
    t = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    t.start()

    gui = TeleopGUI(node)
    try:
        gui.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


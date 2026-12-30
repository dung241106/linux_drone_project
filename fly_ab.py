#!/usr/bin/env python3
"""Nền tảng điều khiển PX4 Offboard + LiDAR 2D (ROS 2).

Khi chạy trực tiếp file này:
  - Bay từ A (0, 0) đến B (0, 40) ở độ cao ALT.
  - Né vật cản cục bộ bằng cách chọn hướng thoáng gần đích nhất (kiểu VFH),
    kết hợp lớp phanh an toàn bằng LiDAR 2D (brake) và làm mượt gia tốc (smooth).
  - Tự ghi log vào ~/flight_logs/flight_ab_<timestamp>.csv.

Khi được kế thừa bởi fly_astar.py hoặc dieu_khien.py:
  - Cung cấp giao tiếp PX4, đọc /scan, tính điểm LiDAR trong hệ toạ độ bản đồ
    (Đông, Bắc), theo dõi mất tín hiệu (failsafe), làm mượt và phanh an toàn.

Chạy:  python3 fly_ab.py
Yêu cầu: Micro XRCE-DDS Agent đang chạy, topic /scan từ ros_gz_bridge.
"""
import datetime
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleLocalPosition)
from sensor_msgs.msg import LaserScan

# ---------------- Tham số có thể chỉnh ----------------
GOAL_N, GOAL_E = 40.0, 0.0   # điểm B mặc định: 40 m về phía Bắc so với điểm A
ALT = 5.0                    # độ cao bay (m)
V_MAX = 4.0                  # vận tốc tối đa (m/s)
A_MAX = 2.0                  # gia tốc lệnh tối đa (m/s^2), giảm giật
D0 = 6.0                     # bắt đầu né khi vật cản gần hơn (m)
D_SAFE = 1.5                 # khoảng cách an toàn cho phanh khẩn cấp (m)
NAN = float('nan')

LOG_DIR = os.path.expanduser('~/flight_logs')

# Tên topic (kiểm tra bằng: ros2 topic list | grep fmu)
POS_TOPIC = '/fmu/out/vehicle_local_position_v1'
SCAN_TOPIC = '/scan'


class FlyAB(Node):
    def __init__(self, open_log=True):
        super().__init__('fly_ab')
        self.off_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.sp_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command_v1', 10)
        self.create_subscription(
            VehicleLocalPosition, POS_TOPIC, self.on_pos, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, SCAN_TOPIC, self.on_scan, qos_profile_sensor_data)

        self.pos = None          # (north, east, down) so với điểm xuất phát
        self.heading = 0.0       # hướng mũi drone (rad, so với hướng Bắc)
        self.scan = None
        self.last_pos_ts = None  # thời điểm monotonic nhận pos gần nhất
        self.last_scan_ts = None # thời điểm monotonic nhận /scan gần nhất
        self.tick = 0
        self.side = 0            # đang đi vòng bên nào (0 = chưa né)
        self.cmd_v = (0.0, 0.0)
        self.min_d = float('inf')
        self.t0 = None
        self.vel = (0.0, 0.0)
        self.settled = 0         # số chu kỳ đã đứng yên đúng trên tâm đích
        self.z_sp = -ALT
        self.log = None
        if open_log:
            os.makedirs(LOG_DIR, exist_ok=True)
            ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(LOG_DIR, f'flight_ab_{ts}.csv')
            self.log = open(path, 'w', buffering=1, encoding='utf-8')
            self.log.write('tick,state,north,east,alt,speed,nearest\n')
        self.state = 'INIT'      # INIT -> TAKEOFF -> CRUISE -> ALIGN -> DESCEND -> LAND
        self.create_timer(0.05, self.loop)   # 20 Hz

    # ---------- nhận dữ liệu ----------
    def on_pos(self, msg):
        self.pos = (msg.x, msg.y, msg.z)
        self.heading = msg.heading
        self.vel = (msg.vx, msg.vy)
        self.last_pos_ts = time.monotonic()

    def on_scan(self, msg):
        self.scan = msg
        self.last_scan_ts = time.monotonic()

    def pos_age(self):
        return float('inf') if self.last_pos_ts is None else time.monotonic() - self.last_pos_ts

    def scan_age(self):
        return float('inf') if self.last_scan_ts is None else time.monotonic() - self.last_scan_ts

    # ---------- gửi lệnh ----------
    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_mode(self):
        m = OffboardControlMode()
        m.position = True
        m.velocity = True
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        m.timestamp = 0   # 0 = PX4 tự đóng dấu giờ, tránh lệch đồng hồ
        self.off_pub.publish(m)

    def send_sp(self, vn, ve, z=NAN, ne=(NAN, NAN), yaw=None):
        m = TrajectorySetpoint()
        m.position = [float(ne[0]), float(ne[1]), float(z)]
        m.velocity = [float(vn), float(ve), NAN]
        m.acceleration = [NAN, NAN, NAN]
        m.yaw = math.atan2(GOAL_E, GOAL_N) if yaw is None else float(yaw)
        m.yawspeed = NAN
        m.timestamp = 0   # 0 = PX4 tự đóng dấu giờ, tránh lệch đồng hồ
        self.sp_pub.publish(m)

    def cmd(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.command = command
        m.param1 = float(p1)
        m.param2 = float(p2)
        m.target_system = 1
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        m.timestamp = 0   # 0 = PX4 tự đóng dấu giờ, tránh lệch đồng hồ
        self.cmd_pub.publish(m)

    # ---------- xử lý LiDAR ----------
    def hits(self, max_range=None):
        """Các điểm LiDAR chạm, dạng (khoảng cách, góc phương vị Bắc-Đông)."""
        s = self.scan
        if s is None:
            return []
        lim = (D0 + D_SAFE) if max_range is None else max_range
        return [(r, self.heading - (s.angle_min + i * s.angle_increment))
                for i, r in enumerate(s.ranges)
                if math.isfinite(r) and s.range_min <= r < lim]

    def scan_world_points(self, max_range=12.0, step=1):
        """Trả về danh sách điểm LiDAR (đông, bắc, khoảng_cách) trên bản đồ 2D."""
        s = self.scan
        if s is None or self.pos is None:
            return []
        n0, e0, _ = self.pos
        pts = []
        for i in range(0, len(s.ranges), step):
            r = s.ranges[i]
            if not math.isfinite(r) or r < s.range_min or r > min(max_range, s.range_max):
                continue
            b = self.heading - (s.angle_min + i * s.angle_increment)
            pts.append((e0 + r * math.sin(b), n0 + r * math.cos(b), r))
        return pts

    def nearest_obstacle(self):
        """Khoảng cách vật cản gần nhất từ LiDAR hiện tại (m), hoặc None nếu không thấy."""
        s = self.scan
        if s is None:
            return None
        vals = [r for r in s.ranges if math.isfinite(r) and s.range_min <= r <= s.range_max]
        return min(vals) if vals else None

    # ---------- né vật cản cục bộ ----------
    def free_distance(self, bearing, hits):
        """Bay theo hướng này được bao xa trước khi cách vật cản dưới D_SAFE."""
        free = D0
        for r, b in hits:
            ahead = r * math.cos(b - bearing)
            side = abs(r * math.sin(b - bearing))
            if ahead > 0 and side < D_SAFE:
                free = min(free, max(0.0, ahead - math.sqrt(D_SAFE ** 2 - side ** 2)))
        return free

    def cruise(self, n, e):
        """Chọn hướng thoáng gần với hướng về đích nhất (kiểu VFH)."""
        gn, ge = GOAL_N - n, GOAL_E - e
        dist = math.hypot(gn, ge)
        if dist < 1e-3:
            return 0.0, 0.0, dist
        goal = math.atan2(ge, gn)
        hits = self.hits()
        if hits:
            self.min_d = min(self.min_d, min(r for r, _ in hits))
        need = min(D0, dist)

        best = None
        for deg in range(0, 151, 5):
            for side in ((1,) if deg == 0 else (1, -1)):
                bearing = goal + side * math.radians(deg)
                free = self.free_distance(bearing, hits)
                cost = deg + 200.0 * max(0.0, need - free) / need
                if deg and self.side and side != self.side:
                    cost += 40.0          # hạn chế đổi bên, đỡ lắc qua lại
                if best is None or cost < best[0]:
                    best = (cost, bearing, free, side if deg else 0)
        _, bearing, free, self.side = best

        speed = min(V_MAX, 0.8 * dist, max(0.5, 0.8 * free))
        return speed * math.cos(bearing), speed * math.sin(bearing), dist

    def brake(self, vn, ve):
        """Lớp an toàn: càng gần vật cản, càng ít được bay về phía nó."""
        s = self.scan
        if s is None:
            return vn, ve
        hits = sorted((r, i) for i, r in enumerate(s.ranges)
                      if math.isfinite(r) and s.range_min <= r < D_SAFE + 4.0)
        for r, i in hits:
            b = self.heading - (s.angle_min + i * s.angle_increment)
            un, ue = math.cos(b), math.sin(b)       # hướng tới điểm chạm
            allowed = max(-0.5, 0.8 * (r - D_SAFE))
            excess = vn * un + ve * ue - allowed
            if excess > 0:
                vn, ve = vn - excess * un, ve - excess * ue
        return vn, ve

    def smooth(self, vn, ve):
        """Không cho vận tốc lệnh đổi quá nhanh."""
        on, oe = self.cmd_v
        dn, de = vn - on, ve - oe
        step = A_MAX * 0.05
        change = math.hypot(dn, de)
        if change > step:
            dn, de = dn * step / change, de * step / change
        self.cmd_v = (on + dn, oe + de)
        return self.cmd_v

    # ---------- vòng điều khiển ----------
    def loop(self):
        if self.state == 'LAND':
            return
        self.tick += 1
        self.publish_mode()

        if self.pos is None:
            self.send_sp(0.0, 0.0, 0.0)
            return

        n, e, d = self.pos
        alt = -d
        err = math.hypot(GOAL_N - n, GOAL_E - e)
        speed = math.hypot(*self.vel)
        goal = (GOAL_N, GOAL_E)

        if self.log is not None and self.tick % 10 == 0:      # ghi log 2 lần mỗi giây
            near = min((r for r, _ in self.hits()), default=float('nan'))
            self.log.write(f'{self.tick},{self.state},{n:.2f},{e:.2f},'
                           f'{alt:.2f},{speed:.2f},{near:.2f}\n')

        if self.state == 'INIT':
            self.send_sp(0.0, 0.0)
            if self.tick >= 20:               # đã gửi đủ setpoint thì mới bật offboard
                self.cmd(176, 1.0, 6.0)       # chuyển sang offboard
                self.cmd(400, 1.0)            # arm
                self.state = 'TAKEOFF'
                self.get_logger().info('Arm + offboard, bắt đầu cất cánh')

        elif self.state == 'TAKEOFF':
            self.send_sp(0.0, 0.0, -ALT)
            if alt < 0.3 and self.tick % 40 == 0:   # nếu chưa arm được thì thử lại
                self.cmd(176, 1.0, 6.0)
                self.cmd(400, 1.0)
            if alt > ALT - 0.5:
                self.state = 'CRUISE'
                self.t0 = self.now_us()
                self.get_logger().info('Đã đủ độ cao, bay về B')

        elif self.state == 'CRUISE':
            vn, ve, dist = self.cruise(n, e)
            vn, ve = self.smooth(vn, ve)
            vn, ve = self.brake(vn, ve)     # an toàn được ưu tiên hơn độ mượt
            self.cmd_v = (vn, ve)
            self.send_sp(vn, ve, -ALT)
            if self.tick % 20 == 0:
                self.get_logger().info(f'Còn cách B: {dist:.1f} m, cao {alt:.1f} m')
            if dist < 1.0:
                self.state = 'ALIGN'
                self.get_logger().info('Gần tới B, canh vào tâm')

        elif self.state == 'ALIGN':       # giữ vị trí ngay trên tâm B
            self.send_sp(NAN, NAN, -ALT, goal)
            self.settled = self.settled + 1 if err < 0.2 and speed < 0.2 else 0
            if self.settled >= 30:        # đứng yên 1,5 giây
                self.z_sp = d
                self.state = 'DESCEND'
                self.get_logger().info(f'Đã canh tâm (lệch {err:.2f} m), hạ xuống')

        elif self.state == 'DESCEND':     # hạ từ từ, vẫn giữ đúng tâm
            if alt > 1.5 or err < 0.25:   # gần đất mà lệch thì chờ canh lại
                rate = 1.5 if alt > 1.5 else 0.3
                self.z_sp = min(self.z_sp + rate * 0.05, d + (1.5 if alt > 1.5 else 0.6))
            self.send_sp(NAN, NAN, self.z_sp, goal)
            if self.tick % 20 == 0:
                self.get_logger().info(f'Đang hạ: cao {alt:.1f} m, lệch {err:.2f} m')
            if alt < 0.3:
                self.cmd(21)              # chạm đất, để PX4 kết thúc hạ cánh
                self.state = 'LAND'
                self.get_logger().info(
                    f'Hạ cánh. Lệch tâm: {err:.2f} m, bay: '
                    f'{(self.now_us() - self.t0) / 1e6:.1f} s, '
                    f'vật cản gần nhất: {self.min_d:.1f} m')

    def destroy_node(self):
        if self.log is not None:
            self.log.close()
            self.log = None
        super().destroy_node()


def main():
    rclpy.init()
    node = FlyAB()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

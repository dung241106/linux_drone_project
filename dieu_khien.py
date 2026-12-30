#!/usr/bin/env python3
"""Bảng điều khiển 2D (Web GCS) cho drone giao hàng tự hành — bản nâng cấp v2.

Tính năng nổi bật:
  - Bản đồ 2D trực quan: nhà, cây/cột, đường A*, vết bay, gói hàng, hướng mũi drone.
  - Hiển thị điểm quét LiDAR 2D thời gian thực & vật cản bất ngờ (Dynamic A*).
  - Click trực tiếp lên bản đồ để đổi điểm giao hàng B (tự kiểm tra an toàn).
  - Bảng KPI thời gian thực (vật cản gần nhất, sai số bám đường, lệch hạ cánh, thời gian).
  - Failsafe: mất /scan > 2s tự chuyển HOVER treo tại chỗ; giám sát PX4; nút RTH khẩn cấp.
  - Ghi log từng chuyến vào ~/flight_logs/ và tổng kết vào ~/flight_logs/missions.jsonl.

Cần đặt cùng thư mục với fly_ab.py, fly_astar.py, make_city_world.py.
Chạy:  python3 dieu_khien.py      (thay cho fly_astar.py, KHÔNG chạy cả hai)
Mở:    http://localhost:8000      (trình duyệt trên Linux hoặc Windows)
"""
import collections
import datetime
import json
import math
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import fly_ab
import fly_astar as fa

PORT = 8000
A = (0.0, 0.0)                              # toạ độ bản đồ (Đông, Bắc)
DEFAULT_B = (fly_ab.GOAL_E, fly_ab.GOAL_N)
PICK_RADIUS = 0.3                           # drone phải đậu cách gói dưới mức này (m)
FAILSAFE_TIMEOUT = 2.0                      # quá 2s mất /scan hoặc PX4 -> cảnh báo/failsafe
COLLISION_DIST = 0.45                       # dưới ngưỡng này coi như va chạm (m)
NAN = fly_ab.NAN

LOG_DIR = fly_ab.LOG_DIR
MISSIONS_JSONL = os.path.join(LOG_DIR, 'missions.jsonl')

STATES = {
    'GROUND': 'Đang đậu',
    'ARMING': 'Khởi động motor',
    'TAKEOFF': 'Đang cất cánh',
    'HOVER': 'Đang treo',
    'FLY': 'Đang bay',
    'ARRIVE': 'Đang canh tâm',
    'LANDING': 'Đang hạ cánh',
    'TOUCHDOWN': 'Chạm đất, chờ tắt motor',
}
MISSION = ['pick', 'go_B', 'land', 'drop', 'go_A', 'land']


class GCS(fly_ab.FlyAB):
    def __init__(self):
        super().__init__(open_log=False)
        self.circles, self.boxes = fa.load_obstacles()
        self.dyn_circles = []                   # vật cản bất ngờ phát hiện từ LiDAR
        self.goal_b = DEFAULT_B
        self.base = fa.simplify(fa.plan(A, self.goal_b, self.circles, self.boxes),
                                self.circles, self.boxes)
        self.state = 'GROUND'
        self.commands = collections.deque()     # lệnh từ trang web: (name, payload)
        self.queue = []                         # các bước của nhiệm vụ tự động
        self.carrying = True                    # lúc mở mô phỏng gói đã gắn vào drone
        self.package = A
        self.hold = A                           # điểm đang giữ / đang tới
        self.target = None                      # đích sẽ bay sau khi cất cánh
        self.path, self.follower = [], None
        self.trail = collections.deque(maxlen=4000)
        self.timer_ticks = 0
        self.message = 'Sẵn sàng'
        self.snapshot = {}

        # Failsafe & Dynamic A*
        self.lidar_failsafe_active = False
        self.replan_cooldown = 0
        self.replan_count = 0

        # KPI & ghi log theo từng chuyến
        self.mission_active = False
        self.mission_is_auto = False
        self.mission_t0 = None
        self.mission_log = None
        self.mission_csv_path = None
        self.kpi_min_d = float('inf')
        self.kpi_max_cte = 0.0
        self.kpi_cte_now = 0.0
        self.kpi_nearest_now = None
        self.kpi_land_err_b = None
        self.kpi_land_err_a = None
        self.kpi_elapsed = 0.0
        self.kpi_dropped = False

    def all_circles(self):
        return self.circles + self.dyn_circles

    def say(self, text):
        self.message = text
        self.get_logger().info(text)

    def here(self):
        return self.pos[1], self.pos[0]         # (Đông, Bắc)

    # ---------- quản lý log & KPI chuyến bay ----------
    def start_mission_log(self, is_auto=False):
        if self.mission_active:
            return
        os.makedirs(LOG_DIR, exist_ok=True)
        ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.mission_csv_path = os.path.join(LOG_DIR, f'flight_{ts}.csv')
        self.mission_log = open(self.mission_csv_path, 'w', buffering=1, encoding='utf-8')
        self.mission_log.write(
            'time_s,state,north,east,alt,speed,nearest,cte,goal_e,goal_n,carrying\n'
        )
        self.mission_active = True
        self.mission_is_auto = is_auto
        self.mission_t0 = time.monotonic()
        self.kpi_min_d = float('inf')
        self.kpi_max_cte = 0.0
        self.kpi_cte_now = 0.0
        self.kpi_land_err_b = None
        self.kpi_land_err_a = None
        self.kpi_elapsed = 0.0
        self.kpi_dropped = False
        self.replan_count = 0

    def finish_mission_log(self, note=''):
        if not self.mission_active:
            return
        duration = round(time.monotonic() - self.mission_t0, 2) if self.mission_t0 else 0.0
        self.kpi_elapsed = duration
        min_d = None if not math.isfinite(self.kpi_min_d) else round(self.kpi_min_d, 3)
        collision = (min_d is not None) and (min_d < COLLISION_DIST)
        record = {
            'timestamp': datetime.datetime.now().isoformat(timespec='seconds'),
            'csv': os.path.basename(self.mission_csv_path) if self.mission_csv_path else '',
            'auto_mission': self.mission_is_auto,
            'goal_b': [round(self.goal_b[0], 2), round(self.goal_b[1], 2)],
            'duration_s': duration,
            'min_obstacle_m': min_d,
            'max_cte_m': round(self.kpi_max_cte, 3),
            'land_err_b_m': None if self.kpi_land_err_b is None else round(self.kpi_land_err_b, 3),
            'land_err_a_m': None if self.kpi_land_err_a is None else round(self.kpi_land_err_a, 3),
            'dropped': self.kpi_dropped,
            'replans': self.replan_count,
            'collision': collision,
            'note': note,
        }
        try:
            os.makedirs(LOG_DIR, exist_ok=True)
            with open(MISSIONS_JSONL, 'a', encoding='utf-8') as f:
                f.write(json.dumps(record, ensure_ascii=False) + '\n')
        except OSError as err:
            self.get_logger().error(f'Không ghi được missions.jsonl: {err}')
        if self.mission_log is not None:
            self.mission_log.close()
            self.mission_log = None
        self.mission_active = False

    def write_log_row(self):
        if not self.mission_active or self.mission_log is None or self.pos is None:
            return
        n, e, d = self.pos
        alt = -d
        speed = math.hypot(*self.vel)
        t_s = time.monotonic() - self.mission_t0 if self.mission_t0 else 0.0
        self.kpi_elapsed = t_s
        near = self.kpi_nearest_now if self.kpi_nearest_now is not None else float('nan')
        self.mission_log.write(
            f'{t_s:.2f},{self.state},{n:.2f},{e:.2f},{alt:.2f},{speed:.2f},'
            f'{near:.2f},{self.kpi_cte_now:.3f},{self.hold[0]:.2f},{self.hold[1]:.2f},'
            f'{int(self.carrying)}\n'
        )

    # ---------- xử lý lệnh ----------
    def refuse(self, why):
        self.queue = []
        self.say(why)

    def set_goal_b(self, e, n):
        if self.state in ('FLY', 'ARRIVE', 'LANDING'):
            return self.refuse('Đợi drone treo tại chỗ hoặc đậu rồi mới đổi điểm B')
        if not fa.in_bounds(e, n, margin=1.0):
            return self.refuse('Điểm B nằm ngoài phạm vi bản đồ an toàn')
        if math.dist((e, n), A) < 2.0:
            return self.refuse('Điểm B quá gần bãi A (< 2 m)')
        c = fa.clearance(e, n, self.all_circles(), self.boxes)
        if c < fa.CLEAR:
            return self.refuse(f'Điểm B quá gần vật cản ({c:.1f} m < {fa.CLEAR:.1f} m)')
        new_b = (round(float(e), 2), round(float(n), 2))
        try:
            new_base = fa.simplify(fa.plan(A, new_b, self.all_circles(), self.boxes),
                                   self.all_circles(), self.boxes)
        except ValueError as err:
            return self.refuse(f'Không tìm được đường A* tới B mới: {err}')
        self.goal_b = new_b
        self.base = new_base
        self.say(f'Đã đặt điểm B mới: Đông {new_b[0]:.1f} m, Bắc {new_b[1]:.1f} m')

    def on_command(self, name, payload=None):
        if name == 'clear':
            self.trail.clear()
            return
        if name == 'clear_dyn':
            self.dyn_circles = []
            try:
                self.base = fa.simplify(fa.plan(A, self.goal_b, self.circles, self.boxes),
                                        self.circles, self.boxes)
            except ValueError:
                pass
            self.say('Đã xoá vật cản tạm phát hiện từ LiDAR')
            return
        if name == 'set_goal' and isinstance(payload, dict):
            self.set_goal_b(payload.get('e', 0.0), payload.get('n', 40.0))
            return
        if name == 'reset_b':
            self.set_goal_b(DEFAULT_B[0], DEFAULT_B[1])
            return

        if self.pos is None or self.pos_age() > FAILSAFE_TIMEOUT:
            return self.refuse('Chưa nhận được vị trí từ PX4 (hoặc mất kết nối PX4)')

        if name == 'auto':
            if self.state not in ('GROUND', 'HOVER'):
                return self.refuse('Bấm Dừng hoặc đợi drone rảnh rồi mới chạy tự động')
            self.start_mission_log(is_auto=True)
            self.queue = list(MISSION)
            if self.carrying:
                self.queue.remove('pick')
            self.say('Bắt đầu nhiệm vụ giao hàng tự động')
        elif name == 'rth':
            if self.state == 'GROUND':
                return self.refuse('Drone đang đậu trên mặt đất')
            self.queue = ['go_A', 'land']
            if self.state in ('FLY', 'ARRIVE', 'LANDING'):
                self.hold = self.here()
                self.state = 'HOVER'
                self.path = []
            self.say('RTH: Đang quay về điểm A khẩn cấp')
        elif name == 'stop':
            self.queue, self.target = [], None
            if self.state in ('FLY', 'ARRIVE', 'LANDING'):
                self.hold = self.here()
                self.state = 'HOVER'
                self.path = []
            self.say('Đã dừng, treo tại chỗ')
        else:
            self.queue = []                     # bấm tay thì huỷ chế độ tự động
            self.do(name)

    def do(self, name):
        on_ground = self.state == 'GROUND'
        if name == 'takeoff':
            if not on_ground:
                return self.refuse('Drone đang không đậu trên mặt đất')
            self.start_mission_log(is_auto=False)
            self.take_off(None)
        elif name in ('go_A', 'go_B'):
            goal = A if name == 'go_A' else self.goal_b
            if on_ground:
                self.start_mission_log(is_auto=False)
                self.take_off(goal)
            elif self.state in ('HOVER', 'FLY', 'ARRIVE'):
                self.fly_to(goal)
            else:
                self.refuse('Đợi drone cất hoặc hạ xong đã')
        elif name == 'land':
            if self.state not in ('HOVER', 'FLY', 'ARRIVE'):
                return self.refuse('Drone chưa ở trên không')
            if self.state == 'FLY':
                self.hold = self.here()
            self.path = []
            self.z_sp = self.pos[2]
            self.state = 'LANDING'
            self.say('Đang hạ cánh')
        elif name in ('pick', 'drop'):
            self.cargo(name)

    def cargo(self, name):
        if self.state != 'GROUND':
            return self.refuse('Hạ cánh xong mới lấy hoặc thả hàng được')
        if name == 'pick':
            if self.carrying:
                return self.refuse('Drone đang mang hàng rồi')
            gap = math.dist(self.here(), self.package)
            if gap > PICK_RADIUS:
                return self.refuse(f'Gói hàng cách {gap:.1f} m, hãy đáp ngay trên gói')
        elif not self.carrying:
            return self.refuse('Drone không mang hàng')
        topic = '/goi_hang/attach' if name == 'pick' else '/goi_hang/detach'
        try:
            subprocess.run(['gz', 'topic', '-t', topic, '-m', 'gz.msgs.Empty', '-p', ''],
                           check=True, timeout=5)
        except (OSError, subprocess.SubprocessError) as err:
            return self.refuse(f'Không gửi được lệnh tới Gazebo: {err}')
        self.carrying = name == 'pick'
        if not self.carrying:
            self.package = self.here()
            self.kpi_dropped = True
        self.say('Đã lấy hàng' if self.carrying else 'Đã thả hàng')

    def take_off(self, goal):
        self.hold = self.here()
        self.target = goal
        self.tick = 0
        self.cmd_v = (0.0, 0.0)
        self.state = 'ARMING'
        self.say('Khởi động motor')

    def route(self, goal):
        """Tính đường A* từ vị trí hiện tại tới đích (tính cả vật cản động từ LiDAR)."""
        start = self.here()
        circles = self.all_circles()
        if not self.dyn_circles:
            if goal == self.goal_b and math.dist(start, A) < 1.5:
                return self.base
            if goal == A and math.dist(start, self.goal_b) < 1.5:
                return self.base[::-1]
        path = fa.plan(start, goal, circles, self.boxes)
        return fa.simplify(path, circles, self.boxes) if len(path) > 1 else []

    def fly_to(self, goal):
        name = 'B' if goal == self.goal_b else 'A'
        self.hold, self.settled = goal, 0
        if math.dist(self.here(), goal) < 1.0:
            self.path, self.state = [], 'ARRIVE'
            return
        try:
            self.path = self.route(goal)
        except ValueError as err:
            self.hold, self.state = self.here(), 'HOVER'
            return self.refuse(f'Không tìm được đường tới {name}: {err}')
        if len(self.path) < 2:
            self.path, self.state = [], 'ARRIVE'
            return
        self.follower = fa.Follower(self.path)
        self.cmd_v = self.vel
        self.state = 'FLY'
        self.say(f'Đang bay tới {name} ({len(self.path)} điểm A*)')

    # ---------- Dynamic A* & Failsafe ----------
    def check_dynamic_replan(self):
        if self.replan_cooldown > 0:
            self.replan_cooldown -= 1
            return
        if self.timer_ticks % 8 != 0 or self.follower is None:
            return
        pts = self.scan_world_points(max_range=10.0, step=2)
        self.dyn_circles, added = fa.detect_surprise_obstacles(
            pts, self.circles, self.boxes, self.dyn_circles)
        if added > 0 and fa.is_path_blocked(
                self.path, self.follower.i, self.all_circles(), self.boxes):
            try:
                new_path = fa.simplify(
                    fa.plan(self.here(), self.hold, self.all_circles(), self.boxes),
                    self.all_circles(), self.boxes)
                if len(new_path) >= 2:
                    self.path = new_path
                    self.follower = fa.Follower(new_path)
                    self.replan_cooldown = 20
                    self.replan_count += 1
                    self.say(f'Dynamic A*: né vật cản lạ, đã tính lại đường (#{self.replan_count})')
            except ValueError:
                self.hold = self.here()
                self.state = 'HOVER'
                self.path = []
                self.queue = []
                self.say('Dynamic A*: lối đi bị chặn hoàn toàn — đã treo tại chỗ!')

    def check_failsafe(self):
        scan_lost = (self.last_scan_ts is not None) and (self.scan_age() > FAILSAFE_TIMEOUT)
        if scan_lost:
            if not self.lidar_failsafe_active and self.state in ('FLY', 'ARRIVE', 'LANDING'):
                self.lidar_failsafe_active = True
                self.queue = []
                self.hold = self.here()
                self.path = []
                self.state = 'HOVER'
                self.say('FAILSAFE: Mất tín hiệu LiDAR > 2s — đã chuyển HOVER treo tại chỗ!')
        else:
            if self.lidar_failsafe_active:
                self.lidar_failsafe_active = False
                self.say('Tín hiệu LiDAR đã phục hồi')

    # ---------- vòng điều khiển 20 Hz ----------
    def loop(self):
        self.timer_ticks += 1
        while self.commands:
            name, payload = self.commands.popleft()
            self.on_command(name, payload)

        if self.pos is not None:
            near = self.nearest_obstacle()
            self.kpi_nearest_now = near
            if near is not None and self.state in ('FLY', 'ARRIVE', 'HOVER'):
                self.kpi_min_d = min(self.kpi_min_d, near)

            self.check_failsafe()

            if self.queue and self.state in ('GROUND', 'HOVER'):
                self.do(self.queue.pop(0))

            self.control()

            if self.timer_ticks % 10 == 0:
                self.write_log_row()
            if self.timer_ticks % 5 == 0 and self.state != 'GROUND':
                self.trail.append([round(v, 2) for v in self.here()])

        if self.timer_ticks % 4 == 0:
            self.publish_snapshot()

    def control(self):
        if self.state == 'GROUND':
            return
        if self.state == 'TOUCHDOWN':           # để PX4 hạ nốt và tắt motor
            self.tick += 1
            if self.tick >= 120:
                self.state = 'GROUND'
                self.say('Đã đậu')
                # Nếu không còn bước nào trong hàng đợi thì kết thúc và lưu KPI chuyến bay
                if not self.queue:
                    self.finish_mission_log(note='Hoàn thành')
            return

        self.tick += 1
        self.publish_mode()
        n, e, d = self.pos
        hold_ne = (self.hold[1], self.hold[0])
        err = math.dist(self.here(), self.hold)

        if self.state == 'ARMING':
            self.send_sp(0.0, 0.0)
            if self.tick >= 20:
                self.cmd(176, 1.0, 6.0)
                self.cmd(400, 1.0)
                self.state = 'TAKEOFF'
        elif self.state == 'TAKEOFF':
            self.send_sp(NAN, NAN, -fly_ab.ALT, hold_ne)
            if -d < 0.3 and self.tick % 40 == 0:
                self.cmd(176, 1.0, 6.0)
                self.cmd(400, 1.0)
            if -d > fly_ab.ALT - 0.5:
                self.state = 'HOVER'
                self.say('Đã đủ độ cao')
                if self.target is not None:
                    goal, self.target = self.target, None
                    self.fly_to(goal)
        elif self.state == 'HOVER':
            self.kpi_cte_now = 0.0
            self.send_sp(NAN, NAN, -fly_ab.ALT, hold_ne)
        elif self.state == 'FLY':
            self.check_dynamic_replan()
            if self.state != 'FLY':             # có thể đã chuyển HOVER nếu bị chặn hoàn toàn
                return
            self.kpi_cte_now = self.follower.cross_track_error(e, n)
            self.kpi_max_cte = max(self.kpi_max_cte, self.kpi_cte_now)
            ve, vn = self.follower.velocity(e, n)
            vn, ve = self.smooth(vn, ve)
            vn, ve = self.brake(vn, ve)         # lớp phanh khẩn cấp bằng LiDAR
            self.cmd_v = (vn, ve)
            self.send_sp(vn, ve, -fly_ab.ALT)
            if err < 1.0:
                self.state, self.settled = 'ARRIVE', 0
        elif self.state == 'ARRIVE':
            self.kpi_cte_now = 0.0
            self.send_sp(NAN, NAN, -fly_ab.ALT, hold_ne)
            still = err < 0.2 and math.hypot(*self.vel) < 0.2
            self.settled = self.settled + 1 if still else 0
            if self.settled >= 30:
                self.state, self.path = 'HOVER', []
                self.say(f'Đã tới đích (lệch {err:.2f} m)')
        elif self.state == 'LANDING':
            alt = -d
            if alt > 1.5 or err < 0.25:
                rate = 1.5 if alt > 1.5 else 0.3
                self.z_sp = min(self.z_sp + rate * 0.05, d + (1.5 if alt > 1.5 else 0.6))
            self.send_sp(NAN, NAN, self.z_sp, hold_ne)
            if alt < 0.3:
                # Ghi nhận sai số hạ cánh tại B hoặc A
                if math.dist(self.hold, self.goal_b) < 0.5:
                    self.kpi_land_err_b = err
                elif math.dist(self.hold, A) < 0.5:
                    self.kpi_land_err_a = err
                self.cmd(21)
                self.state, self.tick = 'TOUCHDOWN', 0

    def publish_snapshot(self):
        lidar_pts = [[round(ex, 2), round(ny, 2), round(r, 2)]
                     for ex, ny, r in self.scan_world_points(max_range=12.0, step=2)]
        px4_ok = (self.pos is not None) and (self.pos_age() <= FAILSAFE_TIMEOUT)
        lidar_ok = (self.last_scan_ts is not None) and (self.scan_age() <= FAILSAFE_TIMEOUT)
        elapsed = (time.monotonic() - self.mission_t0) if (self.mission_active and self.mission_t0) else self.kpi_elapsed
        snap = {
            'state': STATES[self.state],
            'message': self.message,
            'carrying': self.carrying,
            'package': self.package,
            'goal_b': self.goal_b,
            'base': self.base,
            'path': self.path,
            'trail': list(self.trail),
            'lidar': lidar_pts,
            'dyn_obs': self.dyn_circles,
            'px4_ok': px4_ok,
            'lidar_ok': lidar_ok,
            'kpi': {
                'nearest': None if self.kpi_nearest_now is None else round(self.kpi_nearest_now, 2),
                'min_d': None if not math.isfinite(self.kpi_min_d) else round(self.kpi_min_d, 2),
                'cte': round(self.kpi_cte_now, 2),
                'max_cte': round(self.kpi_max_cte, 2),
                'land_b': None if self.kpi_land_err_b is None else round(self.kpi_land_err_b, 2),
                'land_a': None if self.kpi_land_err_a is None else round(self.kpi_land_err_a, 2),
                'elapsed': round(elapsed, 1),
                'replans': self.replan_count,
            },
            'pos': None,
        }
        if self.pos is not None:
            snap.update(pos=self.here(), alt=-self.pos[2], heading=self.heading,
                        speed=math.hypot(*self.vel))
        self.snapshot = snap

    def destroy_node(self):
        self.finish_mission_log(note='Dừng chương trình')
        super().destroy_node()


PAGE = """<!doctype html><html lang="vi"><meta charset="utf-8">
<title>Điều khiển drone giao hàng v2</title>
<style>
 body{margin:0;font:14px system-ui,sans-serif;background:#0f172a;color:#e2e8f0;
      display:flex;gap:18px;padding:14px;flex-wrap:wrap}
 .map-wrap{display:flex;flex-direction:column;gap:6px}
 canvas{background:#4d7c47;border-radius:10px;height:calc(100vh - 54px);cursor:crosshair;
        box-shadow:0 4px 20px rgba(0,0,0,.4)}
 .hint{font-size:12px;color:#94a3b8;text-align:center}
 aside{width:330px;display:flex;flex-direction:column;gap:10px}
 h1{font-size:17px;margin:0;display:flex;justify-content:space-between;align-items:center}
 .badges{display:flex;gap:6px}
 .badge{font-size:11px;padding:2px 7px;border-radius:999px;font-weight:700}
 .ok{background:#166534;color:#bbf7d0} .bad{background:#991b1b;color:#fecaca}
 .card{background:#1e293b;padding:10px 12px;border-radius:10px}
 .card h2{font-size:12px;text-transform:uppercase;letter-spacing:.05em;color:#94a3b8;margin:0 0 8px}
 dl{display:grid;grid-template-columns:auto 1fr;gap:5px 12px;margin:0}
 dt{color:#94a3b8} dd{margin:0;font-weight:600;text-align:right}
 .kpi-ok{color:#4ade80} .kpi-warn{color:#f87171}
 #msg{background:#1e293b;padding:9px 12px;border-radius:8px;margin:0;border-left:3px solid #38bdf8;
      min-height:20px}
 .grid2{display:grid;grid-template-columns:1fr 1fr;gap:7px}
 button{width:100%;padding:9px 8px;border:0;border-radius:8px;font-size:13px;font-weight:600;
        background:#334155;color:#fff;cursor:pointer}
 button:hover{filter:brightness(1.2)}
 .main{background:#2563eb;padding:11px;font-size:14px}
 .rth{background:#d97706} .stop{background:#dc2626}
</style>
<div class="map-wrap">
 <canvas id="map" width="480" height="720"></canvas>
 <div class="hint">Click lên bản đồ để đổi điểm giao hàng B · Chấm xanh lơ = LiDAR 2D · Vòng tím = vật cản lạ (Dynamic A*)</div>
</div>
<aside>
 <h1>
  <span>Drone giao hàng v2</span>
  <span class="badges">
   <span id="b_px4" class="badge bad">PX4</span>
   <span id="b_lidar" class="badge bad">LiDAR</span>
  </span>
 </h1>

 <div class="card">
  <h2>Trạng thái bay</h2>
  <dl>
   <dt>Trạng thái</dt><dd id="state">-</dd>
   <dt>Độ cao / Tốc độ</dt><dd id="altspd">-</dd>
   <dt>Vị trí (Đ, B)</dt><dd id="xy">-</dd>
   <dt>Điểm B</dt><dd id="goalb">-</dd>
   <dt>Hàng</dt><dd id="cargo">-</dd>
  </dl>
 </div>

 <div class="card">
  <h2>Chỉ số KPI (thời gian thực)</h2>
  <dl>
   <dt>Vật cản gần nhất (≥ 2m)</dt><dd id="k_mind">-</dd>
   <dt>Sai số bám đường (≤ 1m)</dt><dd id="k_cte">-</dd>
   <dt>Lệch hạ cánh B / A (≤ 0.5m)</dt><dd id="k_land">-</dd>
   <dt>Thời gian / Replan A*</dt><dd id="k_time">-</dd>
  </dl>
 </div>

 <p id="msg">Đang kết nối...</p>

 <button class="main" data-c="auto">▶ Giao hàng tự động</button>
 <div class="grid2">
  <button data-c="takeoff">🛫 Bay lên</button>
  <button data-c="land">🛬 Hạ cánh</button>
  <button data-c="go_B">📍 Đến đích B</button>
  <button data-c="go_A">🏠 Về điểm A</button>
  <button data-c="pick">📦 Lấy hàng</button>
  <button data-c="drop">📤 Thả hàng</button>
  <button class="rth" data-c="rth">⚡ RTH về A</button>
  <button class="stop" data-c="stop">⏹ Dừng / Treo</button>
  <button data-c="reset_b">↺ B mặc định</button>
  <button data-c="clear_dyn">🧹 Xoá vật cản tạm</button>
 </div>
 <button data-c="clear">Xoá vết bay</button>
</aside>
<script>
const cv=document.getElementById('map'), g=cv.getContext('2d'), S=12;
const X=e=>(e+20)*S, Y=n=>(52-n)*S, $=id=>document.getElementById(id);
let world=null;

function rect(x0,x1,y0,y1,c){g.fillStyle=c;g.fillRect(X(x0),Y(y1),(x1-x0)*S,(y1-y0)*S)}
function dot(e,n,r,c){g.fillStyle=c;g.beginPath();g.arc(X(e),Y(n),r*S,0,7);g.fill()}
function ring(e,n,r,fill,stroke){
 g.fillStyle=fill;g.strokeStyle=stroke;g.lineWidth=2;g.setLineDash([5,4]);
 g.beginPath();g.arc(X(e),Y(n),r*S,0,7);g.fill();g.stroke();g.setLineDash([]);
}
function line(p,c,dash){
 if(!p||p.length<2)return;
 g.strokeStyle=c;g.lineWidth=2.5;g.setLineDash(dash);
 g.beginPath();p.forEach((q,i)=>g[i?'lineTo':'moveTo'](X(q[0]),Y(q[1])));
 g.stroke();g.setLineDash([]);
}
function label(t,e,n){
 g.fillStyle='#fff';g.font='bold 15px system-ui';g.textAlign='center';
 g.fillText(t,X(e),Y(n)+6);
}

function draw(s){
 g.clearRect(0,0,480,720);
 rect(-19,-13,-8,52,'#38383d'); rect(-19,20,20,24,'#38383d');
 const b=s.goal_b||world.b;
 dot(0,0,1.3,'#3b82f6'); label('A',0,-2.2);
 dot(b[0],b[1],1.6,'#16a34a'); label('B',b[0],b[1]+2.4);
 world.boxes.forEach(bx=>rect(...bx,'#c08457'));
 world.circles.forEach(c=>dot(c[0],c[1],Math.max(c[2],.3),c[2]>.5?'#14532d':'#9ca3af'));
 (s.dyn_obs||[]).forEach(c=>ring(c[0],c[1],c[2],'rgba(168,85,247,0.35)','#e9d5ff'));
 line(s.base||world.base,'#93c5fd',[4,6]);
 line(s.path,'#facc15',[8,5]);
 line(s.trail,'#ef4444',[]);
 (s.lidar||[]).forEach(pt=>{
  g.fillStyle=pt[2]<2.0?'#fb7185':'#22d3ee';
  g.fillRect(X(pt[0])-1.5,Y(pt[1])-1.5,3,3);
 });
 const pk=s.carrying&&s.pos?s.pos:s.package;
 rect(pk[0]-.6,pk[0]+.6,pk[1]-.6,pk[1]+.6,'#f97316');
 if(s.pos){
  g.save();g.translate(X(s.pos[0]),Y(s.pos[1]));g.rotate(s.heading);
  g.fillStyle='#fff';g.strokeStyle='#000';g.lineWidth=1.5;g.beginPath();
  g.moveTo(0,-13);g.lineTo(9,10);g.lineTo(0,5);g.lineTo(-9,10);
  g.closePath();g.fill();g.stroke();g.restore();
 }
}

function setBadge(id,ok,txt){
 const el=$(id); el.textContent=txt; el.className='badge '+(ok?'ok':'bad');
}

async function tick(){
 try{
  if(!world) world=await (await fetch('/world')).json();
  const s=await (await fetch('/state')).json();
  if(s.state){
   draw(s);
   setBadge('b_px4',s.px4_ok,s.px4_ok?'PX4 OK':'PX4 MẤT');
   setBadge('b_lidar',s.lidar_ok,s.lidar_ok?'LiDAR OK':'LiDAR MẤT');
   $('state').textContent=s.state;
   $('msg').textContent=s.message;
   $('cargo').textContent=s.carrying?'Đang mang':'Không mang';
   $('altspd').textContent=s.pos?(s.alt.toFixed(1)+' m · '+s.speed.toFixed(1)+' m/s'):'-';
   $('xy').textContent=s.pos?(s.pos[0].toFixed(1)+', '+s.pos[1].toFixed(1)):'Chờ PX4';
   const gb=s.goal_b||world.b;
   $('goalb').textContent=gb[0].toFixed(1)+', '+gb[1].toFixed(1);

   const k=s.kpi||{};
   const mdEl=$('k_mind');
   if(k.min_d!=null){
    mdEl.textContent=(k.nearest!=null?k.nearest.toFixed(2)+'m (min ':'(min ')+k.min_d.toFixed(2)+'m)';
    mdEl.className=k.min_d>=2.0?'kpi-ok':'kpi-warn';
   }else{
    mdEl.textContent=k.nearest!=null?k.nearest.toFixed(2)+' m':'-';
    mdEl.className='';
   }
   const cteEl=$('k_cte');
   cteEl.textContent=k.cte.toFixed(2)+'m (max '+k.max_cte.toFixed(2)+'m)';
   cteEl.className=k.max_cte<=1.0?'kpi-ok':'kpi-warn';

   const lb=k.land_b!=null?k.land_b.toFixed(2)+'m':'-';
   const la=k.land_a!=null?k.land_a.toFixed(2)+'m':'-';
   const landEl=$('k_land');
   landEl.textContent=lb+' / '+la;
   const landOk=(k.land_b==null||k.land_b<=0.5)&&(k.land_a==null||k.land_a<=0.5);
   landEl.className=(k.land_b!=null||k.land_a!=null)?(landOk?'kpi-ok':'kpi-warn'):'';

   $('k_time').textContent=k.elapsed.toFixed(1)+' s · '+k.replans+' lần';
  }
 }catch(e){$('msg').textContent='Mất kết nối với dieu_khien.py'}
 setTimeout(tick,200);
}

cv.addEventListener('click',ev=>{
 const r=cv.getBoundingClientRect();
 const px=(ev.clientX-r.left)*(cv.width/r.width);
 const py=(ev.clientY-r.top)*(cv.height/r.height);
 const east=px/S-20, north=52-py/S;
 fetch('/set_goal',{method:'POST',headers:{'X-GCS':'1','Content-Type':'application/json'},
  body:JSON.stringify({e:east,n:north})});
});

document.querySelectorAll('button').forEach(b=>b.onclick=()=>
 fetch('/cmd/'+b.dataset.c,{method:'POST',headers:{'X-GCS':'1'}}));
tick();
</script></html>"""


def serve(node):
    names = {'auto', 'takeoff', 'go_A', 'go_B', 'land', 'pick', 'drop',
             'stop', 'rth', 'clear', 'clear_dyn', 'reset_b'}
    world = {'circles': node.circles, 'boxes': node.boxes, 'base': node.base, 'b': node.goal_b}

    class Handler(BaseHTTPRequestHandler):
        def reply(self, body, kind='application/json', code=200):
            data = body.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', kind + '; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/':
                self.reply(PAGE, 'text/html')
            elif self.path == '/world':
                self.reply(json.dumps(world))
            elif self.path == '/state':
                self.reply(json.dumps(node.snapshot))
            else:
                self.reply('{}', code=404)

        def do_POST(self):
            if self.headers.get('X-GCS') != '1':
                return self.reply('{}', code=400)
            if self.path == '/set_goal':
                length = int(self.headers.get('Content-Length', '0') or 0)
                raw = self.rfile.read(length) if length > 0 else b'{}'
                try:
                    data = json.loads(raw.decode('utf-8'))
                except (ValueError, UnicodeDecodeError):
                    return self.reply('{}', code=400)
                node.commands.append(('set_goal', data))
                return self.reply('{}')
            name = self.path.removeprefix('/cmd/')
            if name not in names:
                return self.reply('{}', code=400)
            node.commands.append((name, None))
            self.reply('{}')

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main():
    fly_ab.rclpy.init()
    node = GCS()
    serve(node)
    print(f'Mở trình duyệt: http://localhost:{PORT}')
    try:
        fly_ab.rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    fly_ab.rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Bay từ A đến B theo đường A* (hỗ trợ Dynamic A* né vật cản lạ từ LiDAR),
thả gói hàng ở B rồi bay về A.

Cần đặt cùng thư mục với fly_ab.py và make_city_world.py.
Chạy:      python3 fly_astar.py
Xem đường: python3 fly_astar.py --plan   (chỉ tính và vẽ, không cần ROS 2)
"""
import heapq
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import make_city_world as world

try:
    import fly_ab
    ALT = fly_ab.ALT
    DEFAULT_GOAL_E, DEFAULT_GOAL_N = fly_ab.GOAL_E, fly_ab.GOAL_N
except ImportError:
    fly_ab = None
    ALT = 5.0
    DEFAULT_GOAL_E, DEFAULT_GOAL_N = 0.0, 40.0

RES = 0.25                       # cạnh một ô lưới (m)
X_MIN, X_MAX = -20.0, 20.0       # phạm vi bản đồ, x = Đông
Y_MIN, Y_MAX = -8.0, 52.0        # y = Bắc
CLEAR = 2.0                      # cách vật cản tối thiểu (m), theo KPI >= 2 m
V_MAX = 4.0                      # tốc độ trên đoạn thẳng (m/s)
A_BRAKE = 1.2                    # giảm tốc trước khúc cua (m/s^2)
LOOK = 2.0                       # bám điểm phía trước cách bao xa (m)
MAP_PNG = os.path.expanduser('~/map_2d.png')
DROP_CMD = ['gz', 'topic', '-t', '/goi_hang/detach', '-m', 'gz.msgs.Empty', '-p', '']
WAIT_DROP = 8.0                  # chờ ở B cho drone đáp hẳn rồi mới thả (s)
WAIT_UP = 3.0                    # thả xong chờ thêm rồi mới cất cánh (s)


# ---------- bản đồ & vật cản ----------
def load_obstacles(alt=ALT):
    """Đọc các vật thể có va chạm ở độ cao bay, chiếu xuống mặt phẳng."""
    circles, boxes = [], []
    for xml in world.build_items():
        m = ET.fromstring(xml)
        x, y, _, _, _, yaw = map(float, m.find('pose').text.split())
        c, s = math.cos(yaw), math.sin(yaw)
        for col in m.iter('collision'):
            px, py, pz = list(map(float, col.find('pose').text.split()))[:3]
            cx, cy = x + px * c - py * s, y + px * s + py * c
            g = col.find('geometry')[0]
            if g.tag == 'box':
                sx, sy, sz = map(float, g.find('size').text.split())
                if pz + sz / 2 < alt - 1:
                    continue
                if abs(s) > 0.5:
                    sx, sy = sy, sx
                boxes.append((cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2))
            else:
                r = float(g.find('radius').text)
                half = r if g.tag == 'sphere' else float(g.find('length').text) / 2
                if pz + half >= alt - 1 and pz - half <= alt + 1:
                    circles.append((cx, cy, r))
    return circles, boxes


def clearance(x, y, circles, boxes):
    """Khoảng cách nhỏ nhất từ (x, y) tới bề mặt mọi vật cản."""
    d = [math.hypot(x - a, y - b) - r for a, b, r in circles]
    d += [math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1))
          for x0, x1, y0, y1 in boxes]
    return min(d, default=99.0)


def in_bounds(x, y, margin=0.5):
    return (X_MIN + margin <= x <= X_MAX - margin
            and Y_MIN + margin <= y <= Y_MAX - margin)


# ---------- phát hiện vật cản lạ cho Dynamic A* ----------
def detect_surprise_obstacles(scan_pts, static_circles, static_boxes,
                              dyn_circles, static_margin=0.65,
                              cluster_dist=1.2, min_pts=2, max_dyn=25):
    """Lọc các điểm LiDAR KHÔNG thuộc bản đồ tĩnh, gom cụm thành vật cản tròn mới.

    Trả về (danh_sách_dyn_circles_mới, số_vật_cản_mới_thêm).
    """
    novel = []
    for ex, ny, r in scan_pts:
        if r > 10.0 or not in_bounds(ex, ny, margin=0.2):
            continue
        if clearance(ex, ny, static_circles, static_boxes) <= static_margin:
            continue
        # bỏ qua nếu đã nằm trong vùng vật cản động hiện có
        if any(math.hypot(ex - cx, ny - cy) <= cr + 0.5 for cx, cy, cr in dyn_circles):
            continue
        novel.append((ex, ny))

    if len(novel) < min_pts:
        return dyn_circles, 0

    # gom cụm đơn giản theo khoảng cách
    clusters = []
    for pt in novel:
        placed = False
        for cl in clusters:
            if math.hypot(pt[0] - cl[0][0], pt[1] - cl[0][1]) <= cluster_dist:
                cl.append(pt)
                placed = True
                break
        if not placed:
            clusters.append([pt])

    updated = list(dyn_circles)
    added = 0
    for cl in clusters:
        if len(cl) < min_pts:
            continue
        cx = sum(p[0] for p in cl) / len(cl)
        cy = sum(p[1] for p in cl) / len(cl)
        rad = max(0.45, min(2.0, max(math.hypot(p[0] - cx, p[1] - cy) for p in cl) + 0.25))
        # gộp nếu sát một vật cản động cũ
        merged = False
        for idx, (ox, oy, orad) in enumerate(updated):
            if math.hypot(cx - ox, cy - oy) <= orad + rad + 0.4:
                nx = (ox + cx) / 2
                ny = (oy + cy) / 2
                nrad = min(2.2, max(orad, rad, math.hypot(cx - ox, cy - oy) / 2 + 0.35))
                updated[idx] = (round(nx, 2), round(ny, 2), round(nrad, 2))
                merged = True
                break
        if not merged:
            updated.append((round(cx, 2), round(cy, 2), round(rad, 2)))
            added += 1

    if len(updated) > max_dyn:
        updated = updated[-max_dyn:]
    return updated, added


def segment_free(a, b, circles, boxes, min_clear=CLEAR):
    """Kiểm tra đoạn thẳng a -> b có giữ khoảng cách >= min_clear không."""
    dist = math.dist(a, b)
    steps = max(1, int(dist / 0.25) + 1)
    for i in range(steps + 1):
        t = i / steps
        x = a[0] + (b[0] - a[0]) * t
        y = a[1] + (b[1] - a[1]) * t
        if clearance(x, y, circles, boxes) < min_clear:
            return False
    return True


def is_path_blocked(path, current_idx, circles, boxes, min_clear=CLEAR - 0.15):
    """Kiểm tra phần đường còn lại từ current_idx trở đi có bị vật cản mới chắn không."""
    if not path or len(path) < 2:
        return False
    start_i = max(0, min(current_idx, len(path) - 2))
    for k in range(start_i, len(path) - 1):
        if not segment_free(path[k], path[k + 1], circles, boxes, min_clear=min_clear):
            return True
    return False


# ---------- A* ----------
def plan(start, goal, circles, boxes, min_clear=CLEAR):
    """Tìm đường A* trên lưới 2D. Nếu start đang hơi sát vật cản (khi replan),
    cho phép thoát ra khỏi ô start rồi vẫn yêu cầu >= min_clear ở các ô tiếp theo."""
    nx = int((X_MAX - X_MIN) / RES) + 1
    ny = int((Y_MAX - Y_MIN) / RES) + 1
    cache = {}

    def pos(n):
        return X_MIN + n[0] * RES, Y_MIN + n[1] * RES

    def clear_at(n):
        if n not in cache:
            cache[n] = clearance(*pos(n), circles, boxes)
        return cache[n]

    def node(p):
        ix = max(0, min(nx - 1, round((p[0] - X_MIN) / RES)))
        iy = max(0, min(ny - 1, round((p[1] - Y_MIN) / RES)))
        return ix, iy

    s, g = node(start), node(goal)
    if clear_at(g) < min_clear:
        raise ValueError(f'Điểm đích quá gần vật cản ({clear_at(g):.2f} m < {min_clear:.2f} m).')

    start_c = clear_at(s)
    best, parent = {s: 0.0}, {s: None}
    queue = [(0.0, s)]
    while queue:
        _, n = heapq.heappop(queue)
        if n == g:
            break
        cur_c = clear_at(n)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                m = (n[0] + dx, n[1] + dy)
                if m == n or not (0 <= m[0] < nx and 0 <= m[1] < ny):
                    continue
                c = clear_at(m)
                if c < min_clear:
                    # cho phép rời khỏi vùng start nếu drone lỡ đang gần vật cản hơn min_clear
                    if not (start_c < min_clear and c > cur_c and c >= 0.8):
                        continue
                # đi sát vật cản bị "phạt" nhẹ để đường nằm giữa lối đi
                cost = best[n] + math.hypot(dx, dy) * RES * (1 + max(0.0, min_clear + 1 - c))
                if cost < best.get(m, float('inf')):
                    best[m], parent[m] = cost, n
                    heapq.heappush(queue, (cost + math.dist(pos(m), goal), m))
    if g not in parent:
        raise ValueError('A* không tìm được đường đi an toàn tới đích.')
    path = []
    while g is not None:
        path.append(pos(g))
        g = parent[g]
    return path[::-1]


def simplify(path, circles, boxes, min_clear=CLEAR):
    """Bỏ các điểm thừa: nối thẳng nếu đoạn nối vẫn đủ xa vật cản."""
    if len(path) <= 2:
        return path
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not segment_free(path[i], path[j], circles, boxes, min_clear):
            j -= 1
        out.append(path[j])
        i = j
    return out


def draw(path, circles, boxes, track=(), dyn_circles=()):
    """Vẽ bản đồ 2D nhìn từ trên xuống."""
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('Chưa có matplotlib, bỏ qua phần vẽ bản đồ.')
        return
    fig, ax = plt.subplots(figsize=(6, 8.5))
    for x0, x1, y0, y1 in boxes:
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color='#b5651d'))
    for x, y, r in circles:
        ax.add_patch(plt.Circle((x, y), r, color='#2e7d32'))
    for x, y, r in dyn_circles:
        ax.add_patch(plt.Circle((x, y), r, color='#9333ea', alpha=0.5))
    ax.plot(*zip(*path), '--o', color='#1565c0', label='Đường A*')
    if track:
        ax.plot(*zip(*track), color='#d32f2f', label='Đường bay thật')
    ax.text(*path[0], ' A', fontsize=14)
    ax.text(*path[-1], ' B', fontsize=14)
    ax.set(xlim=(X_MIN, X_MAX), ylim=(Y_MIN, Y_MAX), aspect='equal',
           xlabel='Đông (m)', ylabel='Bắc (m)', title='Bản đồ 2D khu phố')
    ax.legend(loc='lower left')
    fig.savefig(MAP_PNG, dpi=130)
    plt.close(fig)
    print(f'Đã lưu bản đồ: {MAP_PNG}')


# ---------- bám đường & đo sai số bám đường ----------
class Follower:
    def __init__(self, path):
        self.path = path
        self.i = 0                      # đang đi trên đoạn i -> i+1
        self.corner = [V_MAX] * len(path)
        self.corner[-1] = 0.5
        for k in range(1, len(path) - 1):
            a, b, c = path[k - 1], path[k], path[k + 1]
            turn = abs(math.remainder(
                math.atan2(c[1] - b[1], c[0] - b[0])
                - math.atan2(b[1] - a[1], b[0] - a[0]), math.tau))
            self.corner[k] = max(1.2, V_MAX * (1 - turn / (math.pi / 2)))

    def cross_track_error(self, x, y):
        """Khoảng cách vuông góc từ vị trí hiện tại (x, y) tới đoạn đường đang bám (m)."""
        if len(self.path) < 2:
            return 0.0
        a, b = self.path[self.i], self.path[self.i + 1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg2 = dx * dx + dy * dy
        if seg2 < 1e-9:
            return math.hypot(x - a[0], y - a[1])
        t = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / seg2))
        px, py = a[0] + t * dx, a[1] + t * dy
        return math.hypot(x - px, y - py)

    def velocity(self, x, y):
        """Trả về (v Đông, v Bắc)."""
        while True:
            a, b = self.path[self.i], self.path[self.i + 1]
            length = math.dist(a, b)
            if length < 1e-6:
                if self.i < len(self.path) - 2:
                    self.i += 1
                    continue
                return 0.0, 0.0
            ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
            along = (x - a[0]) * ux + (y - a[1]) * uy
            left = length - along
            if left < 0.8 and self.i < len(self.path) - 2:
                self.i += 1
                continue
            break
        # tốc độ: đủ chậm để kịp các khúc cua và điểm cuối phía trước
        speed, d = V_MAX, max(0.0, left)
        for k in range(self.i + 1, len(self.path)):
            speed = min(speed, math.sqrt(self.corner[k] ** 2 + 2 * A_BRAKE * d))
            if k + 1 < len(self.path):
                d += math.dist(self.path[k], self.path[k + 1])
        t = min(length, max(0.0, along) + LOOK)
        tx, ty = a[0] + ux * t - x, a[1] + uy * t - y
        norm = math.hypot(tx, ty) or 1.0
        return speed * tx / norm, speed * ty / norm


if fly_ab is not None:
    class FlyAStar(fly_ab.FlyAB):
        def __init__(self, path, circles, boxes):
            super().__init__()
            self.base_path = path
            self.circles = circles
            self.boxes = boxes
            self.dyn_circles = []
            self.path = path
            self.follower = Follower(path)
            self.track = []
            self.phase = 'DI'               # DI -> THA -> VE
            self.wait = 0                   # đếm chu kỳ 20 Hz khi đang đậu ở B
            self.max_cte = 0.0
            self.replan_cooldown = 0

        def all_circles(self):
            return self.circles + self.dyn_circles

        def loop(self):
            if self.state != 'LAND' or self.phase == 'VE':
                super().loop()
                return
            self.wait += 1
            if self.phase == 'DI' and self.wait >= WAIT_DROP * 20:
                self.wait = 0
                if self.drop():
                    self.phase = 'THA'
            elif self.phase == 'THA' and self.wait >= WAIT_UP * 20:
                self.go_home()

        def drop(self):
            """Gửi lệnh nhả gói. Lỗi thì đứng yên ở B và thử lại sau."""
            try:
                subprocess.run(DROP_CMD, check=True, timeout=5)
            except (OSError, subprocess.SubprocessError) as err:
                self.get_logger().error(f'Không gửi được lệnh thả: {err}. Sẽ thử lại.')
                return False
            self.get_logger().info('Đã gửi lệnh thả hàng')
            return True

        def go_home(self):
            """Đổi đích về A, tính đường về và cất cánh lại."""
            goal = self.base_path[0]
            fly_ab.GOAL_E, fly_ab.GOAL_N = goal
            try:
                path = simplify(plan(self.base_path[-1], goal, self.all_circles(), self.boxes),
                                self.all_circles(), self.boxes)
            except ValueError:
                path = self.base_path[::-1]
            self.path = path
            self.follower = Follower(path)
            self.phase = 'VE'
            self.state = 'INIT'
            self.tick = 0
            self.side, self.settled = 0, 0
            self.cmd_v = (0.0, 0.0)
            self.z_sp = -fly_ab.ALT
            self.min_d, self.t0 = float('inf'), None
            self.get_logger().info('Bắt đầu quay về A')

        def cruise(self, n, e):
            hits = self.hits()
            if hits:
                self.min_d = min(self.min_d, min(r for r, _ in hits))
            self.track.append((e, n))
            cte = self.follower.cross_track_error(e, n)
            self.max_cte = max(self.max_cte, cte)

            # Dynamic A*: kiểm tra vật cản lạ từ LiDAR mỗi ~0.5 s
            if self.replan_cooldown > 0:
                self.replan_cooldown -= 1
            elif self.tick % 10 == 0:
                pts = self.scan_world_points(max_range=10.0, step=2)
                self.dyn_circles, added = detect_surprise_obstacles(
                    pts, self.circles, self.boxes, self.dyn_circles)
                if added > 0 and is_path_blocked(
                        self.path, self.follower.i, self.all_circles(), self.boxes):
                    goal = (fly_ab.GOAL_E, fly_ab.GOAL_N)
                    try:
                        new_path = simplify(
                            plan((e, n), goal, self.all_circles(), self.boxes),
                            self.all_circles(), self.boxes)
                        self.path = new_path
                        self.follower = Follower(new_path)
                        self.replan_cooldown = 20
                        self.get_logger().info(
                            f'Dynamic A*: phát hiện vật cản lạ, đã tính lại đường ({len(new_path)} điểm)')
                    except ValueError as err:
                        self.get_logger().warn(f'Dynamic A* không tìm được đường vòng: {err}')

            ve, vn = self.follower.velocity(e, n)
            return vn, ve, math.hypot(fly_ab.GOAL_N - n, fly_ab.GOAL_E - e)


def main():
    circles, boxes = load_obstacles()
    start, goal = (0.0, 0.0), (DEFAULT_GOAL_E, DEFAULT_GOAL_N)
    try:
        path = simplify(plan(start, goal, circles, boxes), circles, boxes)
    except ValueError as err:
        sys.exit(str(err))
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    print(f'Đường A*: {len(path)} điểm, dài {length:.1f} m')
    draw(path, circles, boxes)
    if '--plan' in sys.argv:
        return
    if fly_ab is None:
        sys.exit('Không tìm thấy ROS 2 (rclpy/px4_msgs). Chỉ dùng được chế độ --plan trên máy này.')
    fly_ab.rclpy.init()
    node = FlyAStar(path, circles, boxes)
    try:
        fly_ab.rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    draw(node.path, circles, boxes, node.track, node.dyn_circles)
    node.destroy_node()
    fly_ab.rclpy.shutdown()


if __name__ == '__main__':
    main()

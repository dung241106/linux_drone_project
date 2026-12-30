#!/usr/bin/env python3
"""Tạo world "khu phố giao hàng" cho PX4 + Gazebo.

Script đọc default.sdf của PX4, thêm đường, nhà, cây, cột đèn, xe, bãi đáp
rồi ghi ra obstacles.sdf (giữ tên world cũ là "obstacles" nên các lệnh
cầu nối LiDAR không phải đổi).

Hệ toạ độ Gazebo: x = hướng Đông, y = hướng Bắc.
Điểm A (xuất phát) = (0, 0). Điểm B (giao hàng mặc định) = (0, 40).

Chạy:  python3 make_city_world.py
"""
import math
import os
import random
import re
import shutil
import sys

WORLD_DIR = os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/worlds')
SRC = os.path.join(WORLD_DIR, 'default.sdf')
DST = os.path.join(WORLD_DIR, 'obstacles.sdf')
WORLD_NAME = 'obstacles'

_n = 0


def uid(prefix):
    global _n
    _n += 1
    return f'{prefix}_{_n}'


def col(c):
    return f'{c[0]} {c[1]} {c[2]} 1'


def geom(kind, size):
    if kind == 'box':
        return f'<box><size>{size[0]} {size[1]} {size[2]}</size></box>'
    if kind == 'cyl':      # size = (bán kính, chiều dài)
        return f'<cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder>'
    return f'<sphere><radius>{size[0]}</radius></sphere>'


def model(name, x, y, z, yaw, parts):
    """parts: danh sách (kiểu, pose cục bộ, kích thước, màu, có va chạm?)."""
    out = [f'<model name="{name}"><static>true</static>',
           f'<pose>{x} {y} {z} 0 0 {yaw}</pose><link name="link">']
    for i, (kind, p, size, color, collide) in enumerate(parts):
        pose = ' '.join(str(round(v, 3)) for v in p)
        g = geom(kind, size)
        if collide:
            out.append(f'<collision name="c{i}"><pose>{pose}</pose>'
                       f'<geometry>{g}</geometry></collision>')
        out.append(f'<visual name="v{i}"><pose>{pose}</pose><geometry>{g}</geometry>'
                   f'<material><ambient>{col(color)}</ambient>'
                   f'<diffuse>{col(color)}</diffuse></material></visual>')
    out.append('</link></model>')
    return '\n'.join(out)


# ------------------------------------------------------------ các vật thể
def flat(name, x, y, sx, sy, zc, color, h=0.01):
    """Tấm phẳng (cỏ, đường, vạch kẻ) - chỉ để nhìn, không va chạm."""
    return model(name, x, y, zc, 0, [('box', (0, 0, 0, 0, 0, 0), (sx, sy, h), color, False)])


def house(x, y, sx, sy, h, yaw, wall, roof):
    """Nhà 2 tầng. Cửa và cửa sổ nằm ở mặt +x cục bộ; yaw quay mặt đó về hướng mong muốn
    (0 = hướng Đông, pi = hướng Tây, pi/2 = hướng Bắc, -pi/2 = hướng Nam)."""
    win = (0.55, 0.7, 0.85)
    parts = [
        ('box', (0, 0, h / 2, 0, 0, 0), (sx, sy, h), wall, True),
        ('box', (0, 0, h + 0.15, 0, 0, 0), (sx + 0.6, sy + 0.6, 0.3), roof, False),
        ('box', (sx * 0.25, sy * 0.25, h + 0.9, 0, 0, 0), (0.6, 0.6, 1.8), (0.45, 0.45, 0.45), False),
        ('box', (sx / 2 + 0.03, 0, 1.0, 0, 0, 0), (0.08, 1.0, 2.0), (0.4, 0.25, 0.12), False),
    ]
    for dy in (-0.3, 0.3):
        parts.append(('box', (sx / 2 + 0.03, sy * dy * 1.6, 1.8, 0, 0, 0), (0.08, 1.2, 1.2), win, False))
    for dy in (-0.3, 0.0, 0.3):
        parts.append(('box', (sx / 2 + 0.03, sy * dy * 1.6, 5.0, 0, 0, 0), (0.08, 1.2, 1.2), win, False))
    return model(uid('nha'), x, y, 0, yaw, parts)


def tree(x, y, s=1.0):
    trunk = (0.4, 0.27, 0.15)
    leaf = random.choice([(0.18, 0.5, 0.2), (0.22, 0.55, 0.25), (0.15, 0.45, 0.18)])
    parts = [
        ('cyl', (0, 0, 1.5 * s, 0, 0, 0), (0.2 * s, 3.0 * s), trunk, True),
        ('sph', (0, 0, 4.2 * s, 0, 0, 0), (1.6 * s,), leaf, True),
        ('sph', (0.5 * s, 0.3 * s, 5.2 * s, 0, 0, 0), (1.1 * s,), leaf, True),
    ]
    return model(uid('cay'), x, y, 0, 0, parts)


def pole(x, y):
    gray = (0.5, 0.5, 0.52)
    parts = [
        ('cyl', (0, 0, 3.5, 0, 0, 0), (0.15, 7.0), gray, True),
        ('box', (0.5, 0, 6.9, 0, 0, 0), (1.0, 0.08, 0.08), gray, False),
        ('box', (0.95, 0, 6.8, 0, 0, 0), (0.3, 0.2, 0.1), (1.0, 0.9, 0.5), False),
    ]
    return model(uid('cot_den'), x, y, 0, 0, parts)


def car(x, y, yaw, color):
    dark = (0.08, 0.08, 0.08)
    parts = [
        ('box', (0, 0, 0.6, 0, 0, 0), (4.2, 1.8, 0.8), color, True),
        ('box', (-0.2, 0, 1.2, 0, 0, 0), (2.2, 1.6, 0.7), (0.7, 0.8, 0.9), False),
    ]
    for wx in (-1.3, 1.3):
        for wy in (-0.9, 0.9):
            parts.append(('cyl', (wx, wy, 0.32, math.pi / 2, 0, 0), (0.32, 0.25), dark, False))
    return model(uid('xe'), x, y, 0, yaw, parts)


def pad_A(x, y):
    parts = [('cyl', (0, 0, 0.03, 0, 0, 0), (1.3, 0.01), (0.85, 0.85, 0.85), False),
             ('cyl', (0, 0, 0.04, 0, 0, 0), (0.9, 0.01), (0.25, 0.45, 0.85), False)]
    return model('bai_A', x, y, 0, 0, parts)


def pad_B(x, y):
    white = (1.0, 1.0, 1.0)
    parts = [('cyl', (0, 0, 0.03, 0, 0, 0), (1.6, 0.01), (0.15, 0.7, 0.3), False),
             ('box', (-0.45, 0, 0.045, 0, 0, 0), (0.18, 1.2, 0.01), white, False),
             ('box', (0.45, 0, 0.045, 0, 0, 0), (0.18, 1.2, 0.01), white, False),
             ('box', (0, 0, 0.045, 0, 0, 0), (0.9, 0.18, 0.01), white, False)]
    return model('bai_B', x, y, 0, 0, parts)


# ------------------------------------------------------------ bố cục khu phố
def build_items():
    global _n
    random.seed(7)          # cố định để world giống nhau mỗi lần gọi
    _n = 0
    items = []
    # nền cỏ, đường
    items.append(flat('co', 0, 25, 120, 140, 0.01, (0.35, 0.6, 0.3), 0.02))
    road = (0.22, 0.22, 0.24)
    items.append(flat('duong_chinh', -16, 25, 6, 85, 0.025, road))
    items.append(flat('duong_ngang', 1.5, 22, 41, 4, 0.025, road))
    items.append(flat('via_he', -12.3, 25, 1.6, 85, 0.025, (0.6, 0.6, 0.6)))
    for k in range(-14, 66, 5):          # vạch kẻ giữa đường chính
        items.append(flat(uid('vach'), -16, k, 0.15, 2.0, 0.035, (0.95, 0.95, 0.9)))
    for k in range(-16, 20, 5):          # vạch kẻ đường ngang
        items.append(flat(uid('vach'), k + 4, 22, 2.0, 0.15, 0.035, (0.95, 0.95, 0.9)))

    # nhà: phía Tây quay mặt về hướng Đông, phía Đông quay về hướng Tây
    items.append(house(-8, 12, 6, 8, 7, 0, (0.93, 0.87, 0.75), (0.55, 0.2, 0.15)))
    items.append(house(-8, 33, 7, 7, 7, 0, (0.8, 0.88, 0.93), (0.3, 0.3, 0.4)))
    items.append(house(9, 12, 7, 8, 7, math.pi, (0.95, 0.8, 0.7), (0.4, 0.2, 0.2)))
    items.append(house(10, 33, 8, 7, 7, math.pi, (0.85, 0.93, 0.8), (0.25, 0.35, 0.3)))
    items.append(house(0, 48, 7, 8, 7, -math.pi / 2, (0.97, 0.93, 0.85), (0.6, 0.25, 0.15)))

    # vật cản nằm trên đường bay A -> B (cây và cột điện)
    items.append(tree(1.5, 9, 1.0))
    items.append(tree(-2.5, 17, 1.0))
    items.append(pole(0.8, 25))
    items.append(tree(2.5, 28.5, 1.1))
    items.append(pole(-1.0, 33))
    items.append(tree(3.5, 35, 0.9))

    # cây trang trí hai bên
    for yy in range(-6, 62, 9):
        items.append(tree(-20 + random.uniform(-0.8, 0.8), yy + random.uniform(-1, 1),
                          random.uniform(0.9, 1.3)))
    for yy in range(0, 60, 11):
        items.append(tree(18 + random.uniform(-1, 1.5), yy + random.uniform(-1, 1),
                          random.uniform(0.9, 1.3)))

    # cột đèn dọc vỉa hè
    for yy in (4, 16, 28, 40, 52):
        items.append(pole(-12.2, yy))

    # xe đỗ trên đường chính
    items.append(car(-14.6, 8, math.pi / 2, (0.75, 0.15, 0.15)))
    items.append(car(-17.4, 30, math.pi / 2, (0.15, 0.3, 0.7)))
    items.append(car(-14.6, 46, math.pi / 2, (0.9, 0.9, 0.9)))

    # bãi đáp
    items.append(pad_A(0, 0))
    items.append(pad_B(0, 40))
    return items


def main():
    if not os.path.exists(SRC):
        sys.exit(f'Không tìm thấy {SRC}. Kiểm tra lại thư mục PX4-Autopilot.')
    text = open(SRC, encoding='utf-8').read()
    text = re.sub(r'<world name="[^"]*">', f'<world name="{WORLD_NAME}">', text, count=1)
    idx = text.rfind('</world>')
    if idx < 0:
        sys.exit('default.sdf không có thẻ </world>, không thể chèn vật thể.')
    items = build_items()
    new = text[:idx] + '\n<!-- ===== khu pho giao hang (make_city_world.py) ===== -->\n' \
        + '\n'.join(items) + '\n' + text[idx:]
    if os.path.exists(DST):
        shutil.copy(DST, DST + '.bak')
        print(f'Đã sao lưu world cũ: {DST}.bak')
    open(DST, 'w', encoding='utf-8').write(new)
    print(f'Đã tạo {DST} với {len(items)} vật thể.')
    print('Điểm A = (0, 0), điểm B mặc định = (0, 40).')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Thêm gói hàng tại bãi A, cơ cấu giữ/nhả (DetachableJoint) và tăng lực motor.

Mặc định v2:
  - Khối lượng gói hàng: 1.0 kg (đạt KPI đề tài >= 1 kg)
  - Hệ số lực đẩy motor: 2.2x bản gốc x500 (đủ dự phòng khi mang 1 kg)

Chạy:
  python3 setup_payload.py                    # 1.0 kg, motor 2.2x
  python3 setup_payload.py --mass 0.5         # đổi nhanh khối lượng gói hàng
  python3 setup_payload.py --motor-scale 2.5  # tuỳ chỉnh hệ số lực đẩy motor
  python3 setup_payload.py --remove           # gỡ bỏ và khôi phục bản gốc

Lưu ý: chạy lại make_city_world.py thì phải chạy lại script này.
"""
import argparse
import os
import re
import shutil
import sys
import xml.dom.minidom

GZ = os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz')
DRONE = os.path.join(GZ, 'models/x500_lidar_2d/model.sdf')
WORLD = os.path.join(GZ, 'worlds/obstacles.sdf')
MOTORS = os.path.join(GZ, 'models/x500/model.sdf')   # nơi khai báo 4 motor

DEFAULT_MASS = 1.0                # kg (KPI đề tài: >= 1.0 kg)
DEFAULT_MOTOR_SCALE = 2.2         # hệ số nhân motorConstant cho 4 motor
SX, SY, SZ = 0.18, 0.18, 0.12     # kích thước gói (m)
K_GOC = 8.54858e-06               # hằng số lực đẩy gốc của x500
BEGIN, END = '<!-- payload:begin -->', '<!-- payload:end -->'

PLUGIN = """
<plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
  <parent_link>base_link</parent_link>
  <child_model>goi_hang</child_model>
  <child_link>link</child_link>
  <detach_topic>/goi_hang/detach</detach_topic>
  <attach_topic>/goi_hang/attach</attach_topic>
</plugin>
"""


def package(mass):
    ixx = mass / 12 * (SY ** 2 + SZ ** 2)
    iyy = mass / 12 * (SX ** 2 + SZ ** 2)
    izz = mass / 12 * (SX ** 2 + SY ** 2)
    box = f'<geometry><box><size>{SX} {SY} {SZ}</size></box></geometry>'
    return f"""
<model name="goi_hang">
  <pose>0 0 {SZ / 2 + 0.01} 0 0 0</pose>
  <link name="link">
    <inertial><mass>{mass:.3f}</mass><inertia>
      <ixx>{ixx:.6f}</ixx><iyy>{iyy:.6f}</iyy><izz>{izz:.6f}</izz>
      <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
    <collision name="c">{box}</collision>
    <visual name="v">{box}
      <material><ambient>0.9 0.5 0.1 1</ambient><diffuse>0.9 0.5 0.1 1</diffuse></material>
    </visual>
  </link>
</model>
"""


def edit(path, closing_tag, content):
    if not os.path.exists(path):
        sys.exit(f'Không tìm thấy {path}')
    text = open(path, encoding='utf-8').read()
    text = re.sub(f'{BEGIN}.*?{END}\n?', '', text, flags=re.S)   # bỏ bản cũ
    if content:
        i = text.rfind(closing_tag)
        if i < 0:
            sys.exit(f'{path} không có thẻ {closing_tag}')
        text = text[:i] + f'{BEGIN}{content}{END}\n' + text[i:]
    xml.dom.minidom.parseString(text)          # kiểm tra file vẫn hợp lệ
    if not os.path.exists(path + '.goc'):
        shutil.copy(path, path + '.goc')       # giữ bản gốc an toàn
    open(path, 'w', encoding='utf-8').write(text)
    print('Đã cập nhật', path)


def set_motors(k_str):
    """Đặt motorConstant cho cả 4 motor."""
    if not os.path.exists(MOTORS):
        sys.exit(f'Không tìm thấy {MOTORS}')
    text = open(MOTORS, encoding='utf-8').read()
    text, n = re.subn(r'<motorConstant>[^<]*</motorConstant>',
                      f'<motorConstant>{k_str}</motorConstant>', text)
    if n != 4:
        sys.exit(f'Cần 4 thẻ motorConstant, thấy {n}. Chưa sửa motor.')
    if not os.path.exists(MOTORS + '.goc'):
        shutil.copy(MOTORS, MOTORS + '.goc')
    open(MOTORS, 'w', encoding='utf-8').write(text)
    print(f'Đã đặt motorConstant = {k_str}')


def main():
    parser = argparse.ArgumentParser(description='Cấu hình gói hàng và lực motor cho Gazebo x500.')
    parser.add_argument('--mass', type=float, default=DEFAULT_MASS,
                        help=f'Khối lượng gói hàng (kg), mặc định {DEFAULT_MASS}')
    parser.add_argument('--motor-scale', type=float, default=DEFAULT_MOTOR_SCALE,
                        help=f'Hệ số nhân motorConstant, mặc định {DEFAULT_MOTOR_SCALE}')
    parser.add_argument('--remove', action='store_true',
                        help='Gỡ bỏ gói hàng và khôi phục lực motor gốc')
    args = parser.parse_args()

    if args.mass <= 0:
        sys.exit('Khối lượng gói hàng phải > 0.')
    if args.motor_scale <= 0:
        sys.exit('Hệ số motor-scale phải > 0.')

    if args.remove:
        set_motors(f'{K_GOC:.5e}')
        edit(DRONE, '</model>', '')
        edit(WORLD, '</world>', '')
        print('Đã gỡ bỏ payload và khôi phục motor gốc.')
    else:
        k_new = K_GOC * args.motor_scale
        set_motors(f'{k_new:.6e}')
        edit(DRONE, '</model>', PLUGIN)
        edit(WORLD, '</world>', package(args.mass))
        print(f'Hoàn tất: gói hàng {args.mass:.2f} kg, motor {args.motor_scale:.2f}x.')


if __name__ == '__main__':
    main()

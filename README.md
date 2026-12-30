# Dự án Drone Giao Hàng Tự Hành (Gazebo + PX4 + ROS 2) — Bản nâng cấp v2

## Các nâng cấp mới so với bản gốc
1. **Tải trọng đạt chuẩn KPI (`setup_payload.py`)**: mặc định gói hàng **1.0 kg**, lực đẩy motor **2.2x** (`x500`), hỗ trợ tham số `--mass` và `--motor-scale`.
2. **Dynamic A\* né vật cản bất ngờ (`fly_astar.py`, `dieu_khien.py`)**: tự lọc các điểm LiDAR lạ không có trong bản đồ tĩnh, gom cụm thành vật cản tạm và tính lại đường A\* vòng qua ngay trong lúc bay.
3. **Giao diện Web GCS 2D nâng cấp (`dieu_khien.py`)**:
   - Vẽ **điểm quét LiDAR 2D thời gian thực** (xanh lơ / đỏ nếu < 2 m) và vòng tròn vật cản lạ (tím).
   - **Click trực tiếp trên bản đồ** để đặt điểm giao hàng B mới (tự kiểm tra an toàn), kèm nút khôi phục B mặc định `(0, 40)`.
   - **Bảng KPI thời gian thực**: khoảng cách vật cản gần nhất (`≥ 2 m`), sai số bám đường CTE (`≤ 1 m`), độ lệch hạ cánh B/A (`≤ 0.5 m`), thời gian & số lần replan A\*.
4. **Failsafe & RTH**:
   - Mất tín hiệu `/scan` quá **2 giây** khi đang bay → tự động chuyển `HOVER` treo tại chỗ.
   - Giám sát trạng thái kết nối **PX4** và **LiDAR** trực tiếp trên giao diện web.
   - Nút **RTH về A** khẩn cấp.
5. **Ghi log & tổng hợp KPI nhiều chuyến (`analyze_kpi.py`)**:
   - Mỗi chuyến bay tự lưu CSV riêng tại `~/flight_logs/flight_YYYYMMDD_HHMMSS.csv` và tóm tắt vào `~/flight_logs/missions.jsonl`.
   - Chạy `python3 analyze_kpi.py --save` để xuất bảng Markdown tổng hợp KPI cho slide/báo cáo.

---

## Cách chạy nhanh bằng 1 lệnh duy nhất (Khuyên dùng)

```bash
git clone https://github.com/dung241106/linux_drone_project.git ~/linux_project
cd ~/linux_project
chmod +x run_all.sh
./run_all.sh --setup
```
Lần sau chỉ cần chạy `./run_all.sh` (mở trình duyệt tại **http://localhost:8000**, bấm `Ctrl+C` để tắt sạch toàn bộ).
- Nếu không cần mở cửa sổ 3D Gazebo: `./run_all.sh --no-gui`
- Nếu workspace `px4_msgs` nằm ở thư mục riêng: `PX4_ROS_WS=~/my_ws ./run_all.sh`

---

## Cách chạy thủ công từng cửa sổ (khi cần debug riêng)

### Bước 0: Chuẩn bị world & gói hàng 1 kg (chạy 1 lần)
```bash
cd ~/linux_project
python3 make_city_world.py
python3 setup_payload.py          # mặc định 1.0 kg, motor 2.2x
# (Tuỳ chọn) python3 setup_payload.py --mass 0.5
```

### Bước 1: Mở PX4 SITL + Gazebo (Cửa sổ 1)
```bash
cd ~/PX4-Autopilot
PX4_PARAM_UXRCE_DDS_SYNCT=0 PX4_PARAM_NAV_DLL_ACT=0 PX4_GZ_WORLD=obstacles make px4_sitl gz_x500_lidar_2d
```

### Bước 2: Cầu nối PX4 ↔ ROS 2 (Cửa sổ 2)
```bash
MicroXRCEAgent udp4 -p 8888
```

### Bước 3: Cầu nối LiDAR Gazebo ↔ ROS 2 (Cửa sổ 3)
```bash
ros2 run ros_gz_bridge parameter_bridge \
  "/world/obstacles/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
  --ros-args -r /world/obstacles/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan:=/scan
```

### Bước 4: Mở giao diện Gazebo nếu chạy headless/WSL2 (Cửa sổ 4)
```bash
QT_QPA_PLATFORM=xcb gz sim -g
```

### Bước 5: Chạy Web GCS & điều khiển (Cửa sổ 5)
```bash
cd ~/linux_project
python3 dieu_khien.py
```
Mở trình duyệt tại: **http://localhost:8000**

---

## Cách test Dynamic A* (vật cản bất ngờ) khi demo
Khi Gazebo đang chạy, bạn có thể thả thêm 1 khối hộp chắn ngay giữa đường bay A\* (tại toạ độ `x = -14.5, y = 22`, cao `6 m`) bằng lệnh:
```bash
gz service -s /world/obstacles/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'sdf: "<sdf version=\"1.9\"><model name=\"vat_can_la\"><static>true</static><pose>-14.5 22 3 0 0 0</pose><link name=\"l\"><collision name=\"c\"><geometry><box><size>1.2 1.2 6</size></box></geometry></collision><visual name=\"v\"><geometry><box><size>1.2 1.2 6</size></box></geometry></visual></link></model></sdf>"'
```
Khi drone bay lại gần, LiDAR sẽ quét thấy khối này, vẽ vòng tròn tím trên bản đồ web và **Dynamic A\*** sẽ tự tính lại đường vàng vòng qua.

---

## Tổng hợp bảng KPI cho báo cáo cuối kỳ
Sau khi bay nhiều chuyến (nên chạy 10–20 chuyến để lấy thống kê đẹp):
```bash
cd ~/linux_project
python3 analyze_kpi.py --save
```
File báo cáo Markdown sẽ được lưu tại `~/flight_logs/kpi_report.md`.

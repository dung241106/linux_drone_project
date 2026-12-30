#!/usr/bin/env bash
# Khởi động toàn bộ hệ thống Drone giao hàng (PX4 + Gazebo + XRCE + LiDAR Bridge + Web GCS)
# chỉ bằng 1 lệnh duy nhất. Bấm Ctrl+C để tắt sạch tất cả tiến trình.
#
# Cách dùng:
#   ./run_all.sh              # chạy đầy đủ (kèm giao diện Gazebo 3D)
#   ./run_all.sh --setup      # tạo lại world + payload 1kg trước khi chạy
#   ./run_all.sh --no-gui     # không mở thêm cửa sổ gz sim -g
#
# Nếu workspace px4_msgs nằm ở chỗ khác, truyền biến môi trường:
#   PX4_ROS_WS=~/my_ros2_ws ./run_all.sh

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
LOG_DIR="$SCRIPT_DIR/logs"
mkdir -p "$LOG_DIR"

RUN_SETUP=0
OPEN_GUI=1
for arg in "$@"; do
  case "$arg" in
    --setup) RUN_SETUP=1 ;;
    --no-gui) OPEN_GUI=0 ;;
    -h|--help)
      sed -n '2,11p' "$0"
      exit 0
      ;;
  esac
done

# 1. Nạp môi trường ROS 2
if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "[LỖI] Không tìm thấy ROS 2 (/opt/ros/jazzy hoặc humble)." >&2
  exit 1
fi

# 2. Tự tìm và nạp workspace chứa px4_msgs
WS_CANDIDATES=(
  "${PX4_ROS_WS:-}"
  "$HOME/ws_sensor_combined"
  "$HOME/ros2_ws"
  "$HOME/px4_ros_com_ws"
  "$HOME/px4_ws"
)
for ws in "${WS_CANDIDATES[@]}"; do
  if [ -n "$ws" ] && [ -f "$ws/install/setup.bash" ]; then
    echo "[INFO] Nạp workspace ROS 2: $ws"
    source "$ws/install/setup.bash"
    break
  fi
done

if [ ! -d "$PX4_DIR" ]; then
  echo "[LỖI] Không tìm thấy thư mục PX4-Autopilot tại: $PX4_DIR" >&2
  echo "       Hãy đặt biến PX4_DIR=/duong/dan/PX4-Autopilot ./run_all.sh" >&2
  exit 1
fi

# 3. Tạo lại world & payload nếu có cờ --setup hoặc chưa có obstacles.sdf
if [ "$RUN_SETUP" -eq 1 ] || [ ! -f "$PX4_DIR/Tools/simulation/gz/worlds/obstacles.sdf" ]; then
  echo "[INFO] Đang tạo bản đồ khu phố & gói hàng 1.0 kg..."
  python3 "$SCRIPT_DIR/make_city_world.py"
  python3 "$SCRIPT_DIR/setup_payload.py"
fi

PIDS=()
cleanup() {
  echo ""
  echo "[INFO] Đang tắt toàn bộ tiến trình..."
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  # Dọn thêm các tiến trình con của make px4_sitl / gz sim
  pkill -f "gz sim" 2>/dev/null || true
  pkill -f "px4.*gz_x500" 2>/dev/null || true
  wait 2>/dev/null || true
  echo "[INFO] Đã tắt sạch."
}
trap cleanup EXIT INT TERM

echo "[1/5] Khởi động PX4 SITL + Gazebo (log: $LOG_DIR/px4.log)..."
(
  cd "$PX4_DIR"
  HEADLESS=1 PX4_PARAM_UXRCE_DDS_SYNCT=0 PX4_PARAM_NAV_DLL_ACT=0 PX4_GZ_WORLD=obstacles \
    make px4_sitl gz_x500_lidar_2d
) >"$LOG_DIR/px4.log" 2>&1 &
PIDS+=($!)

echo "[2/5] Khởi động MicroXRCEAgent (log: $LOG_DIR/xrce.log)..."
MicroXRCEAgent udp4 -p 8888 >"$LOG_DIR/xrce.log" 2>&1 &
PIDS+=($!)

echo "[3/5] Khởi động cầu nối LiDAR ros_gz_bridge (log: $LOG_DIR/bridge.log)..."
ros2 run ros_gz_bridge parameter_bridge \
  "/world/obstacles/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
  --ros-args -r /world/obstacles/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan:=/scan \
  >"$LOG_DIR/bridge.log" 2>&1 &
PIDS+=($!)

echo "[INFO] Chờ 5 giây cho Gazebo & PX4 khởi tạo..."
sleep 5

if [ "$OPEN_GUI" -eq 1 ]; then
  echo "[4/5] Mở giao diện Gazebo 3D (log: $LOG_DIR/gui.log)..."
  QT_QPA_PLATFORM=xcb gz sim -g >"$LOG_DIR/gui.log" 2>&1 &
  PIDS+=($!)
else
  echo "[4/5] Bỏ qua Gazebo GUI (--no-gui)."
fi

echo "[5/5] Khởi động Web GCS — mở trình duyệt tại: http://localhost:8000"
echo "      (Bấm Ctrl+C tại cửa sổ này để tắt toàn bộ hệ thống)"
cd "$SCRIPT_DIR"
python3 dieu_khien.py

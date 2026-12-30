#!/usr/bin/env python3
"""Phân tích và tổng hợp KPI từ các chuyến bay lưu trong ~/flight_logs/.

Đọc file ~/flight_logs/missions.jsonl (do dieu_khien.py tự ghi sau mỗi chuyến)
và xuất bảng đối chiếu KPI dạng Markdown để gắn trực tiếp vào báo cáo / slide.

Chạy:
  python3 analyze_kpi.py
  python3 analyze_kpi.py --dir ~/flight_logs --save
"""
import argparse
import json
import os
import statistics
import sys

DEFAULT_LOG_DIR = os.path.expanduser('~/flight_logs')

# Ngưỡng KPI theo đề tài
KPI_SUCCESS_RATE = 90.0    # % không va chạm
KPI_LAND_ERR = 0.5         # m
KPI_MIN_OBS = 2.0          # m
KPI_MAX_CTE = 1.0          # m


def load_missions(log_dir):
    path = os.path.join(log_dir, 'missions.jsonl')
    if not os.path.exists(path):
        return []
    records = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                records.append(json.loads(line))
            except ValueError:
                continue
    return records


def fmt(val, unit='m'):
    if val is None:
        return 'N/A'
    return f'{val:.2f} {unit}'.strip()


def build_report(records):
    total = len(records)
    no_collision = sum(1 for r in records if not r.get('collision', False))
    success_rate = (no_collision / total * 100.0) if total else 0.0

    land_errs = []
    for r in records:
        if r.get('land_err_b_m') is not None:
            land_errs.append(r['land_err_b_m'])
        if r.get('land_err_a_m') is not None:
            land_errs.append(r['land_err_a_m'])

    min_obs_vals = [r['min_obstacle_m'] for r in records if r.get('min_obstacle_m') is not None]
    cte_vals = [r['max_cte_m'] for r in records if r.get('max_cte_m') is not None]
    durations = [r['duration_s'] for r in records if r.get('duration_s') is not None]
    total_replans = sum(r.get('replans', 0) for r in records)

    land_mean = statistics.mean(land_errs) if land_errs else None
    land_max = max(land_errs) if land_errs else None
    obs_min = min(min_obs_vals) if min_obs_vals else None
    obs_mean = statistics.mean(min_obs_vals) if min_obs_vals else None
    cte_mean = statistics.mean(cte_vals) if cte_vals else None
    cte_max = max(cte_vals) if cte_vals else None
    dur_mean = statistics.mean(durations) if durations else None

    def status(cond):
        if cond is None:
            return 'Chưa có dữ liệu'
        return 'ĐẠT' if cond else 'CHƯA ĐẠT'

    lines = [
        '# Báo cáo tổng hợp KPI Drone giao hàng tự hành',
        '',
        f'- Tổng số chuyến bay đã ghi nhận: **{total}**',
        f'- Số chuyến không va chạm: **{no_collision}/{total} ({success_rate:.1f}%)**',
        f'- Thời gian bay trung bình: **{fmt(dur_mean, "s")}**',
        f'- Tổng số lần Dynamic A* tính lại đường: **{total_replans}**',
        '',
        '## Bảng đối chiếu KPI',
        '',
        '| Tiêu chí KPI | Yêu cầu | Kết quả đo (TB / Cực trị) | Đánh giá |',
        '| :--- | :--- | :--- | :--- |',
        f'| Tỉ lệ không va chạm | ≥ {KPI_SUCCESS_RATE:.0f}% | {success_rate:.1f}% ({no_collision}/{total}) | {status(success_rate >= KPI_SUCCESS_RATE if total else None)} |',
        f'| Độ lệch hạ cánh | ≤ {KPI_LAND_ERR:.1f} m | TB {fmt(land_mean)} / Max {fmt(land_max)} | {status(land_max <= KPI_LAND_ERR if land_max is not None else None)} |',
        f'| Khoảng cách vật cản gần nhất | ≥ {KPI_MIN_OBS:.1f} m | TB {fmt(obs_mean)} / Min {fmt(obs_min)} | {status(obs_min >= KPI_MIN_OBS if obs_min is not None else None)} |',
        f'| Sai số bám đường (waypoint/CTE) | ≤ {KPI_MAX_CTE:.1f} m | TB {fmt(cte_mean)} / Max {fmt(cte_max)} | {status(cte_max <= KPI_MAX_CTE if cte_max is not None else None)} |',
        '',
        '## Chi tiết từng chuyến bay',
        '',
        '| # | Thời gian | Điểm B | Thời lượng | Vật cản min | Max CTE | Lệch B | Lệch A | Replan | Va chạm |',
        '| ---: | :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- |',
    ]
    for i, r in enumerate(records, 1):
        gb = r.get('goal_b', [0, 40])
        lines.append(
            f'| {i} | {r.get("timestamp", "-")} | ({gb[0]}, {gb[1]}) | '
            f'{fmt(r.get("duration_s"), "s")} | {fmt(r.get("min_obstacle_m"))} | '
            f'{fmt(r.get("max_cte_m"))} | {fmt(r.get("land_err_b_m"))} | '
            f'{fmt(r.get("land_err_a_m"))} | {r.get("replans", 0)} | '
            f'{"CÓ" if r.get("collision") else "Không"} |'
        )
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='Tổng hợp KPI từ ~/flight_logs/missions.jsonl')
    parser.add_argument('--dir', default=DEFAULT_LOG_DIR, help='Thư mục chứa flight_logs')
    parser.add_argument('--save', action='store_true', help='Lưu thêm ra file kpi_report.md')
    args = parser.parse_args()

    records = load_missions(args.dir)
    if not records:
        sys.exit(f'Chưa có dữ liệu chuyến bay tại {os.path.join(args.dir, "missions.jsonl")}. '
                 'Hãy chạy ít nhất 1 chuyến bay bằng dieu_khien.py trước.')

    report = build_report(records)
    print(report)
    if args.save:
        out_path = os.path.join(args.dir, 'kpi_report.md')
        with open(out_path, 'w', encoding='utf-8') as f:
            f.write(report)
        print(f'Đã lưu báo cáo tại: {out_path}')


if __name__ == '__main__':
    main()

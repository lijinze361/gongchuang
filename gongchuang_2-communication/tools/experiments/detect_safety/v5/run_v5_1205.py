"""对 assets/data/1205 批量运行 v5 安全区检测与精简解算，并按每图 4 组（8 子图）输出对比大图。"""

from pathlib import Path
import math
import sys

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[4]
SRC_VISION = ROOT / 'src' / 'vision_pkg'
SRC_ACTION = ROOT / 'src' / 'action_pkg'
for p in (str(ROOT / 'src' / 'vision_pkg'), str(ROOT / 'src' / 'action_pkg')):
    if p not in sys.path:
        sys.path.insert(0, p)

# 支持无 ROS 安装环境直接导入 modules / action_pkg
try:
    from vision_pkg.my_filter.bg_filter import CameraModel
    from action_pkg.delivery import DELIVERY_DEFAULTS, _solve_zone_pose, fit_quad_pixels
except ImportError:
    from modules.my_filter.bg_filter import CameraModel
    import importlib
    sys.modules['vision_pkg'] = importlib.import_module('modules')
    sys.modules['vision_pkg.my_filter'] = importlib.import_module('modules.my_filter')
    sys.modules['vision_pkg.my_filter.bg_filter'] = importlib.import_module('modules.my_filter.bg_filter')
    from action_pkg.delivery import DELIVERY_DEFAULTS, _solve_zone_pose, fit_quad_pixels


def hsv_mask(hsv: np.ndarray, bounds) -> np.ndarray:
    h_min, s_min, v_min, h_max, s_max, v_max = bounds
    if h_min <= h_max:
        return cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, s_max, v_max))
    mask = cv2.inRange(hsv, (0, s_min, v_min), (179, s_max, v_max))
    middle = cv2.inRange(hsv[:, :, 0], h_max + 1, h_min - 1)
    return cv2.subtract(mask, middle)


def detect_purple_v5(image: np.ndarray, purple_hsv):
    """复现当前 C++ SafetyDetector::detect()（去红蓝判色版）。"""
    blurred = cv2.GaussianBlur(image, (3, 3), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    purple = hsv_mask(hsv, purple_hsv)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    closed = cv2.morphologyEx(purple, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return False, False, False, np.empty((0, 2), dtype=np.float32)

    areas = [cv2.contourArea(c) for c in contours]
    anchor = int(np.argmax(areas))
    largest = areas[anchor]
    if largest < 40:
        return False, False, False, np.empty((0, 2), dtype=np.float32)

    x, y, w, h = cv2.boundingRect(contours[anchor])
    gap = 0.45 * max(w, h)
    min_area = max(40.0, 0.12 * largest)
    points = [contours[anchor]]
    for i, c in enumerate(contours):
        if i == anchor or areas[i] < min_area:
            continue
        pts = c.reshape(-1, 2)
        if np.any((pts[:, 0] >= x - gap) & (pts[:, 0] <= x + w + gap) &
                  (pts[:, 1] >= y - gap) & (pts[:, 1] <= y + h + gap)):
            points.append(c)

    hull = cv2.convexHull(np.vstack(points))
    area = cv2.contourArea(hull)
    if len(hull) == 0 or area < max(650.0, image.shape[0] * image.shape[1] * 0.001):
        return False, False, False, np.empty((0, 2), dtype=np.float32)

    rx, ry, rw, rh = cv2.boundingRect(hull)
    polygon = cv2.approxPolyDP(hull, 0.004 * cv2.arcLength(hull, True), True).reshape(-1, 2)
    margin = min(rx, ry, image.shape[1] - (rx + rw), image.shape[0] - (ry + rh))
    (_, _), (mw, mh), _ = cv2.minAreaRect(hull)
    detected = True
    full = bool(margin >= 3 and min(mw, mh) >= 0.075 * max(mw, mh))
    ok = full
    return detected, full, ok, polygon.astype(np.float32)


def draw_label(img: np.ndarray, text: str, org=(14, 34), color=(255, 255, 255), scale=0.72):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def render_pair(image: np.ndarray, name: str, nominal_deg: float, purple_hsv, cam: CameraModel, cfg: dict,
                cell_w=640, cell_h=360, angle=None, my_deg=180.0):
    h, w = image.shape[:2]
    detected, full, ok, polygon = detect_purple_v5(image, purple_hsv)

    # 第一列：原始凸包 + 三状态
    col1 = image.copy()
    area = cv2.contourArea(polygon) if len(polygon) >= 3 else 0.0
    if detected and len(polygon) >= 3:
        poly_color = (0, 220, 255) if full else (0, 130, 255)
        cv2.polylines(col1, [np.rint(polygon).astype(np.int32)], True, poly_color, 3, cv2.LINE_AA)
    status_color = (80, 255, 80) if ok else ((0, 200, 255) if detected else (120, 120, 255))
    draw_label(col1, f'{name} | area={area:.0f}', (14, 34), (255, 255, 255), 0.72)
    draw_label(col1, f'detected={detected}  full={full}  ok={ok}', (14, 68), status_color, 0.72)

    # 第二列：仅 ok=True 才拟合四边形；达到 min_safety 门槛才解算并画 align_zone 箭头
    col2 = image.copy()
    quad = fit_quad_pixels(polygon) if ok and len(polygon) >= 4 else None
    pose_ok = False
    if quad is not None:
        q_int = np.rint(quad).astype(np.int32)
        cv2.polylines(col2, [q_int], True, (0, 235, 255), 3, cv2.LINE_AA)
        for pt in q_int:
            cv2.circle(col2, tuple(pt), 6, (0, 235, 255), -1, cv2.LINE_AA)

    min_safety = float(cfg.get('min_safety', 30000))
    if ok and area <= min_safety:
        draw_label(col2, f'area={area:.0f} <= {min_safety:.0f} (advance forward)', (14, 34), (0, 200, 255), 0.68)
    elif ok:
        sol = _solve_zone_pose(polygon, w, h, nominal_deg, cam, correct_pitch=True, config=cfg,
                               angle=angle, my_deg=my_deg)
        if sol is not None:
            pose_ok = True
            (direction, gap, middle), proj_deg = sol
            right = np.array([-direction[1], direction[0]])
            target = middle - (cfg['slot_offset'] / 100.0) * right
            waypoint = target - (cfg['align_standoff'] / 100.0) * direction
            heading_deg = math.degrees(math.atan2(direction[1], direction[0]))
            tip = target + 0.10 * direction
            tail = target - 0.27 * direction
            stop_px, target_px, tail_px, tip_px = cam.project_ground(
                [waypoint, target, tail, tip], w, h, proj_deg
            )

            def on_screen(pt):
                return np.isfinite(pt).all() and 0 <= pt[0] < w and 0 <= pt[1] < h

            start = stop_px if on_screen(stop_px) else (tail_px if on_screen(tail_px) else target_px)
            end = tip_px if on_screen(tip_px) else target_px
            if on_screen(start) and on_screen(end) and np.linalg.norm(end - start) >= 3:
                s_i = tuple(np.rint(start).astype(int))
                e_i = tuple(np.rint(end).astype(int))
                cv2.arrowedLine(col2, s_i, e_i, (0, 0, 0), 7, cv2.LINE_AA, tipLength=0.22)
                cv2.arrowedLine(col2, s_i, e_i, (65, 255, 65), 3, cv2.LINE_AA, tipLength=0.22)
                if on_screen(stop_px):
                    cv2.circle(col2, s_i, 7, (65, 255, 65), 3, cv2.LINE_AA)

            draw_label(col2, f'align_zone | pitch={proj_deg:.1f}deg', (14, 34), (80, 255, 80), 0.72)
            draw_label(col2, f'gap={gap * 100:.0f}cm  yaw={heading_deg:+.1f}deg', (14, 68), (80, 255, 80), 0.72)
        else:
            draw_label(col2, 'ok=True but pose=None (match_ratio/geom)', (14, 34), (0, 180, 255), 0.68)
    else:
        draw_label(col2, 'ok=False (skip quad & align_zone)', (14, 34), (160, 160, 255), 0.72)

    left = cv2.resize(col1, (cell_w, cell_h))
    right_img = cv2.resize(col2, (cell_w, cell_h))
    row = np.hstack([left, right_img])
    return row, (detected, full, ok, pose_ok)


def collect_images(root: Path):
    """收集去重后的 1205 全集及 11297 的 0069~0124（展示去重，不删 11297 原图）。"""
    dir_1205 = root / 'assets' / 'data' / '1205'
    list_1205 = sorted(p for p in dir_1205.iterdir() if p.suffix.lower() in ('.jpg', '.jpeg', '.png'))

    dir_11297 = root / 'assets' / 'data' / '11297'
    list_11297_raw = [
        dir_11297 / f'frame11297_{idx:04d}.jpg'
        for idx in range(69, 125)
        if (dir_11297 / f'frame11297_{idx:04d}.jpg').exists()
    ]
    list_11297 = []
    prev = None
    for p in list_11297_raw:
        gray = cv2.imdecode(np.fromfile(str(p), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        small = cv2.resize(gray, (64, 36)).astype(float)
        if prev is not None and float(np.mean(np.abs(small - prev))) < 4.5:
            continue
        prev = small
        list_11297.append(p)
    return list_1205 + list_11297, len(list_1205), len(list_11297), len(list_11297_raw)


def write_markdown(md_path: Path, stats: dict, batches: int, count_1205: int, count_11297: int, raw_11297: int):
    lines = [
        '---',
        'date created: 2026-12-6  11：37',
        'date modified: 2026-12-6  11：50',
        '---',
        '# 1205 与 11297(0069-0124) 数据集 v5 安全区检测与精简解算结果',
        '',
        f'- 数据来源：`assets/data/1205`（去重后 {count_1205} 张） + `assets/data/11297` 0069–0124（原始 {raw_11297} 张，去重展示 {count_11297} 张）',
        '- 检测逻辑：去红蓝判色，仅紫色凸包检测，`ok = full`',
        '- 解算逻辑：`match_ratio = 3.0` + 近侧前长边单边俯角校正（`zone_long_edge = 66 cm`）',
        f'- 统计结果：`total={stats["total"]}`，`detected={stats["detected"]}`，`full={stats["full"]}`，`ok={stats["ok"]}`，`pose_ok={stats["pose_ok"]}`',
        '',
        '> 每组左列为原始紫色凸包框与 `detected / full / ok` 状态；右列为简化后的四边形框，若 `ok=True` 则画出 `align_zone` 对准箭头。',
        '',
    ]
    for i in range(1, batches + 1):
        lines.append(f'![v5r2_batch_{i:02d}](assets/v5r2_batch_{i:02d}.jpg)')
        lines.append('')
    md_path.write_text('\n'.join(lines), encoding='utf-8')


def main():
    with open(ROOT / 'src' / 'robot_launch' / 'config' / 'robot.yaml', encoding='utf-8') as f:
        yaml_cfg = yaml.safe_load(f)

    purple_hsv = yaml_cfg['safety_detector_node']['ros__parameters']['hsv']['purple']
    calib = yaml_cfg['camera_node']['ros__parameters']['calibration']
    cam = CameraModel.from_config(calib)
    delivery_cfg = DELIVERY_DEFAULTS | (yaml_cfg['task_node']['ros__parameters'].get('delivery') or {})

    out_dir = Path(__file__).resolve().parent / 'assets'
    out_dir.mkdir(parents=True, exist_ok=True)
    for pattern in ('batch_*.jpg', 'v5_batch_*.jpg', 'v5r2_batch_*.jpg'):
        for old in out_dir.glob(pattern):
            old.unlink()

    images, count_1205, count_11297, raw_11297 = collect_images(ROOT)
    if not images:
        raise SystemExit('No images found')

    cell_w, cell_h = 640, 360
    rows = []
    stats = {'total': 0, 'detected': 0, 'full': 0, 'ok': 0, 'pose_ok': 0}
    my_deg = 180.0  # 已知红方基准航向

    for img_path in images:
        img = cv2.imdecode(np.fromfile(str(img_path), dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        nominal_deg = 16.0 if '11297' in img_path.name else 0.0
        angle = 180.0 if img_path.name == 'frame11297_0113.jpg' else None
        row, (detected, full, ok, pose_ok) = render_pair(
            img, img_path.name, nominal_deg, purple_hsv, cam, delivery_cfg, cell_w, cell_h,
            angle=angle, my_deg=my_deg
        )
        rows.append(row)
        stats['total'] += 1
        stats['detected'] += int(detected)
        stats['full'] += int(full)
        stats['ok'] += int(ok)
        stats['pose_ok'] += int(pose_ok)

    batches = 0
    for idx in range(0, len(rows), 4):
        group = rows[idx:idx + 4]
        while len(group) < 4:
            group.append(np.full((cell_h, cell_w * 2, 3), 245, dtype=np.uint8))
        canvas = np.vstack(group)
        batches += 1
        out_path = out_dir / f'v5r2_batch_{batches:02d}.jpg'
        ok_enc, buf = cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, 92])
        if ok_enc:
            out_path.write_bytes(buf.tobytes())

    md_path = Path(__file__).resolve().parent / '实验结果.md'
    write_markdown(md_path, stats, batches, count_1205, count_11297, raw_11297)
    print(f'[v5_eval] 1205={count_1205} 11297={count_11297}/{raw_11297} '
          f'total={stats["total"]} detected={stats["detected"]} '
          f'full={stats["full"]} ok={stats["ok"]} pose_ok={stats["pose_ok"]} '
          f'batches={batches} -> {out_dir}')


if __name__ == '__main__':
    main()

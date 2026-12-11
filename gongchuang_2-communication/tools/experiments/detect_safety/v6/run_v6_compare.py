"""对比 v5（原方法）与 v6（强弱色块）的最终白色掩膜、原始凸包及简化四边形凸包。"""

from pathlib import Path
import importlib
import re
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
for p in (str(ROOT / 'src' / 'vision_pkg'), str(ROOT / 'src' / 'action_pkg')):
    if p not in sys.path:
        sys.path.insert(0, p)

# 支持无 ROS 安装环境直接导入 action_pkg.delivery.fit_quad_pixels
try:
    from action_pkg.delivery import fit_quad_pixels
except ImportError:
    sys.modules['vision_pkg'] = importlib.import_module('modules')
    sys.modules['vision_pkg.my_filter'] = importlib.import_module('modules.my_filter')
    sys.modules['vision_pkg.my_filter.bg_filter'] = importlib.import_module('modules.my_filter.bg_filter')
    from action_pkg.delivery import fit_quad_pixels


def _strip_yaml_comment(line: str) -> str:
    in_single = False
    in_double = False
    for idx, ch in enumerate(line):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == '#' and not in_single and not in_double:
            return line[:idx]
    return line


def _parse_yaml_scalar(val: str):
    val = val.strip()
    if val in ('true', 'True'):
        return True
    if val in ('false', 'False'):
        return False
    if (val.startswith('"') and val.endswith('"')) or (val.startswith("'") and val.endswith("'")):
        return val[1:-1]
    if val.startswith('[') and val.endswith(']'):
        inner = val[1:-1].strip()
        return [] if not inner else [_parse_yaml_scalar(x) for x in inner.split(',')]
    if re.fullmatch(r'-?\d+', val):
        return int(val)
    if re.fullmatch(r'-?\d+\.\d+([eE][+-]?\d+)?', val):
        return float(val)
    return val


def load_yaml_config(path: Path) -> dict:
    """优先使用 PyYAML；若当前 Python 未安装 PyYAML，则用轻量缩进解析读取 robot.yaml。"""
    text = path.read_text(encoding='utf-8')
    try:
        import yaml
        return yaml.safe_load(text)
    except ImportError:
        pass

    root = {}
    stack = [(-1, root)]
    for raw in text.splitlines():
        cleaned = _strip_yaml_comment(raw).rstrip()
        if not cleaned.strip():
            continue
        indent = len(cleaned) - len(cleaned.lstrip(' '))
        stripped = cleaned.lstrip(' ')
        if ':' not in stripped:
            continue
        key, rest = stripped.split(':', 1)
        key, rest = key.strip(), rest.strip()
        while len(stack) > 1 and indent <= stack[-1][0]:
            stack.pop()
        parent = stack[-1][1]
        if rest == '':
            child = {}
            parent[key] = child
            stack.append((indent, child))
        else:
            parent[key] = _parse_yaml_scalar(rest)
    return root


def hsv_mask(hsv: np.ndarray, bounds) -> np.ndarray:
    h_min, s_min, v_min, h_max, s_max, v_max = bounds
    if h_min <= h_max:
        return cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, s_max, v_max))
    mask = cv2.inRange(hsv, (0, s_min, v_min), (179, s_max, v_max))
    middle = cv2.inRange(hsv[:, :, 0], h_max + 1, h_min - 1)
    return cv2.subtract(mask, middle)


def _finalize_hull(points_list, image_shape):
    if not points_list:
        return False, np.empty((0, 2), dtype=np.float32)
    hull = cv2.convexHull(np.vstack(points_list))
    h, w = image_shape[:2]
    area = cv2.contourArea(hull)
    if len(hull) == 0 or area < max(650.0, h * w * 0.001):
        return False, np.empty((0, 2), dtype=np.float32)
    polygon = cv2.approxPolyDP(hull, 0.004 * cv2.arcLength(hull, True), True).reshape(-1, 2)
    return True, polygon.astype(np.float32)


def detect_purple_v5(image: np.ndarray, purple_hsv):
    """原方法：高斯模糊 + 5x5 闭运算 + 最大紫块邻域合并，返回 (detected, polygon, final_mask)。"""
    h, w = image.shape[:2]
    blurred = cv2.GaussianBlur(image, (3, 3), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    purple = hsv_mask(hsv, purple_hsv)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    closed = cv2.morphologyEx(purple, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return False, np.empty((0, 2), dtype=np.float32), np.zeros((h, w), dtype=np.uint8)

    areas = [cv2.contourArea(c) for c in contours]
    anchor = int(np.argmax(areas))
    largest = areas[anchor]
    if largest < 40:
        return False, np.empty((0, 2), dtype=np.float32), np.zeros((h, w), dtype=np.uint8)

    bx, by, bw, bh = cv2.boundingRect(contours[anchor])
    gap = 0.45 * max(bw, bh)
    min_area = max(40.0, 0.12 * largest)
    selected = [contours[anchor]]
    for i, c in enumerate(contours):
        if i == anchor or areas[i] < min_area:
            continue
        pts = c.reshape(-1, 2)
        if np.any((pts[:, 0] >= bx - gap) & (pts[:, 0] <= bx + bw + gap) &
                  (pts[:, 1] >= by - gap) & (pts[:, 1] <= by + bh + gap)):
            selected.append(c)

    region_mask = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(region_mask, selected, -1, 255, cv2.FILLED)
    final_mask = cv2.bitwise_and(closed, region_mask)
    detected, polygon = _finalize_hull(selected, image.shape)
    return detected, polygon, final_mask


def detect_purple_v6(
    image: np.ndarray,
    purple_hsv,
    kernel_size: int = 25,
    strong_ratio: float = 0.20,
    strong_min_px: float = 80.0,
    weak_min_px: float = 30.0,
):
    """新方法：去高斯模糊 + 强弱色块面积双阈值 + 25x25 膨胀连通筛选，返回 (detected, polygon, keep_mask)。"""
    h, w = image.shape[:2]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    purple = hsv_mask(hsv, purple_hsv)

    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(purple, connectivity=8)
    if num_labels <= 1:
        return False, np.empty((0, 2), dtype=np.float32), np.zeros((h, w), dtype=np.uint8)

    areas = stats[1:, cv2.CC_STAT_AREA]
    total_purple = int(areas.sum())
    strong_thresh = max(strong_min_px, strong_ratio * total_purple)

    is_strong = areas >= strong_thresh
    if not np.any(is_strong):
        return False, np.empty((0, 2), dtype=np.float32), np.zeros((h, w), dtype=np.uint8)

    is_cand = areas >= weak_min_px
    strong_lut = np.zeros(num_labels, dtype=np.uint8)
    cand_lut = np.zeros(num_labels, dtype=np.uint8)
    strong_lut[1:][is_strong] = 255
    cand_lut[1:][is_cand] = 255

    strong_mask = strong_lut[labels]
    candidate_mask = cand_lut[labels]

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (kernel_size, kernel_size))
    bridged = cv2.dilate(candidate_mask, kernel)
    b_num, b_labels = cv2.connectedComponents(bridged, connectivity=8)

    touched = np.unique(b_labels[strong_mask > 0])
    valid_lut = np.zeros(b_num, dtype=np.uint8)
    valid_lut[touched[touched > 0]] = 255
    keep_mask = cv2.bitwise_and(candidate_mask, valid_lut[b_labels])

    contours, _ = cv2.findContours(keep_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    detected, polygon = _finalize_hull(contours, image.shape)
    return detected, polygon, keep_mask


def collect_images(root: Path):
    """收集 1205 全集及 11297 的 0069~0124（与 v5 一致）。"""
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
    return list_1205 + list_11297, len(list_1205), len(list_11297)


def put_tag(img: np.ndarray, text: str):
    cv2.putText(img, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 1, cv2.LINE_AA)


def render_mask_cell(mask: np.ndarray, tag: str, cell_w=480, cell_h=270) -> np.ndarray:
    resized = cv2.resize(cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR), (cell_w, cell_h), interpolation=cv2.INTER_NEAREST)
    put_tag(resized, tag)
    return resized


def render_hull_cell(image: np.ndarray, detected: bool, polygon: np.ndarray, tag: str,
                     cell_w=480, cell_h=270) -> np.ndarray:
    canvas = image.copy()
    if detected and len(polygon) >= 3:
        # 原始凸包：青色线
        cv2.polylines(canvas, [np.rint(polygon).astype(np.int32)], True, (255, 220, 0), 3, cv2.LINE_AA)
        # 简化四边形凸包：黄色粗线 + 4 个角点
        quad = fit_quad_pixels(polygon) if len(polygon) >= 4 else None
        if quad is not None:
            q_int = np.rint(quad).astype(np.int32)
            cv2.polylines(canvas, [q_int], True, (0, 235, 255), 3, cv2.LINE_AA)
            for pt in q_int:
                cv2.circle(canvas, tuple(pt), 6, (0, 235, 255), -1, cv2.LINE_AA)
    resized = cv2.resize(canvas, (cell_w, cell_h))
    put_tag(resized, tag)
    return resized


def write_markdown(md_path: Path, batches: int, count_1205: int, count_11297: int):
    lines = [
        '---',
        'date created: 2026-12-6  17：26',
        'date modified: 2026-12-6  17：50',
        '---',
        '# 安全区强弱色块对比（v5 原方法 vs v6 新方法）',
        '',
        f'- 数据：`1205`（{count_1205} 张）+ `11297` 0069–0124（{count_11297} 张），共 {count_1205 + count_11297} 张。',
        '- 每行 4 列依次为：**v5 原方法白色掩膜** | **v5 原始凸包(青) + 简化四边形(黄)** | **v6 新方法白色掩膜** | **v6 原始凸包(青) + 简化四边形(黄)**。',
        '',
    ]
    for i in range(1, batches + 1):
        lines.append(f'![v6_batch_{i:02d}](assets/v6_batch_{i:02d}.jpg)')
        lines.append('')
    md_path.write_text('\n'.join(lines), encoding='utf-8')


def main():
    yaml_cfg = load_yaml_config(ROOT / 'src' / 'robot_launch' / 'config' / 'robot.yaml')
    purple_hsv = yaml_cfg['safety_detector_node']['ros__parameters']['hsv']['purple']

    out_dir = Path(__file__).resolve().parent / 'assets'
    out_dir.mkdir(parents=True, exist_ok=True)
    for pattern in ('diff_batch_*.jpg', 'v6_batch_*.jpg'):
        for old in out_dir.glob(pattern):
            old.unlink()

    images, count_1205, count_11297 = collect_images(ROOT)
    if not images:
        raise SystemExit('No images found')

    cell_w, cell_h = 480, 270
    rows = []
    for img_path in images:
        img = cv2.imdecode(np.fromfile(str(img_path), dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        det5, poly5, mask5 = detect_purple_v5(img, purple_hsv)
        det6, poly6, mask6 = detect_purple_v6(
            img, purple_hsv, kernel_size=25, strong_ratio=0.20, strong_min_px=80.0, weak_min_px=30.0
        )

        c1 = render_mask_cell(mask5, f'v5 mask | {img_path.name}', cell_w, cell_h)
        c2 = render_hull_cell(img, det5, poly5, 'v5', cell_w, cell_h)
        c3 = render_mask_cell(mask6, 'v6 mask', cell_w, cell_h)
        c4 = render_hull_cell(img, det6, poly6, 'v6', cell_w, cell_h)
        rows.append(np.hstack([c1, c2, c3, c4]))

    batches = 0
    for idx in range(0, len(rows), 4):
        group = rows[idx:idx + 4]
        while len(group) < 4:
            group.append(np.full((cell_h, cell_w * 4, 3), 245, dtype=np.uint8))
        canvas = np.vstack(group)
        batches += 1
        out_path = out_dir / f'v6_batch_{batches:02d}.jpg'
        ok_enc, buf = cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if ok_enc:
            out_path.write_bytes(buf.tobytes())

    md_path = Path(__file__).resolve().parent / '强弱色块实验.md'
    write_markdown(md_path, batches, count_1205, count_11297)
    print(f'[v6_compare] images={len(rows)} batches={batches} -> {out_dir}')


if __name__ == '__main__':
    main()

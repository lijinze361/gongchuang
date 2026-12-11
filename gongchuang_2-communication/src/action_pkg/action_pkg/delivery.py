"""仿真投放：用可见的本方安全区规划停车点，停车后重新解算。"""

import math
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from vision_pkg.my_filter.bg_filter import CameraModel
from .utils.move_runner import MoveRunner
from .utils.my_timer import MyTimer, _ticks_ms

JAW_FORWARD_CM = 15.0

DELIVERY_DEFAULTS = {
    'enabled': False, 'camera_deg': 10, 'seek_camera_deg': -1,
    'wait_stable_ms': 500, 'angle_calib_enabled': True,
    'red_angle_range': [100, 260], 'blue_angle_range': [280, 80],
    'adjust_center_angle': 45, 'adjust_center_dis': 30,
    'seek_turn_cmd': 650, 'safety_turn_cmd': 200, 'seek_confirm_frames': 2,
    'min_safety': 30000,
    'safety_advance_cmd': 200, 'safety_advance_margin': 2000,
    'match_ratio': 5.0,
    'adjust_edge_ratio': .035, 'adjust_back': 10, 'adjust_view_timeout_ms': 4500,
    'adjust_clip_frames': 2, 'adjust_back_width_ratio': .85, 'adjust_turn_reversals': 2,
    'zone_long_edge': 66., 'pitch_correction_limit_deg': 0., 'pitch_correction_max_camera_deg': 25.,
    'pose_confirm_frames': 3, 'pose_heading_spread_deg': 6.,
    'pose_gap_spread': 8., 'pose_lateral_spread': 8.,
    'slot_offset': 15., 'align_standoff': 85., 'align_min_travel': 5., 'align_attempts': 2,
    'align_heading_tol_deg': 4., 'align_lateral_tol': 4., 'align_gap_range': [25., 115.],
    'preview_hold_ms': 1500, 'preview_frame_timeout_ms': 1000,
    'clear_enabled': True, 'check_remain': 15, 'check_camera_deg': 43,
    'clear_sweep_deg': 80,
    'clear_max_attempts': 2, 'clear_confirm_frames': 2,
    'clear_obstacle_frames': 2,
    'clear_center_tol_deg': 2, 'clear_precheck_min_drive': 3,
    'push_deg': 72, 'push_value': 450, 'push_ratio': .3,
    'retreat': 38, 'leave_turn_deg': 180,
}

# 旧配置的米值按厘米加载，旧厘米值直接沿用。
DELIVERY_LEGACY_DISTANCES = {
    **{name: (name + '_m', 100) for name in (
        'zone_long_edge', 'pose_gap_spread', 'pose_lateral_spread',
        'slot_offset', 'align_standoff', 'align_min_travel', 'align_lateral_tol', 'align_gap_range',
    )},
    **{name: (name + '_cm', 1) for name in (
        'adjust_back', 'check_remain', 'clear_precheck_min_drive',
        'retreat',
    )},
}


def scale_delivery_distance(value, scale):
    """按比例换算一个距离或一个距离区间。"""
    if isinstance(value, (list, tuple)):
        return [part * scale for part in value]
    return value * scale


@dataclass(frozen=True)
class AngleRange:
    """逆时针角度区间（度），支持跨过 360°。"""

    start: float
    end: float

    def contains(self, angle: float) -> bool:
        """判断航向角是否落在区间内。"""
        a = angle % 360.0
        s = self.start % 360.0
        e = self.end % 360.0
        if s <= e:
            return s <= a <= e
        return a >= s or a <= e

    def center(self) -> float:
        """返回区间中点角度（度，0~360）。"""
        span = (self.end - self.start) % 360.0
        return (self.start + span / 2.0) % 360.0

    def turn_sign(self, angle: float) -> int:
        """返回转向区间中心的最短方向：+1 顺时针右转，-1 逆时针左转。"""
        delta = (angle - self.center() + 180.0) % 360.0 - 180.0
        return 1 if delta >= 0.0 else -1


@dataclass
class AlignmentPlan:
    """安全区对准规划，地面点以当前驱动轮轴为原点，单位为米。"""

    detection: object
    target: np.ndarray
    waypoint: np.ndarray
    direction: np.ndarray
    heading_deg: float
    lateral_m: float
    steps: list[tuple[str, str, int, int]]
    projection_deg: float


@dataclass(frozen=True)
class SafetyObservation:
    detection: object
    pose: tuple
    area: float
    errors: tuple[float, float, float]


class SafetyHistory:
    """保留一次停车期间最近的有效解算，优先采用视觉通过、面积大的帧。"""

    def __init__(self, maxlen=10):
        self.frames = deque(maxlen=maxlen)

    def clear(self):
        self.frames.clear()

    def push(self, detection, pose, area):
        (direction, gap, middle), _ = pose
        heading = math.degrees(math.atan2(direction[1], direction[0]))
        lateral = float(middle @ np.array([-direction[1], direction[0]]))
        self.frames.append(SafetyObservation(detection, pose, area, (heading, gap, lateral)))

    def stable_best(self, min_frames, spread):
        """用优先级最高的几帧检查稳定性，返回其中最好的一帧。"""
        if len(self.frames) < min_frames:
            return None
        ranked = sorted(reversed(self.frames), key=lambda frame: (bool(frame.detection.ok), frame.area), reverse=True)
        errors = [frame.errors for frame in ranked[:min(3, min_frames)]]
        if (np.ptp(errors, axis=0) > spread).any():
            return None
        return ranked[0]


def fit_quad_pixels(pixels) -> np.ndarray | None:
    """在图像平面直接将安全区轮廓简化为 4 个原始角点（兼容 OpenCV 4.5+）。

    Args:
        pixels: N×2 像素顶点数组。

    Returns:
        4×2 四边形角点数组，无法构成凸四边形时返回 None。
    """
    pts = np.asarray(pixels, dtype=np.float32).reshape(-1, 1, 2)
    if len(pts) < 4:
        return None
    if len(pts) == 4:
        quad = pts.reshape(4, 2).astype(float)
        return quad if cv2.isContourConvex(pts) else None
    hull = cv2.convexHull(pts)
    if len(hull) < 4:
        return None
    if len(hull) == 4:
        return hull.reshape(4, 2).astype(float)
    perimeter = cv2.arcLength(hull, True)
    best = hull.reshape(-1, 2)
    for fraction in np.geomspace(0.002, 0.12, 36):
        approx = cv2.approxPolyDP(hull, float(fraction * perimeter), True).reshape(-1, 2)
        if len(approx) == 4:
            return approx.astype(float)
        if len(approx) > 4:
            best = approx
    # 若容差步进直接跨过 4 点，按共线面积最小依次剔除冗余中点，保留真实四角。
    cur = best.astype(float)
    while len(cur) > 4:
        v_prev = cur - np.roll(cur, 1, axis=0)
        v_next = np.roll(cur, -1, axis=0) - cur
        areas = np.abs(v_prev[:, 0] * v_next[:, 1] - v_prev[:, 1] * v_next[:, 0])
        cur = np.delete(cur, int(np.argmin(areas)), axis=0)
    return cur if len(cur) == 4 else None


def zone_pose(polygon, width, height, degrees, camera=(0.122, 0.149), angle=None, my_deg=None):
    """返回朝向安全区的单位向量、前长边距离和前长边中心。"""
    solution = _solve_zone_pose(polygon, width, height, degrees, camera, angle=angle, my_deg=my_deg)
    return solution[0] if solution is not None else None


def _select_front_edge(quad, lengths, width, height, degrees, cam, angle, my_deg):
    """在两组对边各取近侧边后，优先按航向角锁定垂直于本方朝向的前长边；无航向时按地面投影长边回退。"""
    near0 = max((0, 2), key=lambda i: quad[i, 1] + quad[(i + 1) % 4, 1])
    near1 = max((1, 3), key=lambda i: quad[i, 1] + quad[(i + 1) % 4, 1])
    proj_deg = max(float(degrees), 3.0)
    corners, down = cam.ground_points(quad, width, height, proj_deg, undistorted=True)
    indices = [near0, (near0 + 1) % 4, near1, (near1 + 1) % 4]
    if min(down[indices]) > 0.02:
        v0 = corners[(near0 + 1) % 4] - corners[near0]
        v1 = corners[(near1 + 1) % 4] - corners[near1]
        norm0, norm1 = float(np.linalg.norm(v0)), float(np.linalg.norm(v1))
        if norm0 > 1e-6 and norm1 > 1e-6:
            if angle is not None and my_deg is not None:
                delta = math.radians((angle - my_deg + 180.0) % 360.0 - 180.0)
                n_expect = np.array([math.cos(delta), math.sin(delta)])
                dot0 = abs(float((v0 / norm0) @ n_expect))
                dot1 = abs(float((v1 / norm1) @ n_expect))
                return near0 if dot0 <= dot1 else near1
            return near0 if norm0 >= norm1 else near1
    return near0 if lengths[near0] >= lengths[near1] else near1


def _fit_single_edge_pitch(quad, front, width, height, degrees, cam, config):
    """仅用选出的近侧前长边按真实长度估计俯角，失败时回退原指令角。"""
    end = (front + 1) % 4
    limit = float(config['pitch_correction_limit_deg'])
    long_edge = float(config['zone_long_edge']) / 100.0
    low, high = float(degrees) - limit, float(degrees) + limit
    edge_pixels = quad[[front, end]]
    for _ in range(9):
        cand = (low + high) / 2.0
        edge_pts, edge_down = cam.ground_points(edge_pixels, width, height, cand, undistorted=True)
        if min(edge_down) <= 0.02 or np.linalg.norm(edge_pts[1] - edge_pts[0]) > long_edge:
            low = cand
        else:
            high = cand
    cand_pitch = (low + high) / 2.0
    _, edge_down = cam.ground_points(edge_pixels, width, height, cand_pitch, undistorted=True)
    return cand_pitch if min(edge_down) > 0.02 else float(degrees)


def _solve_zone_pose(polygon, width, height, degrees, camera, *, correct_pitch=False, config=DELIVERY_DEFAULTS,
                     angle=None, my_deg=None, reason_out=None):
    """按对边比与航向角选出近侧前长边并解算地面位姿，同时返回投影俯角。"""
    def fail(msg):
        if reason_out is not None:
            reason_out.append(msg)
        return None

    pixels = np.asarray(polygon, dtype=float)
    if len(pixels) < 4 or not np.isfinite(pixels).all():
        return fail('points<4')
    cam = CameraModel.from_config(camera)
    linear_pixels = cam.undistort_pixels(pixels, width, height)
    quad = fit_quad_pixels(linear_pixels)
    if quad is None:
        return fail('quad=None')

    lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
    if np.any(lengths <= 1e-6):
        return fail('zero_edge')

    front = _select_front_edge(quad, lengths, width, height, degrees, cam, angle, my_deg)
    pitch = float(degrees)
    if (correct_pitch and config['pitch_correction_limit_deg'] > 0 and
            abs(degrees) <= config['pitch_correction_max_camera_deg']):
        pitch = _fit_single_edge_pitch(quad, front, width, height, degrees, cam, config)

    end = (front + 1) % 4
    edge_pts, edge_down = cam.ground_points(quad[[front, end]], width, height, pitch, undistorted=True)
    if min(edge_down) <= 0.02:
        return fail(f'edge_down={min(edge_down):.3f}(pitch={pitch:.1f})')
    edge = edge_pts[1] - edge_pts[0]
    length = float(np.linalg.norm(edge))
    if length <= 1e-6:
        return fail('zero_ground_edge')
    middle = 0.5 * (edge_pts[0] + edge_pts[1])
    direction = np.array([-edge[1], edge[0]]) / length

    all_corners, all_down = cam.ground_points(quad, width, height, pitch, undistorted=True)
    if min(all_down) > 0.02:
        center = all_corners.mean(axis=0)
        if (center - middle) @ direction < 0:
            direction = -direction
    else:
        near_mid_px = 0.5 * (quad[front] + quad[end])
        far_mid_px = 0.5 * (quad[(front + 2) % 4] + quad[(front + 3) % 4])
        probe_px = near_mid_px + 0.05 * (far_mid_px - near_mid_px)
        probe_pts, probe_down = cam.ground_points([probe_px], width, height, pitch, undistorted=True)
        if probe_down[0] > 0.02:
            if (probe_pts[0] - middle) @ direction < 0:
                direction = -direction
        elif middle @ direction < 0:
            direction = -direction

    gap = float(middle @ direction)
    if gap <= 0:
        return fail(f'gap={gap:.2f}<=0')
    return (direction, gap, middle), pitch


class Delivery:
    """从合爪转入搬运，移动指令与原任务共用 MyCMD。"""

    def __init__(self, cmd, config, now_ms=_ticks_ms):
        self.cmd, self.config = cmd, DELIVERY_DEFAULTS | config
        for name, (old_name, scale) in DELIVERY_LEGACY_DISTANCES.items():
            if name not in config and old_name in config:
                self.config[name] = scale_delivery_distance(config[old_name], scale)
        config = self.config
        if config['align_standoff'] <= 0:
            raise ValueError('[Delivery] align_standoff 必须大于 0')
        if min(config['retreat'], config['adjust_back']) <= 0:
            raise ValueError('[Delivery] retreat 和 adjust_back 均需填写正数')
        if (min(config['adjust_clip_frames'], config['adjust_turn_reversals']) < 1 or
                not 0 < config['adjust_back_width_ratio'] <= 1):
            raise ValueError('[Delivery] 贴边确认帧数和换向次数至少为 1，后退宽度占比须在 (0, 1]')
        if not 0 < config['safety_turn_cmd'] <= 32767:
            raise ValueError('[Delivery] safety_turn_cmd 须在 1～32767')
        if not 0 < config['push_value'] <= 32767 or not 0 <= config['push_ratio'] < 1:
            raise ValueError('[Delivery] push_value 须在 1～32767，push_ratio 须在 [0, 1)')
        if not 0 <= config['push_deg'] <= 80:
            raise ValueError('[Delivery] push_deg 须在 0～80°')
        self.safety_history = SafetyHistory()
        if not 1 <= config['pose_confirm_frames'] <= self.safety_history.frames.maxlen or config['seek_confirm_frames'] < 1:
            raise ValueError('[Delivery] 解算确认帧数须在 1～10，搜寻确认帧数至少为 1')
        if config['align_attempts'] < 1:
            raise ValueError('[Delivery] align_attempts 至少为 1')
        for name in ('align_gap_range',):
            bounds = config[name]
            if len(bounds) != 2 or not 0 <= bounds[0] < bounds[1]:
                raise ValueError(f'[Delivery] {name} 需要两个从小到大排列的非负值')
        if config['check_remain'] < 0 or config['zone_long_edge'] <= 0:
            raise ValueError('[Delivery] check_remain 不能小于 0，zone_long_edge 必须大于 0')
        if config['min_safety'] < 0:
            raise ValueError('[Delivery] 面积门槛不能小于 0')
        if len(config['red_angle_range']) != 2 or len(config['blue_angle_range']) != 2:
            raise ValueError('[Delivery] red_angle_range 和 blue_angle_range 须为两个角度')
        if not 0 < config['adjust_center_angle'] <= 180 or config['adjust_center_dis'] <= 0:
            raise ValueError('[Delivery] adjust_center_angle 须在 1～180°，adjust_center_dis 须大于 0')
        if config['match_ratio'] < 1.0:
            raise ValueError('[Delivery] match_ratio 不能小于 1.0')
        self.red_range = AngleRange(float(config['red_angle_range'][0]), float(config['red_angle_range'][1]))
        self.blue_range = AngleRange(float(config['blue_angle_range'][0]), float(config['blue_angle_range'][1]))
        self.camera = CameraModel.from_config(config.get('calibration', (.122, .149)))
        self.timer = MyTimer(now_ms)
        self.clock = MyTimer(now_ms)
        self.runner = MoveRunner(cmd, now_ms=now_ms, allow_heading_goal=True)
        self.default_camera_deg = int(config.get('camera_deg', 25))
        seek_deg = int(config.get('seek_camera_deg', -1))
        self.seek_camera_deg = self.default_camera_deg if seek_deg < 0 else seek_deg
        self.settle_ms = int(config.get('wait_stable_ms', 500))
        if self.settle_ms < 0:
            raise ValueError('[Delivery] wait_stable_ms 不能小于 0')
        self.clear_enabled = bool(config.get('clear_enabled', True))
        self.jaw_forward_cm = float(config.get('jaw_forward', JAW_FORWARD_CM))
        self.check_remain_cm = int(config['check_remain'])
        self.check_camera_deg = int(config.get('check_camera_deg', 43))
        self.clear_sweep_deg = int(config.get('clear_sweep_deg', 80))
        self.clear_max_attempts = int(config.get('clear_max_attempts', 2))
        self.clear_confirm_frames = int(config.get('clear_confirm_frames', 2))
        self.red_to_blue_deg = int(config.get('red_to_blue_deg', 0)) % 360
        self.angle_calib_enabled = bool(config.get('angle_calib_enabled', True))
        self.defer_alignment = False
        self.reset()

    def reset(self):
        self.phase, self.note = 'seek', ''
        self.runner.reset()
        self.alignment_plan = None
        self.my_range = None
        self.you_range = None
        self.my_deg = None
        self.you_deg = None
        self.camera_deg = self.seek_camera_deg
        self.held = True
        self.safety_history.clear()
        self.last_frame = None
        self.seek_hits = 0
        self.seek_sign = 0
        self.view_ready = False
        self.safety_area_ready = False
        self.safety_advancing = False
        self.safety_turning = False
        self.adjust_backs = 0
        self.adjust_turn_sign = 0
        self.adjust_reversals = 0
        self.adjust_clip_hits = 0
        self.align_executed = False
        self.align_attempts = 0
        self.slot_shifting = False
        self.slot_shift_gap = 0.0
        self.last_pose_fail = ''
        self.zone_heading = None
        self.aligned_at = 0
        self.clear_stage = ''
        self.clear_left_attempts = 0
        self.clear_right_attempts = 0
        self.clear_clean_hits = 0
        self.clear_obs_hits = 0
        self.push_complete = False
        self.timer.reset()
        self.clock.reset()

    @property
    def subphase(self) -> str:
        """当前动作序列的子步骤类型（turn / drive / open）。"""
        return self.runner.current_kind or ('push' if self.phase == 'put_in' and not self.push_complete else '')

    @property
    def moves(self):
        """兼容外部状态查看的待执行步骤列表。"""
        return self.runner.steps

    def start(self, team, kind):
        self.reset()
        self.team = team
        if team == 'blue':
            self.my_range, self.you_range = self.blue_range, self.red_range
        else:
            self.my_range, self.you_range = self.red_range, self.blue_range
        self.my_deg = self.my_range.center()
        self.you_deg = self.you_range.center()
        # 从场地内正对安全区时，物资在左，橙色伤员在右。
        offset = self.config['slot_offset'] / 100
        self.slot = offset if kind == 'orange' else -offset
        self.cmd.camera(self.camera_deg)
        self.timer.start()
        self.clock.start()
        self.note = '夹爪保持闭合，寻找本方安全区'

    def home_heading(self) -> int:
        """返回正对本方安全区时的全局基准航向角（度）。"""
        if self.my_deg is not None:
            return round(self.my_deg) % 360
        return (self.red_to_blue_deg + (180 if getattr(self, 'team', None) == 'red' else 0)) % 360

    def move_turn_me(self):
        """向本方安全区方向持续转向；进入本方区间后保持同一方向扫完全程。"""
        angle, my_range = self.cmd.angle, self.my_range
        if angle is None or my_range is None:
            sign = self.seek_sign or 1
        elif not my_range.contains(angle):
            sign = my_range.turn_sign(angle)
            self.seek_sign = sign
        else:
            if not self.seek_sign:
                self.seek_sign = my_range.turn_sign(angle)
            sign = self.seek_sign
        self.cmd.move_turn(sign * self.config['seek_turn_cmd'])

    def move_turn_you(self):
        """向对方安全区方向持续转向。"""
        sign = 1 if (self.cmd.angle is None or self.you_range is None) else self.you_range.turn_sign(self.cmd.angle)
        self.cmd.move_turn(sign * self.config['seek_turn_cmd'])

    def _before_step(self, name, kind, _value):
        if name == 'leave_turn':
            # 退车退出斜坡后先合爪再掉头，防止开爪下压前导铲挂地或扫到散落块。
            self.cmd.grab(1)
        elif name == 'clear_center' and self.cmd.angle is not None and self.zone_heading is not None:
            delta = round((self.cmd.angle - self.zone_heading + 180) % 360 - 180)
            if abs(delta) < self.config['clear_center_tol_deg']:
                self.runner.steps.pop(0)
            else:
                self.runner.steps[0] = ('clear_center', 'turn', delta, None)
        return True

    def _resume_seek(self, now_ns):
        self.phase, self.clear_stage = 'seek', ''
        self.safety_advancing = False
        self.safety_turning = False
        self.adjust_backs = self.adjust_turn_sign = self.adjust_reversals = self.adjust_clip_hits = 0
        self.align_executed = False
        if self.camera_deg != self.seek_camera_deg:
            self.camera_deg = self.seek_camera_deg
            self.cmd.camera(self.camera_deg)
        self.aligned_at = now_ns
        self.safety_history.clear()
        self.seek_hits = 0
        self.timer.restart()

    def _start_adjust(self, now_ns):
        self.phase = 'adjust'
        self.adjust_clip_hits = 0
        self.view_ready = False
        self.safety_advancing = False
        self.safety_turning = False
        self.align_executed = False
        self.aligned_at = now_ns
        self.safety_history.clear()
        self.timer.restart()
        self.note = '看到安全区，准备调整视野'

    def _start_align_view(self, now_ns):
        """进入停车解算，等待相机和车身稳定后的新帧。"""
        self.phase = 'align_zone'
        self.align_executed = False
        self.aligned_at = now_ns
        self.safety_history.clear()
        self.timer.restart()
        if self.camera_deg != self.default_camera_deg:
            self.camera_deg = self.default_camera_deg
            self.cmd.camera(self.camera_deg)
            self.note = f'视野和面积已达标，低头至 {self.camera_deg}° 准备对准解算'
        else:
            self.note = '视野和面积已达标，进入对准解算'

    def _adjust_view(self, detection, now_ns=0):
        """单边贴边时转向，视野余量不足时后退，停车稳定后复查。"""
        if detection.full:
            if self.safety_turning:
                self.safety_turning = False
                self.cmd.move_stop()
                self.aligned_at = now_ns
                self.timer.restart()
                self.note = '已停车，等新画面复查安全区边缘'
                return self.phase
            return None
        width = self.config['width']
        left = min(point.x for point in detection.polygon)
        right = max(point.x for point in detection.polygon)
        edge = max(3.0, width * self.config['adjust_edge_ratio'])
        touches_left, touches_right = left <= edge, right >= width - 1 - edge
        both_or_vertical = (touches_left and touches_right) or (not touches_left and not touches_right)
        wide = (right - left + 1) >= width * self.config['adjust_back_width_ratio']
        if not both_or_vertical and not wide:
            sign = -1 if touches_left else 1
            if self.adjust_turn_sign == -sign:
                self.adjust_reversals += 1
            self.adjust_turn_sign = sign
        if not both_or_vertical and not wide and self.adjust_reversals < self.config['adjust_turn_reversals']:
            turn_cmd = int(self.config['safety_turn_cmd'])
            self.safety_turning = True
            self.aligned_at = 0
            self.timer.restart()
            self.cmd.move_turn(sign * turn_cmd)
            self.note = f'安全区贴{"左" if touches_left else "右"}边，连续向{"左" if touches_left else "右"}转向调整视野'
            return self.phase

        if self.safety_turning:
            self.safety_turning = False
            self.cmd.move_stop()
        if self.adjust_backs < 3:
            self.adjust_backs += 1
            self.adjust_turn_sign = self.adjust_reversals = 0
            back_cm = self.config['adjust_back']
            self.runner.load([('adjust_back', 'drive', -back_cm, None)])
            self.note = f'安全区未完整入画，第 {self.adjust_backs} 次后退 {back_cm} cm 再看'
            return self.phase

        self.cmd.move_stop()
        self.safety_area_ready = False
        self._resume_seek(now_ns)
        self.note = '安全区后退调整 3 次后仍未完整入画，重新搜寻'
        return self.phase

    def _approach_small_safety(self, detection, now_ns=0):
        """本方安全区太小时持续直行靠近，达标一次即停车并锁定进入对准。"""
        minimum = self.config['min_safety']
        if (minimum == 0 or self.safety_area_ready or detection is None or not detection.detected or
                len(detection.polygon) < 3):
            return None
        pixels = np.array([(point.x, point.y) for point in detection.polygon], dtype=np.float32)
        if not np.isfinite(pixels).all():
            return None
        area = cv2.contourArea(pixels)
        threshold = minimum + (self.config['safety_advance_margin'] if self.safety_advancing else 0)
        if area > threshold:
            self.safety_area_ready = True
            if self.safety_advancing:
                self.safety_advancing = False
                self.cmd.move_stop()
                self.aligned_at = now_ns
                self.timer.restart()
            self.note = f'安全区面积 {area:.0f} px² 已达标，进入对准解算'
            return None

        self.safety_advancing = True
        self.aligned_at = 0
        self.timer.restart()
        self.cmd.move_straight(int(self.config['safety_advance_cmd']))
        self.note = f'安全区面积 {area:.0f} px²，直行靠近（目标 > {threshold:.0f} px²）'
        return self.phase

    def _blocking_obstacle(self, objs):
        """沿用 getobj 框内检查参数，判断安全区外左右两侧是否有干扰物，返回 (has_left, has_right)。"""
        width = self.config.get('width', 1280)
        center = self.config.get('x0', width / 2.0) + self.config.get('verify_x_offset', 0)
        min_y = self.config.get('verify_min_y', 200)
        half_top = self.config.get('verify_half_top_ratio', .11) * width
        half_bot = self.config.get('verify_half_bottom_ratio', .24) * width
        knee_height = (.13 / .42) * width
        has_left = False
        has_right = False
        for obj in (objs or ()):
            if not obj.get('observed') or obj.get('in_safe_zone'):
                continue
            if obj.get('name') not in ('green', 'black', 'orange', 'blue'):
                continue
            x1, _, x2, y2 = obj['box']
            if y2 < min_y:
                continue
            cx = .5 * (x1 + x2)
            fraction = min(1., (y2 - min_y) / knee_height)
            half = half_top + fraction * (half_bot - half_top)
            in_box = abs(cx - center) <= half
            if not in_box and x2 > x1:
                overlap = min(x2, center + half) - max(x1, center - half)
                in_box = overlap >= .40 * (x2 - x1)
            if in_box:
                if cx < center:
                    has_left = True
                else:
                    has_right = True
        return has_left, has_right

    def _leave_steps(self):
        retreat_cm = self.config['retreat']
        leave_turn_deg = self.config['leave_turn_deg']
        return [
            ('retreat', 'drive', -retreat_cm, None),
            ('leave_turn', 'turn', leave_turn_deg, None),
        ]

    def _start_final_deliver(self, now_ns=0):
        """开爪后低头持续直行推入，直到本方地面颜色占比达标。"""
        self.phase = 'put_in'
        self.clear_stage = ''
        self.push_complete = False
        if self.camera_deg != self.config['push_deg']:
            self.camera_deg = self.config['push_deg']
            self.cmd.camera(self.camera_deg)
        self.held = False
        self.aligned_at = now_ns
        self.runner.load([('open', 'open', self.settle_ms, self.settle_ms)])
        self.note = '已开爪，等新画面后直行推入'
        return self.phase

    def _push(self, detection, camera_ready):
        if not camera_ready or detection is None or not detection.ground_team or detection.ground_team != self.team:
            self.cmd.move_stop()
            self.note = '等待本方地面颜色画面'
            return self.phase
        stamp = detection.header.stamp
        if stamp.sec * 1_000_000_000 + stamp.nanosec <= self.aligned_at:
            return self.phase

        ratio, target = detection.ground_ratio, self.config['push_ratio']
        if ratio > target:
            self.push_complete = True
            self.runner.load(self._leave_steps())  # 先发停车，再发后退。
            self.note = f'本方地面颜色 {ratio:.1%} 已达标，停止前推，退车掉头'
        else:
            self.cmd.move_straight(self.config['push_value'])
            self.note = f'本方地面颜色 {ratio:.1%}，直行推入（目标 > {target:.1%}）'
        return self.phase

    def _start_slot_shift(self, gap=0.0, now_ns=0):
        """对准安全区中心后，按 ±90° 转身走 slot_offset 距离再转正，进入爪前检查。"""
        shift_cm = round(abs(self.slot) * 100)
        if shift_cm <= 0:
            return self._prepare_put_in(gap, now_ns)
        self.safety_history.clear()
        self.phase = 'align_zone'
        self.slot_shifting = True
        self.slot_shift_gap = float(gap)
        self.aligned_at = now_ns
        self.timer.restart()
        turn_deg = 90 if self.slot > 0 else -90
        self.runner.load([
            ('slot_turn_out', 'turn', turn_deg, None),
            ('slot_drive', 'drive', shift_cm, None),
            ('slot_turn_back', 'turn', -turn_deg, None),
        ])
        side = '右' if turn_deg > 0 else '左'
        self.note = f'已对准安全区中心，向{side}转 90° 平移 {shift_cm} cm 至目标半区并转正'
        return self.phase

    def _prepare_put_in(self, gap=0.0, now_ns=0):
        self.safety_history.clear()
        if not self.clear_enabled:
            return self._start_final_deliver(now_ns)

        # 先行至距安全区前沿 check_remain 处，再用 check_camera_deg 检查左右两侧物块。
        approach_cm = max(0, round(gap * 100 - self.check_remain_cm))
        if approach_cm < self.config['clear_precheck_min_drive']:
            approach_cm = 0
        self.phase = 'clear_check'
        self.clear_left_attempts = 0
        self.clear_right_attempts = 0
        self.clear_clean_hits = 0
        self.clear_obs_hits = 0
        if self.camera_deg != self.check_camera_deg:
            self.camera_deg = self.check_camera_deg
            self.cmd.camera(self.camera_deg)
        self.aligned_at = now_ns
        self.timer.restart()
        if approach_cm:
            self.clear_stage = 'approach'
            self.runner.load([('approach_clear', 'drive', approach_cm, None)])
            self.note = f'对准完成，先直行 {approach_cm} cm 至距前沿 {self.check_remain_cm} cm 处检查干扰物'
        else:
            self.clear_stage = 'inspect'
            self.note = '已接近检查位，压低相机检查两侧干扰物'
        return self.phase

    def run(self, detection, now_ns=0, objs=None, camera_ready=True):
        """用当前感知帧更新一次搬运动作，返回任务阶段。"""
        if self.alignment_plan is not None:
            return self.phase
        if self.runner.active:
            current_name = self.runner.current_name
            current_kind = self.runner.current_kind
            status = self.runner.step(before_next=self._before_step)
            if status == 'timeout':
                self.runner.reset()
                self.cmd.move_stop()
                if current_name == 'leave_turn':
                    self.note = '投放后掉头超时，已完成退车，继续搜寻'
                    return 'delivery_done'
                if self.phase == 'align_zone':
                    if self.slot_shifting:
                        self.slot_shifting = False
                        return self._prepare_put_in(self.slot_shift_gap, now_ns)
                    if self.align_attempts >= self.config['align_attempts']:
                        if self.cmd.angle is not None:
                            self.zone_heading = self.cmd.angle
                        return self._start_slot_shift(self.config['align_standoff'] / 100, now_ns)
                if self.phase == 'clear_check':
                    self.clear_stage = 'inspect'
                    self.clear_clean_hits = 0
                    self.clear_obs_hits = 0
                self.timer.restart()
                self.aligned_at = now_ns
                self.note = ('投放转向未收到到位回包，停车后继续尝试' if current_kind == 'turn'
                             else '投放直行未收到到位回包，停车后继续尝试')
                return self.phase
            if status == 'done':
                self.timer.restart()
                self.aligned_at = now_ns
                if self.phase == 'align_zone':
                    if self.slot_shifting:
                        self.slot_shifting = False
                        return self._prepare_put_in(self.slot_shift_gap, now_ns)
                    if self.align_attempts >= self.config['align_attempts']:
                        if self.cmd.angle is not None:
                            self.zone_heading = self.cmd.angle
                        return self._start_slot_shift(self.config['align_standoff'] / 100, now_ns)
                    self.note = f'第 {self.align_attempts} 次对准结束，停车等新画面复核'
                elif self.phase == 'adjust':
                    if current_name == 'adjust_center_drive':
                        self._resume_seek(now_ns)
                        self.note = '已向场地中央移动，重新搜寻本方安全区'
                    else:
                        self.note = ('接近动作结束，停车等新画面统计面积' if current_name == 'safety_advance'
                                     else '调整动作结束，停车等新画面')
                elif self.phase == 'clear_check':
                    self.clear_stage = 'inspect'
                    self.clear_clean_hits = 0
                    self.clear_obs_hits = 0
                    self.note = '清障或就位结束，检查两侧干扰物'
            return self.phase
        if self.phase == 'put_in':
            if not self.push_complete:
                return self._push(detection, camera_ready)
            self.note = '投放和退车动作结束'
            return 'delivery_done'
        if self.phase == 'clear_check' and self.clear_stage == 'inspect':
            if not camera_ready or not self.timer.is_timeout(self.settle_ms):
                return self.phase
            has_left, has_right = self._blocking_obstacle(objs)
            side_limit = max(1, self.clear_max_attempts // 2)
            side = None
            if has_left and self.clear_left_attempts < side_limit:
                side = 'left'
            elif has_right and self.clear_right_attempts < side_limit:
                side = 'right'
            if not has_left and not has_right:
                self.clear_obs_hits = 0
                self.clear_clean_hits += 1
                if self.clear_clean_hits >= self.clear_confirm_frames:
                    return self._start_final_deliver(now_ns)
            elif side is None:
                return self._start_final_deliver(now_ns)
            else:
                self.clear_clean_hits = 0
                self.clear_obs_hits += 1
                if self.clear_obs_hits >= self.config['clear_obstacle_frames']:
                    self.clear_obs_hits = 0
                    if side == 'left':
                        self.clear_left_attempts += 1
                        sweep = -self.clear_sweep_deg
                    else:
                        self.clear_right_attempts += 1
                        sweep = self.clear_sweep_deg
                    self.clear_stage = 'sweep'
                    self.runner.load([
                        ('clear_sweep', 'turn', sweep, None),
                        ('clear_center', 'turn', -sweep, None),
                    ])
                    self.note = f'发现{"左" if side == "left" else "右"}侧物块，闭爪向{"左" if side == "left" else "右"}侧拨 {self.clear_sweep_deg}° 并转正'
                    self.timer.restart()
            return self.phase
        if not camera_ready:
            if not self.aligned_at:
                self.timer.restart()
            return self.phase
        checking_alignment = self.phase == 'align_zone' and self.align_executed
        if self.aligned_at and not self.timer.is_timeout(self.settle_ms):
            return self.phase

        capture = (detection.header.stamp.sec * 1_000_000_000 + detection.header.stamp.nanosec) if detection is not None else 0
        if detection is not None:
            if capture <= self.aligned_at or (self.last_frame is not None and capture <= self.last_frame):
                return self.phase
            if self.phase in ('adjust', 'align_zone') and self.aligned_at and capture < self.aligned_at + self.settle_ms * 1_000_000:
                return self.phase
            self.last_frame = capture
        visible = detection is not None and detection.detected and len(detection.polygon) >= 3
        if self.phase == 'seek':
            if self.cmd.angle is not None and self.my_range is not None and not self.my_range.contains(self.cmd.angle):
                self.seek_hits = 0
                self.move_turn_me()
                self.note = f'当前航向 {self.cmd.angle}° 不在本方区域，向本方继续搜寻'
            elif not visible:
                self.seek_hits = 0
                self.move_turn_me()
            else:
                self.seek_hits += 1
                if self.seek_hits >= self.config['seek_confirm_frames']:
                    self._start_adjust(now_ns)
                    self.aligned_at = 0
                    state = self._adjust_view(detection, now_ns)
                    if state is None:
                        self.cmd.move_stop()
                        self.view_ready = True
                        state = self._approach_small_safety(detection, now_ns)
                        if state is not None:
                            return state
                        self._start_align_view(now_ns)
                    else:
                        return state
            return self.phase

        if self.phase == 'adjust':
            if self.cmd.angle is not None and self.my_range is not None and not self.my_range.contains(self.cmd.angle):
                if self.safety_advancing or self.safety_turning:
                    self.safety_advancing = False
                    self.safety_turning = False
                    self.cmd.move_stop()
                if self.you_range is not None and self.you_range.contains(self.cmd.angle):
                    self._resume_seek(now_ns)
                    self.note = f'当前航向 {self.cmd.angle}° 朝向对方区域，继续向本方搜寻'
                else:
                    sign = self.you_range.turn_sign(self.cmd.angle) if self.you_range is not None else 1
                    turn = sign * int(self.config['adjust_center_angle'])
                    dis = int(self.config['adjust_center_dis'])
                    self.safety_history.clear()
                    self.runner.load([
                        ('adjust_center_turn', 'turn', turn, None),
                        ('adjust_center_drive', 'drive', dis, None),
                    ])
                    self.note = f'航向 {self.cmd.angle}° 在场地边缘，向对方方向转 {turn}° 并直行 {dis} cm 回场地中央'
                return self.phase
            if not visible:
                if self.safety_advancing or self.safety_turning:
                    self.safety_advancing = False
                    self.safety_turning = False
                    self.cmd.move_stop()
                if self.timer.is_timeout(self.config['adjust_view_timeout_ms']):
                    self._resume_seek(now_ns)
                    self.note = '安全区丢失，恢复搜寻'
                return self.phase
            if not self.view_ready:
                state = self._adjust_view(detection, now_ns)
                if state is not None:
                    return state
                self.view_ready = True
            if not self.safety_area_ready:
                state = self._approach_small_safety(detection, now_ns)
                if state is not None:
                    return state
            self._start_align_view(now_ns)
            return self.phase

        if visible and not detection.full:
            self.adjust_clip_hits += 1
            if self.adjust_clip_hits >= self.config['adjust_clip_frames']:
                self._start_adjust(now_ns)
                return self.phase
        else:
            self.adjust_clip_hits = 0
        pose = self.read_pose(detection)
        best = None
        if pose is not None:
            self.cmd.move_stop()
            pixels = np.array([(point.x, point.y) for point in detection.polygon], dtype=np.float32)
            self.safety_history.push(detection, pose, cv2.contourArea(pixels))
            spread = [self.config['pose_heading_spread_deg'], self.config['pose_gap_spread'] / 100,
                      self.config['pose_lateral_spread'] / 100]
            best = self.safety_history.stable_best(self.config['pose_confirm_frames'], spread)
        if best is None:
            if not self.timer.is_timeout(self.config['adjust_view_timeout_ms']):
                return self.phase
            if checking_alignment and self.align_attempts >= self.config['align_attempts']:
                if self.cmd.angle is not None:
                    self.zone_heading = self.cmd.angle
                return self._start_slot_shift(self.config['align_standoff'] / 100, now_ns)
            if visible and not detection.full:
                self._start_adjust(now_ns)
                return self.phase
            self._resume_seek(now_ns)
            reason = self.last_pose_fail or '解算结果波动'
            self.note = f'停车等待安全区解算超时（{reason}），恢复搜寻'
            return self.phase

        self.safety_history.clear()
        self.adjust_backs = self.adjust_turn_sign = self.adjust_reversals = 0
        detection = best.detection
        (direction, _, target), projection_deg = best.pose
        heading, gap, lateral = best.errors
        jaw_gap = gap - self.jaw_forward_cm / 100
        min_gap, max_gap = scale_delivery_distance(self.config['align_gap_range'], .01)
        aligned = (bool(detection.ok) and
                   abs(heading) <= self.config['align_heading_tol_deg'] and
                   abs(lateral) <= self.config['align_lateral_tol'] / 100 and min_gap < jaw_gap < max_gap)
        if aligned:
            if self.angle_calib_enabled and self.team in ('red', 'blue'):
                home = self.home_heading()
                calib_deg = round((home + heading) % 360) % 360
                self.cmd.angle_calib(calib_deg)
                self.zone_heading = home
            else:
                angle = self.cmd.angle
                self.zone_heading = None if angle is None else (angle - heading) % 360
            return self._start_slot_shift(jaw_gap, now_ns)
        else:
            if self.align_attempts >= self.config['align_attempts']:
                if self.cmd.angle is not None:
                    self.zone_heading = (self.cmd.angle - heading) % 360
                return self._start_slot_shift(jaw_gap, now_ns)
            self.phase = 'align_zone'
            self.note = f'第 {self.align_attempts + 1}/{self.config["align_attempts"]} 次对准（对准安全区中心）'
            waypoint = np.zeros(2)
            steps = []
            if not aligned:
                # 规划目标以爪尖距安全区前边 align_standoff 为准，换算成驱动轮轴停车点。
                waypoint = target - (self.config['align_standoff'] + self.jaw_forward_cm) / 100 * direction
                distance = float(np.linalg.norm(waypoint))
                if distance >= self.config['align_min_travel'] / 100:
                    if waypoint[0] < 0:
                        turn = round(math.degrees(math.atan2(-waypoint[1], -waypoint[0])))
                        drive_cm = -round(distance * 100)
                    else:
                        turn = round(math.degrees(math.atan2(waypoint[1], waypoint[0])))
                        drive_cm = round(distance * 100)
                    final_turn = round((heading - turn + 180) % 360 - 180)
                    if turn:
                        steps.append(('turn', 'turn', turn, None))
                    steps.append(('drive', 'drive', drive_cm, None))
                    if final_turn:
                        steps.append(('turn', 'turn', final_turn, None))
                else:
                    waypoint = np.zeros(2)
                    turn_h = round(heading)
                    steps = [('turn', 'turn', turn_h, None)]
            self.alignment_plan = AlignmentPlan(detection, target, waypoint, direction, heading, lateral,
                                                steps, projection_deg)
            if not self.defer_alignment and not self.start_alignment(now_ns):
                return 'delivery_timeout'
        self.timer.restart()
        return self.phase

    def start_alignment(self, now_ns):
        """放行一次对准规划，动作结束后用新的画面复核。"""
        plan = self.alignment_plan
        self.alignment_plan = None
        self.safety_history.clear()
        if self.defer_alignment and self.cmd.angle is None:
            self.note = '未收到航向反馈，保持闭爪停车'
            return False
        self.align_attempts += 1
        self.aligned_at = now_ns
        self.align_executed = True
        if plan.steps:
            self.runner.load(plan.steps)
        self.timer.restart()
        return True

    def read_pose(self, detection):
        """完整入画即尝试解算，不再受视觉端面积跳变拦截，并跳过对准前的图像。"""
        if detection is None or not detection.full:
            self.last_pose_fail = 'not_full'
            return None
        stamp = detection.header.stamp
        capture = stamp.sec * 1_000_000_000 + stamp.nanosec
        if capture <= self.aligned_at:
            self.last_pose_fail = 'stale_frame'
            return None
        polygon = [(p.x, p.y) for p in detection.polygon]
        reasons = []
        sol = _solve_zone_pose(polygon, self.config['width'], self.config['height'],
                               self.camera_deg, self.camera, correct_pitch=True, config=self.config,
                               angle=self.cmd.angle, my_deg=self.my_deg, reason_out=reasons)
        self.last_pose_fail = '' if sol is not None else (reasons[0] if reasons else 'unknown')
        return sol

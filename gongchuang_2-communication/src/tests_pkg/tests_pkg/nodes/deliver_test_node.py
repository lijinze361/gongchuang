"""从已合爪的单块开始，预览对准规划并执行一次正式投放。"""

from array import array
from collections import deque

import cv2
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from action_pkg.delivery import fit_quad_pixels
from action_pkg.nodes.task_node import TaskNode
from action_pkg.task_controller import Task
from action_pkg.utils.my_timer import MyTimer
from ..utils.runner import run_node


class DeliverTest(Task):
    """用爪口复查确定类别，再走 Task 的安全区搜寻和投放阶段。"""

    def __init__(self, cmd, config, now_ms, *, show_alignment):
        config['delivery']['enabled'] = True
        super().__init__(cmd, config, now_ms=now_ms)
        self.delivery.defer_alignment = True
        self.show_alignment = show_alignment
        self.identify_timer = MyTimer(now_ms)
        self.preview_timer = MyTimer()
        self.kind = None
        self.preview_plan = None

    @property
    def camera_deg(self):
        if self.state == 'identify_load':
            return self.grabber.config['verify_deg']
        return super().camera_deg

    @property
    def phase(self):
        return 'plan_preview' if self.preview_plan is not None else super().phase

    @property
    def running(self):
        return self.state != 'delivery_done' and super().running

    def start(self):
        """低头复查已经夹住的物块，车保持停车。"""
        self.kind = None
        self.last_kind = None
        self.hits = 0
        self.frame_count = 0
        self.preview_plan = None
        self._change_state('identify_load')
        self.cmd.camera(self.camera_deg)
        self.identify_timer.restart()
        self._note('低头查找爪内的一块物块')

    def stop(self):
        self.preview_plan = None
        super().stop()

    def reset(self):
        self.kind = None
        self.preview_plan = None
        super().reset()

    def _identify(self, objs, camera_ready):
        config = self.grabber.config
        if not camera_ready or not self.identify_timer.is_timeout(config['verify_settle_ms']):
            return
        carried = self.grabber.in_jaw(objs, include_edges=True)
        kind = carried[0]['name'] if len(carried) == 1 and self.grabber.in_jaw(carried) else None
        if kind not in ('green', 'black', 'orange'):
            self.last_kind, self.hits = None, 0
            return
        self.hits = self.hits + 1 if self.last_kind == kind else 1
        self.last_kind = kind
        if self.hits >= config['confirm_frames']:
            self.kind = kind
            self._change_state('seek')
            self.delivery.start(self.team, kind)
            self._note(self.delivery.note)

    def process_objects(self, objs, now=None, camera_ready=True, safety=None, now_ns=0, safety_zones=None):
        if not self.running:
            return
        if self.state == 'identify_load':
            self.frame_count += 1
            self._identify(objs, camera_ready)
            return
        if self.preview_plan is not None:
            self._wait_for_preview(now_ns, camera_ready)
            return
        super().process_objects(objs, now, camera_ready, safety, now_ns, safety_zones)
        plan = self.delivery.alignment_plan
        if plan is not None:
            self.preview_plan = plan
            self.preview_shown = False
            self.preview_timer.restart()
            self._note(f'对准规划 · 相对转角 {plan.heading_deg:+.1f}°，横偏 {plan.lateral_m * 100:+.0f} cm')
            self._wait_for_preview(now_ns, camera_ready)

    def _wait_for_preview(self, now_ns, camera_ready):
        """优先展示同拍预览，再放行已规划的动作。"""
        if not camera_ready:
            return
        if not self.preview_shown:
            frame_timeout = self.preview_timer.is_timeout(self.delivery.config['preview_frame_timeout_ms'])
            if self.show_alignment(self.preview_plan, allow_latest=frame_timeout):
                self.preview_shown = True
                self.preview_timer.restart()
            elif frame_timeout:
                self.preview_shown = True
                self.preview_timer.restart()
                self._note('未收到同拍预览图，继续放行对准动作')
            return
        if not self.preview_timer.is_timeout(self.delivery.config['preview_hold_ms']):
            return
        self.preview_plan = None
        if not self.delivery.start_alignment(now_ns):
            self._change_state('delivery_timeout')
        self._note(self.delivery.note)

    def _note(self, text):
        if self.kind is not None:
            region = '右侧伤员区' if self.kind == 'orange' else '左侧物资区'
            text = f'{self.kind} → {region} · {text}'
        super()._note(text)


class DeliverTestNode(TaskNode):
    """复用正式任务的 ROS 参数、感知输入、串口反馈与掉帧停车。"""

    def __init__(self):
        super().__init__('deliver_test_node', service_prefix='deliver_test',
                         task_type=lambda *args, **kwargs: DeliverTest(
                             *args, **kwargs, show_alignment=self.show_alignment))
        self.frames = deque(maxlen=16)
        frames_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT)
        preview_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.preview = self.create_publisher(Image, 'deliver_test/preview', preview_qos)
        self.create_subscription(Image, 'vision/preview', self.frames.append, frames_qos)

    def try_start(self):
        """启动后只接受新拍下的检测帧。"""
        if not super().try_start():
            return False
        self.last_stamp = self.get_clock().now().nanoseconds
        return True

    def feedback_callback(self, message):
        self.cmd.read_feedback(message)

    def watchdog(self):
        if (self.serial_open and not self.task.running and not self.robot.camera_known and
                self.cmd.publisher.get_subscription_count()):
            self.cmd.camera(self.task.delivery.seek_camera_deg)
        super().watchdog()

    def show_alignment(self, plan, *, allow_latest=False):
        """在同拍图上绘制对准规划，超时后可用最新画面作背景。"""
        image = next((frame for frame in reversed(self.frames) if frame.header == plan.detection.header), None)
        same_frame = image is not None
        if image is None and allow_latest and self.frames:
            image = self.frames[-1]
        if (image is None or image.encoding != 'bgr8' or image.step < image.width * 3 or
                len(image.data) != image.height * image.step):
            return False
        width, height = image.width, image.height
        delivery = self.task.delivery
        if (width, height) != (delivery.config['width'], delivery.config['height']):
            return False
        frame = np.frombuffer(image.data, np.uint8).reshape(height, image.step)
        frame = frame[:, :width * 3].reshape(height, width, 3).copy()
        polygon = np.array([(point.x, point.y) for point in plan.detection.polygon], dtype=np.int32)
        thickness = max(2, round(width / 320))
        cv2.polylines(frame, [polygon], True, (0, 230, 255), thickness, cv2.LINE_AA)
        quad = fit_quad_pixels(polygon)
        if quad is not None:
            corners = np.rint(quad).astype(np.int32)
            cyan = (255, 220, 0)
            cv2.polylines(frame, [corners], True, cyan, thickness, cv2.LINE_AA)
            for point in corners:
                cv2.circle(frame, point, thickness + 2, cyan, -1, cv2.LINE_AA)

        tip = plan.target + .10 * plan.direction
        tail = plan.target - .27 * plan.direction
        stop_px, target_px, tail_px, tip_px = delivery.camera.project_ground(
            [plan.waypoint, plan.target, tail, tip], width, height, plan.projection_deg)

        def on_screen(pixel):
            return 0 <= pixel[0] < width and 0 <= pixel[1] < height

        if not on_screen(target_px):
            return False
        start = stop_px if on_screen(stop_px) else tail_px
        end = tip_px if on_screen(tip_px) else target_px
        if not on_screen(start):
            start, end = target_px, end
        if np.linalg.norm(start - end) < 3:
            return False
        start, end = tuple(np.rint(start).astype(int)), tuple(np.rint(end).astype(int))
        cv2.arrowedLine(frame, start, end, (0, 0, 0), thickness + 4, cv2.LINE_AA, tipLength=.22)
        cv2.arrowedLine(frame, start, end, (65, 255, 65), thickness, cv2.LINE_AA, tipLength=.22)
        if on_screen(stop_px):
            cv2.circle(frame, start, thickness * 2, (65, 255, 65), thickness, cv2.LINE_AA)

        slot = 'Casualties / right' if self.task.kind == 'orange' else 'Supplies / left'
        forward, right = plan.waypoint * 100
        label = f'{slot} | stop F{forward:+.0f} R{right:+.0f} cm | yaw {plan.heading_deg:+.1f} deg'
        if not same_frame:
            label += ' | Latest frame (approx.)'
        scale = max(.35, width / 1500)
        origin = (10, height - 14)
        cv2.putText(frame, label, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(frame, label, origin, cv2.FONT_HERSHEY_SIMPLEX, scale, (65, 255, 65), 2, cv2.LINE_AA)
        self.preview.publish(Image(header=image.header, width=width, height=height, encoding='bgr8',
                                   step=width * 3, data=array('B', frame.tobytes())))
        return True

    def close(self):
        self.task.close()


def main():
    run_node(DeliverTestNode)

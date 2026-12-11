from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from os import R_OK, access, environ
from pathlib import Path

import yaml


def nodes(context):
    """读取这次启动传进来的参数，决定要启动哪些节点。"""
    def value(name):
        return LaunchConfiguration(name).perform(context)

    source, uart = value('source'), value('uart')
    url, mode = value('camera_url'), value('mode')
    sim_distribute = value('sim_distribute') == 'true'
    config = value('config')
    with open(config, encoding='utf-8') as stream:
        settings = yaml.safe_load(stream) or {}
    yolo = settings.get('inference_node', {}).get('ros__parameters', {}).get('yolo', {})
    model = ''
    model_key = 'model_path'
    model_required = bool(uart) or mode in ('getobj', 'deliver')
    if mode != 'camera_test':
        simulation = environ.get('GONGCHUANG_SIM') == '1' or sim_distribute
        if simulation and 'sim_model_path' in yolo:
            model_key = 'sim_model_path'
        model = yolo.get(model_key) or ''
        if model:
            path = Path(model).expanduser().resolve()
            if not path.is_file() or not access(path, R_OK):
                message = f'无法读取 robot.yaml 中 yolo.{model_key} 配置的模型 {path}'
                if model_required:
                    raise ValueError(message)
                get_logger('robot_launch').warning(message)
                model = ''
            else:
                model = str(path)
    task_params = settings.get('task_node', {}).get('ros__parameters', {})
    delivery = task_params.get('delivery') or {}
    zone_long_edge_m = (float(delivery['zone_long_edge']) / 100 if 'zone_long_edge' in delivery
                        else float(delivery.get('zone_long_edge_m', 0.66)))
    trans = task_params.get('trans', {})
    # 追踪测试、正式任务和预览上的十字使用同一参考点。
    point = task_params.get('point', {})
    point_x, point_y = float(point.get('x0', 640.0)), float(point.get('y0', 630.0))
    grab = task_params.get('grab') or {}
    verify_min_y = int(grab.get('verify_min_y', 200))
    verify_x_offset = int(grab.get('verify_x_offset', 0))
    camera = settings.get('camera_node', {}).get('ros__parameters', {})
    raw_calib = {} if (source == 'http' or sim_distribute) else (camera.get('calibration') or {})
    calib_overrides = {
        'calibration.calib_width': int(raw_calib.get('calib_width', camera.get('width', 1280))),
        'calibration.calib_height': int(raw_calib.get('calib_height', camera.get('height', 720))),
        'calibration.fx': float(raw_calib.get('fx', 0.0)),
        'calibration.fy': float(raw_calib.get('fy', 0.0)),
        'calibration.cx': float(raw_calib.get('cx', 0.0)),
        'calibration.cy': float(raw_calib.get('cy', 0.0)),
        'calibration.dist_coeffs': [float(v) for v in raw_calib.get('dist_coeffs', [0.0, 0.0, 0.0, 0.0, 0.0])],
        'calibration.forward_m': float(raw_calib.get('forward_m', 0.122)),
        'calibration.right_m': float(raw_calib.get('right_m', 0.0)),
        'calibration.height_m': float(raw_calib.get('height_m', 0.149)),
        'calibration.pitch_offset_deg': float(raw_calib.get('pitch_offset_deg', 0.0)),
        'calibration.tilt_radius_m': float(raw_calib.get('tilt_radius_m', 0.0)),
    }
    simulate_uart = value('simulate_uart') == 'true'
    if simulate_uart and (not uart.startswith('/dev/pts/') or mode not in ('track', 'getobj', 'deliver')):
        raise ValueError('用 tools/run.sh 为追踪、抓取或投放测试启动 STM32 模拟器')
    fps = int(value('camera_fps') or camera.get('FPS', 50))
    FOURCC = value('camera_fourcc') or camera.get('FOURCC', 'MJPG')
    if source not in ('usb', 'http') or (source == 'http' and not url):
        raise ValueError('source: usb / http（需要 camera_url）')
    if mode not in ('preview', 'track', 'camera_test', 'getobj', 'deliver'):
        raise ValueError('mode: preview / track / camera_test / getobj / deliver')
    if mode == 'camera_test' and uart:
        raise ValueError('摄像头测试只运行采图和预览')
    if mode in ('getobj', 'deliver') and not uart:
        raise ValueError(f'{mode} 测试需提供串口（或 simulate_uart:=true）')
    if mode == 'deliver' and value('team') not in ('red', 'blue'):
        raise ValueError('deliver 测试需指定 team:=red 或 team:=blue')
    if model_required and not model:
        raise ValueError(f'请在 robot.yaml 的 inference_node.ros__parameters.yolo.{model_key} 填写模型路径')

    # 先读 robot.yaml，再用本次 launch 传进来的参数覆盖同名配置。
    def node(package, executable, **overrides):
        return Node(package=package, executable=executable, output='screen',
                    parameters=[config, overrides])

    def flatten(section, prefix=''):
        out = {}
        for key, val in (section or {}).items():
            if isinstance(val, dict):
                out.update(flatten(val, f'{prefix}{key}.'))
            else:
                out[f'{prefix}{key}'] = val
        return out

    # 默认链路：相机 → 感知节点转发画面 → HTTP 服务。
    preview = {}
    for name in ('preview_width', 'preview_height'):
        if value(name):
            preview[name] = int(value(name))
    actions = [
        node('desktop_server_pkg', 'desktop_server_node', camera_source=source, mode=mode, yolo_enabled=bool(model), port=int(value('port')),
             camera_settle_ms=int(delivery.get('wait_stable_ms', delivery.get('camera_settle_ms', 500))),
             **{'delivery.preview_hold_ms': int(delivery.get('preview_hold_ms', 1500)),
                'delivery.zone_long_edge_m': zone_long_edge_m,
                'delivery.pitch_correction_limit_deg': float(delivery.get('pitch_correction_limit_deg', 0.0)),
                'delivery.pitch_correction_max_camera_deg': float(delivery.get('pitch_correction_max_camera_deg', 25.0))},
             **{'point.x0': point_x, 'point.y0': point_y, 'grab.verify_min_y': verify_min_y,
                'grab.verify_x_offset': verify_x_offset,
                'grab.verify_half_top_ratio': float(grab.get('verify_half_top_ratio', .11)),
                'grab.verify_half_bottom_ratio': float(grab.get('verify_half_bottom_ratio', .24)),
                'trans.corridor_half_m': float(trans.get('corridor_half_m', 0.025)), **calib_overrides, **preview}),
        node('vision_pkg', 'perception_node', detect=bool(model), pair_safety=bool(model),
             camera_settle_ms=trans.get('camera_settle_ms', 400), **calib_overrides),
        node('vision_pkg', 'camera_node', device=value('camera_device'),
             url=url, FPS=fps, FOURCC=FOURCC),
    ]
    if model or mode == 'camera_test' or value('safety_detector') == 'true':
        actions.append(node('vision_pkg', 'safety_detector_node', paired=bool(model)))
    # 有模型才做推理。串口由 uart 启用，追踪测试和正式任务只选其中一个。
    if model:
        actions.append(node('vision_pkg', 'inference_node', **{'yolo.model_path': model}))
    if uart:
        actions.append(node('communication_pkg', 'serial_node', team=value('team'), max_pitch_deg=camera.get('max_pitch_deg', 80), **{'uart.device': uart}))
    if mode == 'track':
        overrides = {'use_uart': bool(uart),
                     'point.x0': point_x, 'point.y0': point_y, 'camera_deg': trans.get('search_camera_1', 30),
                     'camera_settle_ms': trans.get('camera_settle_ms', 400)}
        if value('color'):
            overrides['color'] = value('color')
        for name in ('dx_thres', 'dy_thres'):
            overrides[name] = int(value(name) or trans.get(name, trans.get('align_px', 20)))
        actions.append(node('tests_pkg', 'track_test_node', **overrides))
    elif mode == 'camera_test':
        actions.append(node('tests_pkg', 'camera_test_node'))
    elif mode == 'getobj':
        getobj = {}
        for section in ('point', 'trans', 'grab'):
            getobj.update(flatten(task_params.get(section), f'{section}.'))
        for name in ('dx_thres', 'dy_thres'):
            if value(name):
                getobj[f'trans.{name}'] = int(value(name))
        getobj.update({
            'vision_timeout_s': float(value('vision_timeout_s')),
            'grab.width': int(camera.get('width', 1280)),
            'grab.height': int(camera.get('height', 720)),
            'trans.first': value('first') == 'true',
            **calib_overrides,
        })
        actions.append(node('tests_pkg', 'getobj_test_node', **getobj))
    elif uart:
        task = {'vision_timeout_s': float(value('vision_timeout_s')),
                'grab.width': int(camera.get('width', 1280)), 'grab.height': int(camera.get('height', 720)),
                **calib_overrides}
        if sim_distribute:
            task.update({'distribute.use_sim_clock': True, 'delivery.enabled': value('safety_detector') == 'true',
                         'distribute.approach_cm': 55,
                         'distribute.red_to_blue_deg': 270})
        if value('delivery') in ('true', 'false'):
            task['delivery.enabled'] = value('delivery') == 'true'
        if mode == 'deliver':
            deliver = flatten(task_params) | task
            deliver['delivery.enabled'] = True
            actions.append(node('tests_pkg', 'deliver_test_node', **deliver))
        else:
            actions.append(node('action_pkg', 'task_node', **task))
    return actions


def generate_launch_description():
    config = Path(get_package_share_directory('robot_launch')) / 'config/robot.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(config)),
        DeclareLaunchArgument('source', default_value='usb'),
        DeclareLaunchArgument('camera_url', default_value=''),
        DeclareLaunchArgument('camera_device', default_value='auto'),
        DeclareLaunchArgument('camera_fps', default_value=''),
        DeclareLaunchArgument('camera_fourcc', default_value=''),
        DeclareLaunchArgument('port', default_value='18080'),
        DeclareLaunchArgument('preview_width', default_value=''),
        DeclareLaunchArgument('preview_height', default_value=''),
        DeclareLaunchArgument('uart', default_value=''),
        DeclareLaunchArgument('team', default_value=''),
        DeclareLaunchArgument('vision_timeout_s', default_value='0.5'),
        DeclareLaunchArgument('sim_distribute', default_value='false'),
        DeclareLaunchArgument('simulate_uart', default_value='false'),
        DeclareLaunchArgument('mode', default_value='preview'),
        DeclareLaunchArgument('safety_detector', default_value='false'),
        DeclareLaunchArgument('delivery', default_value=''),
        DeclareLaunchArgument('color', default_value=''),
        DeclareLaunchArgument('first', default_value=''),
        DeclareLaunchArgument('dx_thres', default_value='', description='Horizontal dead zone for the track test in pixels'),
        DeclareLaunchArgument('dy_thres', default_value='', description='Vertical dead zone for the track test in pixels'),
        OpaqueFunction(function=nodes),
    ])

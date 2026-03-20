#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import requests
from threading import Lock
import time
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover - environment-dependent
    yaml = None

class HttpCameraNode(Node):
    # 白名单：初始化时仅发送这些参数（其他参数保持摄像头默认，不主动设置）
    INIT_PARAMS = {
        'framesize', 'quality', 'brightness', 'contrast', 'saturation',
        'ae_level', 'aec', 'aec_value', 'aec2', 'led_intensity'
    }

    def _find_source_params_file(self):
        """Try to resolve src/config/params.yaml in common colcon workspaces."""
        package_name = 'xiao_camera_driver'
        module_path = Path(__file__).resolve()

        # Source layout: .../src/xiao_camera_driver/xiao_camera_driver/http_camera_node.py
        direct_candidate = module_path.parents[1] / 'config' / 'params.yaml'
        if direct_candidate.exists():
            return direct_candidate

        # Installed layout fallback: search upward for .../src/<package>/config/params.yaml
        for parent in module_path.parents:
            candidate = parent / 'src' / package_name / 'config' / 'params.yaml'
            if candidate.exists():
                return candidate

        return None

    def _load_source_params(self):
        """Load ros__parameters from source yaml if available."""
        if yaml is None:
            self.get_logger().warn('PyYAML not available, fallback to hardcoded defaults')
            return {}

        params_file = self._find_source_params_file()
        if params_file is None:
            self.get_logger().warn('Source params.yaml not found, fallback to hardcoded defaults')
            return {}

        try:
            with params_file.open('r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
        except Exception as e:
            self.get_logger().error(f'Failed to read source params file: {e}')
            return {}

        params = data.get('http_camera_node', {}).get('ros__parameters', {})
        if not isinstance(params, dict):
            self.get_logger().warn('Invalid ros__parameters format in source params.yaml')
            return {}

        self.get_logger().info(f'Loaded parameters from source file: {params_file}')
        return params

    def _declare_param(self, name, fallback):
        """Declare parameter using source yaml value when present."""
        value = self.yaml_defaults.get(name, fallback)
        self.declare_parameter(name, value)

    def __init__(self):
        super().__init__('http_camera_node')
        self.yaml_defaults = self._load_source_params()
        
        # ========== 声明参数（默认值可由YAML覆盖）==========
        # 网络相关
        self._declare_param('camera_ip', '192.168.1.123')
        self._declare_param('stream_port', 81)
        self._declare_param('control_port', 80)
        self._declare_param('stream_path', '/stream')
        self._declare_param('frame_id', 'camera_frame')
        self._declare_param('fps', 30)
        
        # ========== 摄像头控制参数（与HTML页面完全对应）==========
        self._declare_param('framesize', 'HD')
        self._declare_param('quality', 15)
        self._declare_param('brightness', 0)
        self._declare_param('contrast', 0)
        self._declare_param('saturation', 0)
        self._declare_param('sharpness', 0)           # 不主动初始化
        self._declare_param('denoise', 0)              # 不主动初始化
        self._declare_param('ae_level', 0)
        self._declare_param('gainceiling', 0)          # 不主动初始化
        self._declare_param('special_effect', 0)       # 不主动初始化
        self._declare_param('awb', True)               # 不主动初始化
        self._declare_param('dcw', True)               # 不主动初始化
        self._declare_param('awb_gain', True)          # 不主动初始化
        self._declare_param('wb_mode', 0)              # 不主动初始化
        self._declare_param('aec', True)
        self._declare_param('aec_value', 320)
        self._declare_param('aec2', True)
        self._declare_param('agc', True)               # 不主动初始化
        self._declare_param('agc_gain', 5)             # 不主动初始化
        self._declare_param('raw_gma', True)           # 不主动初始化
        self._declare_param('lenc', True)              # 不主动初始化
        self._declare_param('hmirror', False)          # 不主动初始化
        self._declare_param('vflip', False)            # 不主动初始化
        self._declare_param('bpc', False)              # 不主动初始化
        self._declare_param('wpc', True)               # 不主动初始化
        self._declare_param('colorbar', False)         # 不主动初始化
        self._declare_param('led_intensity', 0)
        self._declare_param('face_detect', False)      # 不主动初始化
        self._declare_param('face_recognize', False)   # 不主动初始化
        
        # ========== 获取网络参数 ==========
        ip = self.get_parameter('camera_ip').value
        stream_port = self.get_parameter('stream_port').value
        control_port = self.get_parameter('control_port').value
        stream_path = self.get_parameter('stream_path').value
        self.frame_id = self.get_parameter('frame_id').value
        target_fps = self.get_parameter('fps').value
        
        self.control_base_url = f'http://{ip}:{control_port}'
        self.stream_url = f'http://{ip}:{stream_port}{stream_path}'
        self.get_logger().info(f'Stream URL: {self.stream_url}')
        self.get_logger().info(f'Control URL: {self.control_base_url}/control')
        
        # ========== 初始化摄像头参数（仅发送白名单内的参数）==========
        self._init_camera_params()
        
        # 注册参数回调，支持运行时动态修改
        self.add_on_set_parameters_callback(self.parameters_callback)

        # ========== 创建发布者 ==========
        self.publisher = self.create_publisher(Image, '/xiao/camera/image_raw', 10)
        self.bridge = CvBridge()
        
        # ========== 打开视频流（带重试机制）==========
        self.cap = None
        self._open_stream_with_retry()
        if self.cap is None or not self.cap.isOpened():
            self.get_logger().error('Failed to open video stream after retries')
            raise RuntimeError('Cannot open stream')
        
        # ========== 设置定时器发布图像 ==========
        self.timer_period = 1.0 / target_fps
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        
        self.lock = Lock()
        self.get_logger().info('HttpCameraNode started')
    
    def _open_stream_with_retry(self, retries=3, delay=1.0):
        """尝试打开视频流，支持重试"""
        for i in range(retries):
            self.get_logger().info(f'Attempting to open stream (try {i+1}/{retries})')
            cap = cv2.VideoCapture(self.stream_url)
            if cap.isOpened():
                self.cap = cap
                self.get_logger().info('Stream opened successfully')
                return
            else:
                self.get_logger().warn(f'Failed to open stream, retrying in {delay}s...')
                time.sleep(delay)
        self.get_logger().error('All retries failed')
    
    # ---------- 初始化摄像头参数（仅发送白名单内的参数）----------
    def _init_camera_params(self):
        """遍历白名单参数，若值有效则发送设置请求"""
        params = []
        
        # 分辨率映射表
        framesize_map = {
            '96X96': 0, 'QQVGA': 1, 'QCIF': 2, 'HQVGA': 3, '240X240': 4,
            'QVGA': 5, 'CIF': 6, 'HVGA': 7, 'VGA': 8, 'SVGA': 9,
            'XGA': 10, 'HD': 11, 'SXGA': 12, 'UXGA': 13, 'FHD': 14,
            'P_HD': 15, 'P_3MP': 16, 'QXGA': 17
        }
        
        # 处理 framesize（特殊处理）
        if 'framesize' in self.INIT_PARAMS:
            fs_val = self.get_parameter('framesize').value
            if fs_val is not None:
                if isinstance(fs_val, str):
                    fs_val = framesize_map.get(fs_val.upper(), -1)
                if fs_val >= 0:
                    params.append(('framesize', fs_val))
        
        # 处理其他数值参数
        numeric_params = [
            ('quality', 0, 63),
            ('brightness', -3, 3),
            ('contrast', -3, 3),
            ('saturation', -4, 4),
            ('ae_level', -5, 5),
            ('aec_value', 0, 1536),
            ('led_intensity', 0, 255)
        ]
        for var, minv, maxv in numeric_params:
            if var in self.INIT_PARAMS:
                val = self.get_parameter(var).value
                if val is not None and minv <= val <= maxv:
                    params.append((var, val))
        
        # 处理布尔参数
        bool_params = ['aec', 'aec2']
        for var in bool_params:
            if var in self.INIT_PARAMS:
                val = self.get_parameter(var).value
                if val is not None:
                    params.append((var, 1 if val else 0))
        
        # 发送所有有效参数（加小延迟避免请求过快）
        for var, val in params:
            self.set_camera_param(var, val)
            time.sleep(0.1)  # 增加间隔至100ms
    
    # ---------- 发送单个参数设置请求 ----------
    def set_camera_param(self, var, val, timeout=3):
        """发送HTTP请求设置摄像头参数"""
        url = f'{self.control_base_url}/control'
        params = {'var': var, 'val': val}
        try:
            response = requests.get(url, params=params, timeout=timeout)
            if response.status_code == 200:
                self.get_logger().info(f'Set {var} to {val} (OK)')
            else:
                self.get_logger().warn(f'Failed to set {var}: HTTP {response.status_code}')
        except requests.exceptions.Timeout:
            self.get_logger().error(f'Timeout setting {var}')
        except Exception as e:
            self.get_logger().error(f'Error setting {var}: {e}')
    
    # ---------- 定时器回调：获取视频帧并发布 ----------
    def timer_callback(self):
        if self.cap is None:
            return
        with self.lock:
            ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to grab frame, reconnecting...')
            with self.lock:
                self.cap.release()
                self._open_stream_with_retry()
            return
        
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.publisher.publish(msg)
    
    # ---------- 参数动态回调 ----------
    def parameters_callback(self, params):
        for param in params:
            name = param.name
            value = param.value
            
            # 分辨率特殊处理（字符串转数值）
            if name == 'framesize':
                if isinstance(value, str):
                    framesize_map = {
                        '96X96': 0, 'QQVGA': 1, 'QCIF': 2, 'HQVGA': 3, '240X240': 4,
                        'QVGA': 5, 'CIF': 6, 'HVGA': 7, 'VGA': 8, 'SVGA': 9,
                        'XGA': 10, 'HD': 11, 'SXGA': 12, 'UXGA': 13, 'FHD': 14,
                        'P_HD': 15, 'P_3MP': 16, 'QXGA': 17
                    }
                    mapped = framesize_map.get(value.upper(), -1)
                    if mapped >= 0:
                        self.set_camera_param('framesize', mapped)
                else:
                    self.set_camera_param('framesize', value)
            
            # 布尔参数转换为0/1
            elif name in ['awb', 'dcw', 'awb_gain', 'aec', 'aec2', 'agc',
                          'raw_gma', 'lenc', 'hmirror', 'vflip', 'bpc', 'wpc',
                          'colorbar', 'face_detect', 'face_recognize']:
                self.set_camera_param(name, 1 if value else 0)
            
            # 数值参数（直接发送）
            elif name in ['quality', 'brightness', 'contrast', 'saturation', 'sharpness',
                          'denoise', 'ae_level', 'gainceiling', 'special_effect',
                          'aec_value', 'agc_gain', 'led_intensity', 'wb_mode']:
                self.set_camera_param(name, value)
            
            else:
                self.get_logger().debug(f'Unhandled parameter: {name}')
        
        return rclpy.parameter.ParameterCallbackResult.SUCCESS
    
    def destroy_node(self):
        if self.cap:
            self.cap.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = HttpCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
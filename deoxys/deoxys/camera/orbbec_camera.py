from typing import Optional, Tuple, List, Dict
import numpy as np
import cv2
import json
import os
from pyorbbecsdk import *

# Camera intrinsics - you may need to update these values for your Orbbec camera
serial_number_to_cam_intr = {
    # Add your Orbbec camera serial numbers and intrinsics here
    # Example format:
    # "SERIAL_NUMBER": {"fx": 000.0, "fy": 000.0, "px": 000.0, "py": 000.0},
}

def frame_to_bgr_image(frame):
    """Convert frame data to BGR image."""
    data = frame.get_data()
    width = frame.get_width()
    height = frame.get_height()
    format = frame.get_format()

    if format == OBFormat.BGR:
        return np.frombuffer(data, dtype=np.uint8).reshape((height, width, 3))
    elif format == OBFormat.RGB:
        rgb = np.frombuffer(data, dtype=np.uint8).reshape((height, width, 3))
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    elif format == OBFormat.YUYV:
        yuyv = np.frombuffer(data, dtype=np.uint8).reshape((height, width, 2))
        bgr = cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUYV)
        return bgr
    elif format == OBFormat.MJPG:
        return cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    else:
        raise ValueError(f"Unsupported format: {format}")

class Camera:
    def __init__(self, serial_number: Optional[str]=None, camera_width: int=640, camera_height: int=480, camera_fps: int=30,
                 auto_white_balance: bool=False, white_balance_temp: int=4500, auto_exposure: bool=False, exposure: int=8000, gain: int=16,
                 enable_depth: bool=True, depth_width: Optional[int]=None, depth_height: Optional[int]=None,
                 color_format: str="MJPG", align_depth_to_color: bool=False) -> None:
        
        self.camera_width = camera_width
        self.camera_height = camera_height
        self.camera_fps = camera_fps
        self.serial_number = serial_number
        self.enable_depth = bool(enable_depth)
        self.align_depth_to_color = bool(align_depth_to_color)
        self.depth_width = int(depth_width or camera_width)
        self.depth_height = int(depth_height or camera_height)
        color_formats = {
            "MJPG": OBFormat.MJPG,
            "YUYV": OBFormat.YUYV,
            "RGB": OBFormat.RGB,
            "BGR": OBFormat.BGR,
        }
        try:
            self.color_format = color_formats[color_format.upper()]
        except KeyError as exc:
            raise ValueError(f"unsupported color_format: {color_format}") from exc
        # Initialize Orbbec camera
        self.context = Context()
        device_list = self.context.query_devices()
        
        if device_list.get_count() == 0:
            raise RuntimeError("No device connected")
            
        # Find device with matching serial number or use the first one
        self.device = None
        if serial_number is not None:
            for i in range(device_list.get_count()):
                device = device_list.get_device_by_index(i)
                device_info = device.get_device_info()
                if device_info.get_serial_number() == serial_number:
                    self.device = device
                    break

        if self.device is None:
            self.device = device_list.get_device_by_index(0)
            
        self.pipeline = Pipeline(self.device)
        self.config = Config()
        
        # Initialize profile lists as None
        self.color_matching_profile = None
        self.depth_matching_profile = None
        
        self.color_profile_list = None
        self.depth_profile_list = None
        
        # Configure streams using profile lists.
        # Prefer requested size, then DROID-like 16:9 / near-16:9 fallbacks.
        color_resolution_fallbacks = [
            (self.camera_width, self.camera_height),
            (1280, 720),
            (1280, 800),
            (640, 360),
            (640, 480),
        ]
        depth_resolution_fallbacks = [
            (self.depth_width, self.depth_height),
            (640, 480),
            (640, 400),
            (1280, 720),
            (1280, 800),
        ]

        try:
            self.color_profile_list = self.pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
            color_profile = None
            for width, height in color_resolution_fallbacks:
                try:
                    candidate = self.color_profile_list.get_video_stream_profile(
                        width, height, self.color_format, self.camera_fps
                    )
                except OBError:
                    candidate = None
                if candidate is not None:
                    color_profile = candidate
                    self.color_matching_profile = candidate
                    self.camera_width = width
                    self.camera_height = height
                    print(
                        f"{self.serial_number}: Found matching profile: {self.color_format.name}, "
                        f"{width}x{height} @ {self.camera_fps}fps"
                    )
                    break

            if color_profile is None:
                print(
                    f"Warning: Could not find {self.color_format.name} profile near "
                    f"{self.camera_width}x{self.camera_height} @ {self.camera_fps}fps"
                )
                print("Using default profile instead")
                color_profile = self.color_profile_list.get_default_video_stream_profile()
                self.color_matching_profile = color_profile
                self.camera_width = color_profile.get_width()
                self.camera_height = color_profile.get_height()

            print(
                f"Selected color profile: {color_profile.get_format()}, "
                f"{color_profile.get_width()}x{color_profile.get_height()} @ "
                f"{color_profile.get_fps()}fps"
            )
            self.config.enable_stream(color_profile)
            self.has_color = True
        except OBError as e:
            print(f"Color sensor not available: {e}")
            self.has_color = False
            
        try:
            if not self.enable_depth:
                raise StopIteration
            self.depth_profile_list = self.pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)

            self.depth_matching_profile = None

            # Depth 常用格式顺序（根据实际相机支持情况调整）
            preferred_formats = [
                OBFormat.Y16,   # 16bit 最常见
                OBFormat.Y11,   # 11bit（部分高帧率模式）
                OBFormat.Y12,
                OBFormat.Y14,
            ]

            for width, height in depth_resolution_fallbacks:
                if self.depth_matching_profile is not None:
                    break
                for fmt in preferred_formats:
                    try:
                        candidate = self.depth_profile_list.get_video_stream_profile(
                            width, height, fmt, self.camera_fps
                        )
                    except OBError:
                        candidate = None
                    if candidate is not None:
                        self.depth_matching_profile = candidate
                        print(f"Depth: Found {fmt.name} {width}x{height} @ {self.camera_fps}fps")
                        break

            # 如果上面全都失败，使用默认
            if self.depth_matching_profile is None:
                print(f"Depth: Warning: Cannot find desired resolution/format, falling back to default")
                self.depth_matching_profile = self.depth_profile_list.get_default_video_stream_profile()

            print(f"Depth final profile → {self.depth_matching_profile.get_format().name}, "
                f"{self.depth_matching_profile.get_width()}x{self.depth_matching_profile.get_height()} @ {self.depth_matching_profile.get_fps()}fps")

            self.config.enable_stream(self.depth_matching_profile)
            self.has_depth = True
        except StopIteration:
            print(f"Depth disabled for {self.serial_number}")
            self.has_depth = False
        except OBError as e:
            print(f"Depth sensor not available: {e}")
            self.has_depth = False
        self.config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)

        if self.align_depth_to_color and self.has_color and self.has_depth:
            try:
                self.pipeline.enable_frame_sync()
            except Exception as e:
                print(f"Warning: Could not enable frame sync: {e}")
        self.pipeline.start(self.config)
        self.align_filter = None
        if self.align_depth_to_color and self.has_color and self.has_depth:
            try:
                self.align_filter = AlignFilter(
                    align_to_stream=OBStreamType.COLOR_STREAM
                )
                print(f"{self.serial_number}: SW depth-to-color alignment enabled")
            except Exception as e:
                raise RuntimeError(f"could not enable depth-to-color alignment: {e}") from e

        try:
            # Try to set white balance
            if not auto_white_balance:
                self.device.set_bool_property(OBPropertyID.OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL, False)
                self.device.set_int_property(OBPropertyID.OB_PROP_COLOR_WHITE_BALANCE_INT, white_balance_temp)
                print(f"White balance temperature set to {white_balance_temp}K")
            else:
                self.device.set_bool_property(OBPropertyID.OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL, True)
                print("Auto white balance enabled")

                auto_wb = self.device.get_bool_property(OBPropertyID.OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL)
                wb_temp = self.device.get_int_property(OBPropertyID.OB_PROP_COLOR_WHITE_BALANCE_INT)
                print(f"Current white balance settings: auto={auto_wb}, temp={wb_temp}K")
        except Exception as e:
            print(f"Failed to get current white balance settings: {e}")
        
        if not auto_exposure:
            self.device.set_bool_property(OBPropertyID.OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, False)
            self.device.set_int_property(OBPropertyID.OB_PROP_COLOR_EXPOSURE_INT, exposure)
            self.device.set_int_property(OBPropertyID.OB_PROP_COLOR_GAIN_INT, gain)
            print(f"Manual exposure set: {exposure}μs, gain {gain}")

        # Get first frames to get depth scale.
        frames = self.pipeline.wait_for_frames(100)
        if frames is None:
            print("Warning: Could not get initial frames, using default depth scale")
            self.depth_scale = 0.001  # default value in meters
        else:
            depth_frame = frames.get_depth_frame() if self.has_depth else None
            if depth_frame is not None:
                self.depth_scale = depth_frame.get_depth_scale()
                print("Depth Scale is: ", self.depth_scale)
            elif self.has_depth:
                self.depth_scale = 0.001  # default value in meters
                print("Warning: Could not get depth scale, using default:", self.depth_scale)
            else:
                self.depth_scale = 0.001

    def close(self):
        self.pipeline.stop()

    def get_frame(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Args:
            filter bool optional Whether to apply filters to depth frames. Defaults to True.
        Returns:
            color_image np.ndarray shape=(H, W, 3) Color image(BGR)
            depth_image np.ndarray shape=(H, W) Depth image in meters
        """
        frames = self.pipeline.wait_for_frames(100)
        if frames is None:
            print(f"{self.serial_number}: Warning: Could not get frames")
            return None, None
        if self.align_filter is not None:
            aligned = self.align_filter.process(frames)
            frames = aligned.as_frame_set() if aligned is not None else None
            if frames is None:
                print(f"{self.serial_number}: Warning: Could not align depth to color")
                return None, None
        
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        
        color_image = None
        if color_frame is not None:
            try:
                color_image = frame_to_bgr_image(color_frame)
            except Exception as e:
                print(f"Error converting color frame: {e}")
                color_image = None
        
        depth_image = None
        if depth_frame is not None:
            try:
                depth_data = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
                depth_height = depth_frame.get_height()
                depth_width = depth_frame.get_width()
                expected_size = depth_height * depth_width
                if depth_data.size != expected_size:
                    raise ValueError(
                        f"depth buffer has {depth_data.size} values, expected {expected_size} "
                        f"for {depth_width}x{depth_height}"
                    )
                depth_image = (
                    depth_data.reshape(depth_height, depth_width).astype(np.float32)
                    * self.depth_scale
                )
            except Exception as e:
                print(f"Error converting depth frame: {e}")
                depth_image = None
        
        return color_image, depth_image

    def get_camera_intrinsics(self, use_raw=False, serial_number: Optional[str]=None):
        """
        Args:
            use_raw bool optional Whether to use the camera intrinsics from the raw stream. Defaults to False.
        Returns:
            {
                "fx": Focal length x,
                "fy": Focal length y,
                "px": Principal point x,
                "py": Principal point y
            }
        """
        if use_raw:
            try:
                color_intrinsics = None
                depth_intrinsics = None
                if self.color_matching_profile is not None:
                    color_intrinsics = self.color_matching_profile.get_intrinsic()
                if self.depth_matching_profile is not None:
                    depth_intrinsics = self.depth_matching_profile.get_intrinsic()
                return {
                    "color": color_intrinsics,
                    "depth": depth_intrinsics
                }
            except Exception as e:
                print(f"Warning: Could not get intrinsics from camera: {e}")
                return None

class MultiCamera:
    def __init__(self, serial_numbers: Optional[List[str]]=None, camera_width: int=640, camera_height: int=480, fps: int=30,
                 auto_white_balance: bool=False, white_balance_temp: int=4500, auto_exposure: bool=False, exposure: int=8000, gain: int=16,
                 config_file: Optional[str]=None) -> None:
        """
        初始化多相机系统
        
        Args:
            serial_numbers: 要使用的相机序列号列表，None 表示使用所有连接的相机
            camera_width: 默认相机宽度
            camera_height: 默认相机高度
            fps: 默认帧率
            auto_white_balance: 默认自动白平衡
            white_balance_temp: 默认白平衡温度
            auto_exposure: 默认自动曝光
            exposure: 默认曝光值
            gain: 默认增益
            config_file: 配置文件路径，如果提供则从配置文件加载设置（优先级高于默认参数）
        """
        # 默认配置参数
        self.default_config = {
            "camera_width": camera_width,
            "camera_height": camera_height,
            "fps": fps,
            "auto_white_balance": auto_white_balance,
            "white_balance_temp": white_balance_temp,
            "auto_exposure": auto_exposure,
            "exposure": exposure,
            "gain": gain,
            "enable_depth": True,
            "depth_width": camera_width,
            "depth_height": camera_height,
            "color_format": "MJPG",
            "align_depth_to_color": False,
        }
        
        # 从配置文件加载设置（如果提供）
        self.camera_configs = {}
        if config_file is not None:
            self.camera_configs = self.load_config(config_file)
            print(f"Loaded configuration from {config_file}")
            # 如果用户没显式指定 serial_numbers，则默认使用配置文件里的 serial 列表
            # 这样即使后续设备枚举偶发失败，也能继续尝试按 serial 直接打开
            if serial_numbers is None and len(self.camera_configs) > 0:
                serial_numbers = list(self.camera_configs.keys())
        
        # Initialize context and get all available devices
        context = Context()
        device_list = context.query_devices()
        
        if device_list.get_count() == 0:
            raise RuntimeError("No devices connected")
            
        # Get all available serial numbers
        all_serial_numbers = []
        enumeration_errors = []
        for i in range(device_list.get_count()):
            try:
                device = device_list.get_device_by_index(i)
                device_info = device.get_device_info()
                serial_number = device_info.get_serial_number()
                print('Found device:', device_info.get_name(), serial_number)
                all_serial_numbers.append(serial_number)
            except Exception as e:
                # 某些情况下枚举时打开 UVC 设备会失败（例如设备被占用/USB不稳定/权限问题）。
                # 不让单个坏设备导致整个 MultiCamera 初始化崩溃：跳过并继续枚举其它设备。
                print(f"Warning: Failed to open device index {i} during enumeration: {e}")
                enumeration_errors.append((i, str(e)))
                continue

        # 如果系统报告有设备，但枚举时一个都无法打开：
        # - 若 serial_numbers 为空：直接报错（无法继续）
        # - 若 serial_numbers 非空：允许继续，后面会尝试按 serial 打开，并给出更具体的失败信息
        if device_list.get_count() > 0 and len(all_serial_numbers) == 0:
            details = "; ".join([f"idx={i}: {msg}" for i, msg in enumeration_errors[:5]])
            if serial_numbers is None or len(serial_numbers) == 0:
                raise RuntimeError(
                    "Failed to enumerate any camera device (uvc_open failed for all indices). "
                    "This is usually caused by another process holding the cameras, USB/bandwidth/power instability, "
                    "or missing permissions. "
                    f"device_count={device_list.get_count()}. "
                    f"examples: {details}"
                )
            else:
                print(
                    "Warning: Failed to enumerate serial numbers (uvc_open failed for all indices), "
                    "but serial_numbers is provided. Will try opening cameras by serial directly. "
                    f"device_count={device_list.get_count()}. examples: {details}"
                )

        if serial_numbers is None and len(all_serial_numbers) > 0:
            serial_numbers = all_serial_numbers
        elif serial_numbers is not None and len(all_serial_numbers) > 0:
            for serial_number in serial_numbers:
                if serial_number not in all_serial_numbers:
                    raise RuntimeError(f"Device with serial number {serial_number} not found, available devices: {all_serial_numbers}")
        else:
            # 枚举失败且没有 all_serial_numbers，但 serial_numbers 可能来自 config_file
            if serial_numbers is None or len(serial_numbers) == 0:
                raise RuntimeError("No matching devices found")

        print("Using cameras with serial numbers: ", serial_numbers)
            
        # 初始化每个相机，使用配置文件中的设置（如果有）或默认参数
        self.cameras = {}
        camera_open_errors = []
        for serial_number in serial_numbers:
            # 获取该相机的配置（配置文件优先，否则使用默认值）
            if serial_number in self.camera_configs:
                config = self.camera_configs[serial_number]
                print(f"Using config from file for camera {serial_number}")
            else:
                config = self.default_config.copy()
                print(f"Using default config for camera {serial_number}")
            
            try:
                print(config["camera_width"], config["camera_height"], config["fps"], config["auto_white_balance"], config["white_balance_temp"], config["auto_exposure"], config["exposure"], config["gain"])
                self.cameras[serial_number] = Camera(
                    serial_number=serial_number,
                    camera_width=config["camera_width"],
                    camera_height=config["camera_height"],
                    camera_fps=config["fps"],
                    auto_white_balance=config["auto_white_balance"],
                    white_balance_temp=config["white_balance_temp"],
                    auto_exposure=config["auto_exposure"],
                    exposure=config["exposure"],
                    gain=config["gain"],
                    enable_depth=config.get("enable_depth", True),
                    depth_width=config.get("depth_width", config["camera_width"]),
                    depth_height=config.get("depth_height", config["camera_height"]),
                    color_format=config.get("color_format", "MJPG"),
                    align_depth_to_color=config.get("align_depth_to_color", False),
                )
                # 保存当前配置到 camera_configs 中（用于后续保存）
                self.camera_configs[serial_number] = config
            except Exception as e:
                print(f"Warning: Failed to initialize camera {serial_number}: {e}")
                camera_open_errors.append((serial_number, str(e)))
                continue

        if len(self.cameras) == 0:
            details = "; ".join([f"{sn}: {msg}" for sn, msg in camera_open_errors[:5]])
            raise RuntimeError(
                "Failed to initialize any camera. "
                "This is usually caused by another process holding the cameras, USB/bandwidth/power instability, "
                "or missing permissions. "
                f"attempted_serials={serial_numbers}. examples: {details}"
            )

        # Warm up cameras
        for _ in range(20):
            print("Warming up cameras...")
            self.get_frame()

    def close(self):
        for camera in self.cameras.values():
            camera.close()

    def get_frame(self, serial_numbers: Optional[List[str]]=None) -> Dict[str, Tuple[np.ndarray, np.ndarray]]:
        if serial_numbers is None:
            serial_numbers = list(self.cameras.keys())
        return {
            serial_number: self.cameras[serial_number].get_frame()
            for serial_number in serial_numbers
        }
    
    def get_camera_intrinsics(self, serial_numbers: Optional[List[str]]=None, use_raw=False) -> Dict[str, Dict[str, float]]:
        if serial_numbers is None:
            serial_numbers = self.cameras.keys()
        return {
            serial_number: self.cameras[serial_number].get_camera_intrinsics(use_raw, serial_number)
            for serial_number in serial_numbers
        }
    
    @staticmethod
    def load_config(config_file: str) -> Dict[str, Dict]:
        """
        从配置文件加载相机配置
        
        Args:
            config_file: 配置文件路径
            
        Returns:
            字典，键为相机序列号，值为该相机的配置参数字典
            
        配置文件格式示例（JSON）：
        {
            "SERIAL_NUMBER_1": {
                "camera_width": 1280,
                "camera_height": 720,
                "fps": 30,
                "auto_white_balance": false,
                "white_balance_temp": 4500,
                "auto_exposure": false,
                "exposure": 8000,
                "gain": 16
            },
            "SERIAL_NUMBER_2": {
                ...
            }
        }
        """
        if not os.path.exists(config_file):
            print(f"Warning: Config file {config_file} not found, using default settings")
            return {}
        
        try:
            with open(config_file, 'r') as f:
                config = json.load(f)
            print(f"Successfully loaded config for {len(config)} camera(s) from {config_file}")
            return config
        except Exception as e:
            print(f"Error loading config file {config_file}: {e}")
            return {}
    
    def save_config(self, config_file: str) -> None:
        """
        将当前相机配置保存到文件
        
        Args:
            config_file: 配置文件路径
        """
        try:
            # 创建目录（如果不存在）
            os.makedirs(os.path.dirname(config_file) if os.path.dirname(config_file) else '.', exist_ok=True)
            
            with open(config_file, 'w') as f:
                json.dump(self.camera_configs, f, indent=4)
            print(f"Successfully saved config for {len(self.camera_configs)} camera(s) to {config_file}")
        except Exception as e:
            print(f"Error saving config file {config_file}: {e}")

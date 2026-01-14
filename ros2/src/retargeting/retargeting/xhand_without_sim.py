"""
XHandM1Controller - 信手 X-Hand M1 灵巧手控制器
从Manus手套数据映射到X-Hand M1硬件控制
"""

import os
import time
import numpy as np
import pickle
import math
from typing import List
from scipy.spatial.transform import Rotation as R
import ctypes
from ctypes import c_uint, c_ubyte, c_char, POINTER, Structure, byref

# ROS2相关导入（可选，用于ROS2节点）
try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseArray
    from std_srvs.srv import Trigger
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    # 定义占位符类，用于非ROS2环境
    class Node:
        pass
    class JointState:
        pass
    class PoseArray:
        pass
    class Trigger:
        pass

# CAN通信库
try:
    import can
    CAN_AVAILABLE = True
except ImportError:
    CAN_AVAILABLE = False
    print("警告: python-can 未安装，CAN功能不可用")

BASE_PATH = os.path.expanduser("/home/woo/manus_1215_md/ros2/src/")

# GCAN-USB-Ⅱ 接口类（仅Linux）
class GCANInterface:
    """GCAN-USB-Ⅱ CAN通信接口（Linux使用libECanVci.so.1）"""
    
    # GCAN 设备类型常量
    USBCAN2 = 16  # USB-CAN-2适配器类型
    USBCAN2_STD = 4  # 标准定义值
    STATUS_OK = 1
    STATUS_ERR = 0
    
    def __init__(self, is_left=True, device_index=0, can_index=0, so_path=None):
        """
        Args:
            is_left: 是否为左手机器手
            device_index: 设备索引（通常为0）
            can_index: CAN通道索引（0或1）
            so_path: libECanVci.so.1的完整路径（可选，默认从linux64目录查找）
        """
        self.is_left = is_left
        self.device_index = device_index
        self.can_index = can_index
        self.so_path = so_path
        self.baudrate = 1000000  # 1Mbps
        self.connected = False
        self.dll = None  # 使用self.dll存储库句柄
        
        # CAN ID映射
        if self.is_left:
            self.control_ids = {
                'thumb_aa': 0x201,
                'index_fe': 0x202,
                'middle_fe': 0x203,
                'ring_fe': 0x204,
                'pinky_fe': 0x205,
                'thumb_fe': 0x206
            }
        else:
            self.control_ids = {
                'thumb_aa': 0x211,
                'index_fe': 0x212,
                'middle_fe': 0x213,
                'ring_fe': 0x214,
                'pinky_fe': 0x215,
                'thumb_fe': 0x216
            }
        
        self.connect()
    
    def connect(self):
        """连接到GCAN设备（Linux）"""
        try:
            # 加载库文件
            if not self._load_linux_library():
                return False
            
            # 定义结构体（Windows和Linux共用）
            class CAN_OBJ(Structure):
                _fields_ = [
                    ("ID", c_uint),
                    ("TimeStamp", c_uint),
                    ("TimeFlag", c_ubyte),
                    ("SendType", c_ubyte),
                    ("RemoteFlag", c_ubyte),
                    ("ExternFlag", c_ubyte),
                    ("DataLen", c_ubyte),
                    ("Data", c_ubyte * 8),
                    ("Reserved", c_ubyte * 3),
                ]
            
            self.CAN_OBJ = CAN_OBJ
            
            class INIT_CONFIG(Structure):
                _fields_ = [
                    ("AccCode", c_uint),
                    ("AccMask", c_uint),
                    ("Reserved", c_uint),
                    ("Filter", c_ubyte),
                    ("Timing0", c_ubyte),
                    ("Timing1", c_ubyte),
                    ("Mode", c_ubyte),
                ]
            
            self.INIT_CONFIG = INIT_CONFIG
            
            # 设置函数参数类型（根据ECanVci.h，函数名是OpenDevice等，不是VCI_OpenDevice）
            self.dll.OpenDevice.argtypes = [c_uint, c_uint, c_uint]
            self.dll.OpenDevice.restype = c_uint
            
            self.dll.InitCAN.argtypes = [c_uint, c_uint, c_uint, POINTER(INIT_CONFIG)]
            self.dll.InitCAN.restype = c_uint
            
            self.dll.StartCAN.argtypes = [c_uint, c_uint, c_uint]
            self.dll.StartCAN.restype = c_uint
            
            self.dll.Transmit.argtypes = [c_uint, c_uint, c_uint, POINTER(CAN_OBJ), c_uint]
            self.dll.Transmit.restype = c_uint
            
            self.dll.CloseDevice.argtypes = [c_uint, c_uint]
            self.dll.CloseDevice.restype = c_uint
            
            # 打开设备
            # 根据测试程序，设备类型16可以正常工作
            result = self.dll.OpenDevice(self.USBCAN2, self.device_index, 0)
            if result != self.STATUS_OK:
                # 如果16失败，尝试其他可能的设备类型值
                print(f"使用设备类型{self.USBCAN2}打开失败，错误代码: {result}")
                print("尝试其他设备类型...")
                for dev_type in [self.USBCAN2_STD, 3]:  # 尝试标准值4和其他值
                    result = self.dll.OpenDevice(dev_type, self.device_index, 0)
                    if result == self.STATUS_OK:
                        print(f"✓ 使用设备类型{dev_type}成功打开设备")
                        self.USBCAN2 = dev_type  # 更新设备类型
                        break
                
                if result != self.STATUS_OK:
                    print(f"错误: 无法打开GCAN设备，错误代码: {result}")
                    print("请检查:")
                    print("1. USB设备是否已连接 (lsusb | grep 0c66)")
                    print("2. 设备权限是否正确")
                    print("3. 是否已配置udev规则 (参考setup_gcan_linux.sh)")
                    self.connected = False
                    return False
            else:
                print(f"✓ 使用设备类型{self.USBCAN2}成功打开设备")
            
            # 初始化CAN（1Mbps）
            # 根据Python示例，1Mbps对应 Timing0=0x00, Timing1=0x14
            init_config = self.INIT_CONFIG()
            init_config.AccCode = 0x00000000
            init_config.AccMask = 0xFFFFFFFF
            init_config.Filter = 0  # 0=不滤波，1=单滤波，2=双滤波
            init_config.Timing0 = 0x00  # 1Mbps
            init_config.Timing1 = 0x14  # 1Mbps
            init_config.Mode = 0  # 正常模式
            
            result = self.dll.InitCAN(self.USBCAN2, self.device_index, self.can_index, byref(init_config))
            if result != self.STATUS_OK:
                print(f"错误: 无法初始化CAN，错误代码: {result}")
                self.dll.CloseDevice(self.USBCAN2, self.device_index)
                self.connected = False
                return False
            
            # 启动CAN
            result = self.dll.StartCAN(self.USBCAN2, self.device_index, self.can_index)
            if result != self.STATUS_OK:
                print(f"错误: 无法启动CAN，错误代码: {result}")
                self.dll.CloseDevice(self.USBCAN2, self.device_index)
                self.connected = False
                return False
            
            self.connected = True
            print(f"✓ 成功连接到GCAN-USB-Ⅱ设备 (Linux)!")
            print(f"  设备索引: {self.device_index}, CAN通道: {self.can_index}")
            return True
            
        except Exception as e:
            print(f"✗ 连接GCAN设备失败: {e}")
            import traceback
            traceback.print_exc()
            self.connected = False
            return False
    
    def _load_linux_library(self):
        """加载Linux下的libECanVci.so.1"""
        script_dir = os.path.dirname(os.path.abspath(__file__))
        # 项目根目录：从ros2/src/retargeting/retargeting 向上4级
        base_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(script_dir))))
        linux64_dir = os.path.join(base_dir, 'linux64')
        
        # 优先使用用户指定的路径
        if self.so_path and os.path.exists(self.so_path):
            so_path = self.so_path
            so_dir = os.path.dirname(os.path.abspath(so_path))
        else:
            # 默认从项目根目录下的linux64查找
            so_path = os.path.join(linux64_dir, 'libECanVci.so.1')
            so_dir = linux64_dir
        
        # 预加载libusb（如果存在）
        libusb_path = os.path.join(so_dir, 'libusb.so')
        if not os.path.exists(libusb_path):
            libusb_path = os.path.join(so_dir, 'libusb-1.0.so')
        
        if os.path.exists(libusb_path):
            try:
                ctypes.CDLL(libusb_path, mode=ctypes.RTLD_GLOBAL)
                print(f"预加载libusb: {libusb_path}")
            except Exception as e:
                print(f"警告: 预加载libusb失败: {e}")
        
        # 加载主库
        if not os.path.exists(so_path):
            print(f"\n错误: 无法找到 libECanVci.so.1")
            print(f"请确保文件存在于: {so_path}")
            print("或使用 --gcan-so-path 参数指定完整路径")
            return False
        
        try:
            abs_path = os.path.abspath(so_path)
            # 设置LD_LIBRARY_PATH（如果so_dir不在其中）
            old_ld_path = os.environ.get('LD_LIBRARY_PATH', '')
            if so_dir not in old_ld_path:
                os.environ['LD_LIBRARY_PATH'] = f"{so_dir}:{old_ld_path}" if old_ld_path else so_dir
            
            self.dll = ctypes.CDLL(abs_path, mode=ctypes.RTLD_GLOBAL)
            print(f"✓ 成功加载库: {abs_path}")
            return True
        except Exception as e:
            print(f"✗ 加载库失败: {e}")
            return False
    
    def send_joint_command(self, joints_dict):
        """发送关节命令到X-Hand M1（算法保持不变）"""
        if not self.connected or self.dll is None:
            print("GCAN设备未连接")
            return False
        
        try:
            # 发送每个关节命令（算法部分保持不变）
            for joint_name, can_id in self.control_ids.items():
                angle = joints_dict.get(joint_name, 0)
                travel_setpoint = self._angle_to_travel_setpoint(angle)
                # 调试打印：发送的 CAN 命令
                print(f"[DEBUG][CAN][{joint_name}] angle_norm={angle:.3f}, travel={travel_setpoint}, can_id=0x{can_id:X}")
                # 创建CAN消息
                can_obj = self.CAN_OBJ()
                can_obj.ID = can_id
                can_obj.SendType = 0  # 正常发送
                can_obj.RemoteFlag = 0  # 数据帧
                can_obj.ExternFlag = 0  # 标准帧
                can_obj.DataLen = 4
                
                # 将Travel_Setpoint转换为4字节数据（大端序）- 算法保持不变
                can_obj.Data[0] = (travel_setpoint >> 8) & 0xFF  # MSB
                can_obj.Data[1] = travel_setpoint & 0xFF          # LSB
                can_obj.Data[2] = 0xFF  # 保留
                can_obj.Data[3] = 0xFF  # 保留
                
                # 发送（使用官方API函数名）
                result = self.dll.Transmit(
                    self.USBCAN2,
                    self.device_index,
                    self.can_index,
                    byref(can_obj),
                    1
                )
                
                if result != 1:
                    print(f"警告: 发送关节 {joint_name} 命令失败，错误代码: {result}")
            
            return True
            
        except Exception as e:
            print(f"发送关节命令错误: {e}")
            return False
    
    def _angle_to_travel_setpoint(self, angle_normalized):
        """将归一化角度转换为Travel_Setpoint值"""
        travel_setpoint = int(angle_normalized * 65535)
        return max(0, min(65535, travel_setpoint))
    
    def cleanup(self):
        """清理资源"""
        if self.dll and self.connected:
            try:
                self.dll.CloseDevice(self.USBCAN2, self.device_index)
            except:
                pass
            self.connected = False

# X-Hand M1 硬件通信函数
class XHandCANInterface:
    """信手 X-Hand M1 CAN通信接口"""
    
    def __init__(self, is_left=True, can_channel='can0', bustype=None):
        """
        Args:
            is_left: 是否为左手机器手
            can_channel: CAN 通道名
                - Linux + socketcan: 'can0', 'can1', ...
                - Windows + usb2can: 适配器文档中的通道名（例如 'can0' 或设备序号）
            bustype: python-can 的 bustype
                - Linux: 通常为 'socketcan'
                - Windows + usb2can 适配器: 通常为 'usb2can'
                - 也可以是 'vector'、'pcan' 等，取决于你的适配器
        """
        self.is_left = is_left
        self.can_channel = can_channel
        self.bustype = bustype  # 允许外部显式指定 bustype
        self.bus = None
        self.baudrate = 1000000  # 1Mbps
        self.connected = False
        
        # CAN ID映射
        if self.is_left:
            self.control_ids = {
                'thumb_aa': 0x201,  # 左手拇指屈曲伸展
                'index_fe': 0x202,  # 左手食指屈曲伸展
                'middle_fe': 0x203, # 左手中指屈曲伸展
                'ring_fe': 0x204,   # 左手无名指屈曲伸展
                'pinky_fe': 0x205,  # 左手小指屈曲伸展
                'thumb_fe': 0x206   # 左手拇指内外展
            }
            self.feedback_ids = {
                'state_1': 0x220,   # 左手状态反馈1
                'state_2': 0x221    # 左手状态反馈2
            }
        else:
            self.control_ids = {
                'thumb_aa': 0x211,  # 右手拇指屈曲伸展
                'index_fe': 0x212,  # 右手食指屈曲伸展
                'middle_fe': 0x213, # 右手中指屈曲伸展
                'ring_fe': 0x214,   # 右手无名指屈曲伸展
                'pinky_fe': 0x215,  # 右手小指屈曲伸展
                'thumb_fe': 0x216   # 右手拇指内外展
            }
            self.feedback_ids = {
                'state_1': 0x222,   # 右手状态反馈1
                'state_2': 0x223    # 右手状态反馈2
            }
        
        self.connect()
    
    def connect(self):
        """连接到CAN总线"""
        if not CAN_AVAILABLE:
            print("错误: python-can 未安装，无法连接CAN总线")
            print("请安装: pip install python-can")
            self.connected = False
            return False
        
        try:
            # Linux上默认使用socketcan
            if self.bustype is not None:
                bustype = self.bustype
            else:
                bustype = 'socketcan'
            
            print(f"尝试连接CAN总线...")
            print(f"  接口类型: {bustype}")
            print(f"  通道: {self.can_channel}")
            print(f"  波特率: {self.baudrate} bps")
            
            # 尝试连接
            # python-can v4.2.0+ 使用 'interface' 而不是 'bustype'
            try:
                self.bus = can.interface.Bus(
                    channel=self.can_channel,
                    interface=bustype,
                    bitrate=self.baudrate
                )
            except TypeError:
                # 如果interface参数不支持，尝试使用bustype（旧版本）
                self.bus = can.interface.Bus(
                    channel=self.can_channel,
                    bustype=bustype,
                    bitrate=self.baudrate
                )
            
            self.connected = True
            print(f"✓ 成功连接到CAN总线!")
            print(f"  Connected to X-Hand M1 on CAN channel {self.can_channel}")
            return True
        except ImportError as e:
            print(f"✗ 缺少必要的Python包: {e}")
            print("  请安装: pip install python-can")
            self.connected = False
            return False
        except Exception as e:
            print(f"✗ 连接CAN总线失败: {e}")
            print(f"  错误类型: {type(e).__name__}")
            self._print_can_troubleshooting()
            self.connected = False
            return False
    
    def _print_can_troubleshooting(self):
        """打印CAN连接故障排查信息"""
        print("\n故障排查建议:")
        print("=" * 60)
        print("Linux平台:")
        print("1. 确认CAN接口已配置:")
        print("   sudo ip link set can0 type can bitrate 1000000")
        print("   sudo ip link set up can0")
        print("2. 检查CAN接口状态:")
        print("   ip link show can0")
        print("3. 安装python-can:")
        print("   pip install python-can")
        print("=" * 60)
    
    def send_joint_command(self, joints_dict):
        """
        发送关节命令到X-Hand M1
        joints_dict: 包含6个关节值的字典
        """
        if not self.connected or self.bus is None:
            print("CAN bus not connected")
            return False
        
        try:
            # 按照X-Hand M1协议发送控制命令
            # 拇指屈曲伸展
            thumb_aa_value = self._angle_to_travel_setpoint(joints_dict.get('thumb_aa', 0))
            self._send_can_message(
                self.control_ids['thumb_aa'],
                thumb_aa_value
            )
            
            # 食指屈曲伸展
            index_fe_value = self._angle_to_travel_setpoint(joints_dict.get('index_fe', 0))
            self._send_can_message(
                self.control_ids['index_fe'],
                index_fe_value
            )
            
            # 中指屈曲伸展
            middle_fe_value = self._angle_to_travel_setpoint(joints_dict.get('middle_fe', 0))
            self._send_can_message(
                self.control_ids['middle_fe'],
                middle_fe_value
            )
            
            # 无名指屈曲伸展
            ring_fe_value = self._angle_to_travel_setpoint(joints_dict.get('ring_fe', 0))
            self._send_can_message(
                self.control_ids['ring_fe'],
                ring_fe_value
            )
            
            # 小指屈曲伸展
            pinky_fe_value = self._angle_to_travel_setpoint(joints_dict.get('pinky_fe', 0))
            self._send_can_message(
                self.control_ids['pinky_fe'],
                pinky_fe_value
            )
            
            # 拇指内外展
            thumb_fe_value = self._angle_to_travel_setpoint(joints_dict.get('thumb_fe', 0))
            self._send_can_message(
                self.control_ids['thumb_fe'],
                thumb_fe_value
            )
            
            return True
            
        except Exception as e:
            print(f"Error sending joint command: {e}")
            return False
    
    def _angle_to_travel_setpoint(self, angle_normalized):
        """
        将归一化的关节角度转换为X-Hand M1的Travel_Setpoint值
        angle_normalized: 0-1范围的归一化角度
        return: 16位的Travel_Setpoint值 (0-65535)
        """
        travel_setpoint = int(angle_normalized * 65535)
        return  min(65535, travel_setpoint)
    
    def _send_can_message(self, can_id, travel_setpoint):
        """发送CAN消息"""
        # X-Hand M1协议格式: 4字节数据
        # Byte0-1: Travel_Setpoint_MSB/LSB
        # Byte2-3: 保留(0xFF)
        data = [
            (travel_setpoint >> 8) & 0xFF,  # MSB
            travel_setpoint & 0xFF,          # LSB
            0xFF,  # 保留
            0xFF   # 保留
        ]
        
        msg = can.Message(
            arbitration_id=can_id,
            data=data,
            is_extended_id=False
        )
        
        try:
            self.bus.send(msg)
            time.sleep(0.001)  # 减少延迟
        except Exception as e:
            print(f"Error sending CAN message: {e}")
    
    def read_feedback(self):
        """读取状态反馈"""
        if not self.connected or self.bus is None:
            return None
        
        feedback_data = {}
        try:
            # 读取状态反馈消息
            for feedback_id in self.feedback_ids.values():
                msg = self.bus.recv(timeout=0.01)
                if msg and msg.arbitration_id == feedback_id:
                    if feedback_id == self.feedback_ids['state_1']:
                        # 解析状态反馈1
                        feedback_data.update(self._parse_feedback_1(msg.data))
                    elif feedback_id == self.feedback_ids['state_2']:
                        # 解析状态反馈2
                        feedback_data.update(self._parse_feedback_2(msg.data))
                        
        except Exception as e:
            print(f"Error reading feedback: {e}")
        
        return feedback_data
    
    def _parse_feedback_1(self, data):
        """解析状态反馈1数据"""
        if len(data) < 6:
            return {}
        
        return {
            'thumb_aa': (data[0] << 8 | data[1]) / 65535.0,
            'index_fe': (data[2] << 8 | data[3]) / 65535.0,
            'middle_fe': (data[4] << 8 | data[5]) / 65535.0
        }
    
    def _parse_feedback_2(self, data):
        """解析状态反馈2数据"""
        if len(data) < 7:
            return {}
        
        return {
            'ring_fe': (data[0] << 8 | data[1]) / 65535.0,
            'pinky_fe': (data[2] << 8 | data[3]) / 65535.0,
            'thumb_fe': (data[4] << 8 | data[5]) / 65535.0,
            'cycle_counter': data[6]
        }
    
    def cleanup(self):
        """清理资源"""
        if self.bus:
            self.bus.shutdown()
            self.connected = False


def load_pickle(path):
    with open(path, 'rb') as f:
        return pickle.load(f)


class ManusDataProcessor:
    """
    处理Manus手套数据的类
    Manus数据包含25个关节，每个关节7个数据（位置、四元数）
    关节索引：0为手掌，1~4为拇指，5~9为食指，10~14为中指，15~19为无名指，20~24为小指
    """
    
    def __init__(self, is_left=True, reverse_direction=False):
        """
        Args:
            is_left: 是否为左手机器手
            reverse_direction: 是否反转动作方向
                - False: 直接使用 enhanced_bend（默认，正确的动作方向）
                - True: 使用 1.0 - enhanced_bend（反转方向，用于旧版本兼容）
        """
        self.is_left = is_left
        self.reverse_direction = reverse_direction
        
        # 定义手指关节链的父子关系
        self.finger_chains = {
            'thumb': [0, 1, 2, 3],    # 拇指：手掌->拇指1->拇指2->拇指3
            'index': [0, 4, 5],      # 食指：手掌->食指1->食指2
            'middle': [0, 6, 7], # 中指
            'ring': [0, 8, 9],   # 无名指
            'pinky': [0, 10, 11]   # 小指
        }
        
        # 基座校准相关变量
        self.base_calibration_matrix = None
        self.is_calibrated = False
        self.calibration_pose = None
    
    def calibrate_base(self, manus_data):
        """
        基座校准：计算Manus基座到X-Hand M1基座的变换
        """
        if len(manus_data) < 1:
            print("警告: 校准数据为空")
            return False
        
        # 获取手掌关节数据
        palm_data = manus_data[0]
        palm_pos = np.array([palm_data[0], palm_data[1], palm_data[2]])
        palm_quat = np.array([palm_data[3], palm_data[4], palm_data[5], palm_data[6]])
        
        # 定义X-Hand M1的标准手掌位置和朝向
        if self.is_left:
            xhand_palm_pos = np.array([-0.02, 0.15, -0.2])
            xhand_palm_quat = np.array([0.707, 0, 0, 0.707])
        else:
            xhand_palm_pos = np.array([0.02, 0.15, -0.2])
            xhand_palm_quat = np.array([0.707, 0, 0, 0.707])
        
        # 计算相对变换
        self.base_calibration_matrix = self._calculate_transform_matrix(
            palm_pos, palm_quat, xhand_palm_pos, xhand_palm_quat
        )
        
        self.calibration_pose = manus_data.copy()
        self.is_calibrated = True
        
        print("X-Hand M1基座校准完成")
        return True
    
    def _calculate_transform_matrix(self, source_pos, source_quat, target_pos, target_quat):
        """计算变换矩阵"""
        source_rot = R.from_quat([source_quat[1], source_quat[2], source_quat[3], source_quat[0]])
        target_rot = R.from_quat([target_quat[1], target_quat[2], target_quat[3], target_quat[0]])
        
        rel_rot = target_rot * source_rot.inv()
        rel_pos = target_pos - source_pos
        
        transform = np.eye(4)
        transform[:3, :3] = rel_rot.as_matrix()
        transform[:3, 3] = rel_pos
        
        return transform
    
    def apply_base_calibration(self, manus_data):
        """应用基座校准"""
        if not self.is_calibrated or self.base_calibration_matrix is None:
            return manus_data
        
        calibrated_data = []
        
        for joint_data in manus_data:
            pos = np.array([joint_data[0], joint_data[1], joint_data[2]])
            quat = np.array([joint_data[3], joint_data[4], joint_data[5], joint_data[6]])
            
            calibrated_pos, calibrated_quat = self._apply_transform(pos, quat, self.base_calibration_matrix)
            
            calibrated_joint = list(calibrated_pos) + list(calibrated_quat)
            calibrated_data.append(calibrated_joint)
        
        return calibrated_data
    
    def _apply_transform(self, pos, quat, transform_matrix):
        """应用变换"""
        pos_homo = np.array([pos[0], pos[1], pos[2], 1.0])
        transformed_pos_homo = np.dot(transform_matrix, pos_homo)
        transformed_pos = transformed_pos_homo[:3]
        
        source_rot = R.from_quat([quat[1], quat[2], quat[3], quat[0]])
        transform_rot = R.from_matrix(transform_matrix[:3, :3])
        transformed_rot = transform_rot * source_rot
        transformed_quat = transformed_rot.as_quat()
        
        calibrated_quat = [transformed_quat[3], transformed_quat[0], transformed_quat[1], transformed_quat[2]]
        return transformed_pos, calibrated_quat
    
    def process_manus_data(self, manus_data):
        """处理Manus数据"""
        if self.is_calibrated:
            manus_data = self.apply_base_calibration(manus_data)
        
        finger_data = {}
        
        for finger_name, joint_chain in self.finger_chains.items():
            finger_data[finger_name] = self._process_finger_chain(manus_data, joint_chain, finger_name)
        
        return finger_data
    
    def _process_finger_chain(self, manus_data, joint_chain, finger_name):
        """处理单个手指关节链"""
        chain_data = {
            'global_positions': [],
            'global_rotations': [],
            'relative_positions': [],
            'relative_rotations': [],
            'joint_angles': [],
            'abduction_angles': []
        }
        
        for i, joint_idx in enumerate(joint_chain):
            if joint_idx >= len(manus_data):
                continue
                
            joint_data = manus_data[joint_idx]
            
            if self.is_left:
                pos = [joint_data[0], joint_data[1], joint_data[2]]
                quat = [joint_data[3], joint_data[4], joint_data[5], joint_data[6]]
            else:
                pos = [joint_data[0], -joint_data[1], joint_data[2]]
                quat = [joint_data[3], -joint_data[4], joint_data[5], joint_data[6]]
            
            chain_data['global_positions'].append(pos)
            chain_data['global_rotations'].append(quat)
            
            if i > 0:
                parent_idx = joint_chain[i-1]
                parent_data = manus_data[parent_idx]
                
                if self.is_left:
                    parent_pos = [parent_data[0], parent_data[1], parent_data[2]]
                else:
                    parent_pos = [parent_data[0], -parent_data[1], parent_data[2]]
                
                rel_pos = [
                    pos[0] - parent_pos[0],
                    pos[1] - parent_pos[1],
                    pos[2] - parent_pos[2]
                ]
                chain_data['relative_positions'].append(rel_pos)
                
                parent_quat = [parent_data[3], parent_data[4], parent_data[5], parent_data[6]]
                if not self.is_left:
                    parent_quat = [parent_quat[0], -parent_quat[1], parent_quat[2], parent_quat[3]]
                
                rel_rot = self._quaternion_difference(parent_quat, quat)
                chain_data['relative_rotations'].append(rel_rot)
                
                joint_angle = self._calculate_joint_angle(rel_rot, finger_name, i)
                chain_data['joint_angles'].append(joint_angle)
                
                if finger_name == 'thumb' and i == 1:
                    abduction_angle = self._calculate_abduction_angle(rel_rot)
                    chain_data['abduction_angles'].append(abduction_angle)
                else:
                    chain_data['abduction_angles'].append(0.0)
        
        return chain_data
    
    def _quaternion_difference(self, q1, q2):
        """计算四元数差"""
        r1 = R.from_quat([q1[1], q1[2], q1[3], q1[0]])
        r2 = R.from_quat([q2[1], q2[2], q2[3], q2[0]])
        
        rel_rot = r2 * r1.inv()
        rel_quat = rel_rot.as_quat()
        return [rel_quat[3], rel_quat[0], rel_quat[1], rel_quat[2]]
    
    def _calculate_joint_angle(self, rel_quat, finger_name, joint_index):
        """计算关节弯曲角度"""
        rot = R.from_quat([rel_quat[1], rel_quat[2], rel_quat[3], rel_quat[0]])
        euler_angles = rot.as_euler('xyz', degrees=False)
        
        if finger_name == 'thumb':
            if joint_index == 1:
                angle = abs(euler_angles[1])
            else:
                angle = abs(euler_angles[0])
        else:
            angle = abs(euler_angles[0])
        
        max_angle = math.pi / 3
        normalized_angle = min(angle / max_angle, 1.0)
        
        return normalized_angle
    
    def _calculate_abduction_angle(self, rel_quat):
        """计算拇指外展角度"""
        rot = R.from_quat([rel_quat[1], rel_quat[2], rel_quat[3], rel_quat[0]])
        euler_angles = rot.as_euler('xyz', degrees=False)
        abduction_angle = abs(euler_angles[1])
        
        max_abduction = math.pi / 3
        normalized_abduction = min(abduction_angle / max_abduction, 1.0)
        
        return angle
    
    def extract_xhand_joints(self, finger_data):
        """
        从手指数据中提取X-Hand M1的6个关节角度
        X-Hand M1关节顺序:
        0: 小指屈曲伸展
        1: 无名指屈曲伸展
        2: 中指屈曲伸展
        3: 食指屈曲伸展
        4: 拇指屈曲伸展
        5: 拇指内外展
        """
        xhand_joints = np.zeros(6)
        
        # 拇指：屈曲伸展和内外展
        if 'thumb' in finger_data:
            thumb_data = finger_data['thumb']
            
            # 检测拇指翻转
            flip_angle = self._detect_thumb_flip(thumb_data)
            
            if len(thumb_data['abduction_angles']) > 0:
                base_abduction = thumb_data['abduction_angles'][0]
                # delete 0.3
                enhanced_abduction = base_abduction + flip_angle * 0.3
                xhand_joints[5] = enhanced_abduction
                
            if len(thumb_data['joint_angles']) > 1:
                bend_angles = thumb_data['joint_angles'][1:3]
                avg_bend = np.mean(bend_angles) if bend_angles else 0.0
                enhanced_bend = self._enhance_bend_sensitivity(avg_bend, 'thumb')
                 # 调试打印：大拇指弯曲
                print(f"[DEBUG][thumb] raw_bends={bend_angles}, avg={avg_bend:.3f}, enhanced={enhanced_bend:.3f}")  
                # 根据reverse_direction参数决定是否反转
                if self.reverse_direction:
                    xhand_joints[4] = 1.0 - enhanced_bend  # 反转（旧版本兼容）
                else:
                    xhand_joints[4] = enhanced_bend  # 不反转（默认，正确的动作方向）
        
        # 其他手指
        finger_mapping = {
            'index': 3,    # 食指 -> 关节3
            'middle': 2,   # 中指 -> 关节2
            'ring': 1,     # 无名指 -> 关节1
            'pinky': 0     # 小指 -> 关节0
        }
        
        for finger_name, joint_idx in finger_mapping.items():
            if finger_name in finger_data:
                finger_data_item = finger_data[finger_name]
                if finger_data_item['joint_angles']:
                    avg_bend = np.mean(finger_data_item['joint_angles'][1:3])
                    enhanced_bend = self._enhance_bend_sensitivity(avg_bend, finger_name)
                    # 调试打印：其它手指
                    print(f"[DEBUG][{finger_name}] raw_joints={finger_data_item['joint_angles'][1:3]}, "
                          f"avg={avg_bend:.3f}, enhanced={enhanced_bend:.3f}")
                    # 根据reverse_direction参数决定是否反转
                    if self.reverse_direction:
                        xhand_joints[joint_idx] = 1.0 - enhanced_bend  # 反转（旧版本兼容）
                    else:
                        xhand_joints[joint_idx] = enhanced_bend  # 不反转（默认，正确的动作方向）
        
        
        return xhand_joints.tolist()
    
    def _detect_thumb_flip(self, thumb_data):
        """检测拇指翻转运动"""
        if not thumb_data['global_rotations']:
            return 0.0
            
        try:
            if len(thumb_data['global_rotations']) > 1:
                thumb_base_quat = thumb_data['global_rotations'][1]
                rot = R.from_quat([
                    thumb_base_quat[1], thumb_base_quat[2],
                    thumb_base_quat[3], thumb_base_quat[0]
                ])
                euler_angles = rot.as_euler('xyz', degrees=False)
                flip_angle = abs(euler_angles[1])
                max_flip = math.pi / 3
                normalized_flip = flip_angle
                return normalized_flip
        except Exception as e:
            print(f"拇指翻转检测错误: {e}")
            
        return 0.0
    
    def _enhance_bend_sensitivity(self, bend_angle, finger_name):
        """增强弯曲度敏感性"""
        if finger_name == 'thumb':
            return bend_angle ** 1.0
        else:
            return bend_angle ** 1.0


class XHandController:
    """
    X-Hand M1控制器，从Manus手套数据映射到硬件控制
    """
    def __init__(self, process=False, is_left=False, can_channel='can0', bustype=None, use_gcan=False, gcan_device_index=0, gcan_can_index=0, gcan_so_path=None, reverse_direction=False):
        """
        Args:
            process: 是否运行在离线处理模式
            is_left: 是否为左手机器手
            can_channel: CAN 通道名（传递给 XHandCANInterface，当use_gcan=False时使用）
            bustype: python-can bustype（例如 'socketcan'，当use_gcan=False时使用）
            use_gcan: 是否使用GCAN-USB-Ⅱ接口（True=使用GCAN，False=使用标准python-can）
            gcan_device_index: GCAN设备索引（通常为0）
            gcan_can_index: GCAN CAN通道索引（0或1）
            gcan_so_path: libECanVci.so.1的完整路径（可选，默认从linux64目录查找）
            reverse_direction: 是否反转动作方向（False=默认正确方向）
        """
        self.process = process
        self.is_left = is_left
        
        # 初始化Manus数据处理器（传递reverse_direction参数）
        self.manus_processor = ManusDataProcessor(is_left=is_left, reverse_direction=reverse_direction)
        
        # 初始化硬件接口
        try:
            if use_gcan:
                # 使用GCAN-USB-Ⅱ接口（Linux）
                self.can_interface = GCANInterface(
                    is_left=is_left,
                    device_index=gcan_device_index,
                    can_index=gcan_can_index,
                    so_path=gcan_so_path
                )
            else:
                # 使用标准python-can接口
                self.can_interface = XHandCANInterface(
                    is_left=is_left,
                    can_channel=can_channel,
                    bustype=bustype
                )
            
            self.hardware_connected = self.can_interface.connected
            print(f"X-Hand M1 Controller initialized - Is left: {self.is_left}, Hardware connected: {self.hardware_connected}")
        except Exception as e:
            print(f"CAN hardware connection failed: {e}")
            self.hardware_connected = False
            print("Running in simulation mode only")
    
    def calibrate_base_frame(self, calibration_data=None):
        """基座校准"""
        if calibration_data is None:
            calibration_data = self._create_default_calibration_data()
        
        success = self.manus_processor.calibrate_base(calibration_data)
        
        if success:
            print("X-Hand M1基座校准成功")
        else:
            print("X-Hand M1基座校准失败")
        
        return success
    
    def _create_default_calibration_data(self):
        """创建默认校准数据"""
        calibration_data = []
        
        if self.is_left:
            palm_pos = [0, 0, 0]
        else:
            palm_pos = [0, 0, 0]
        palm_quat = [1, 0, 0, 0]
        calibration_data.append(palm_pos + palm_quat)
        
        for i in range(1, 25):
            finger_type = (i-1) // 4
            joint_in_finger = (i-1) % 4
            
            pos = [0.1 + joint_in_finger * 0.02, 0, 0.1 + finger_type * 0.05]
            quat = [1, 0, 0, 0]
            calibration_data.append(pos + quat)
        
        return calibration_data
    
    def process_glove_data(self, pose):
        """处理手套数据并发送到硬件"""
        manus_joints_data = self._extract_manus_joints(pose)
        
        finger_data = self.manus_processor.process_manus_data(manus_joints_data)
        
        xhand_joints = self.manus_processor.extract_xhand_joints(finger_data)
        
        print(f"Processed X-Hand M1 joints: {xhand_joints}")
        
        # 发送到硬件
        if self.hardware_connected:
            success = self.send_to_hardware(xhand_joints)
            if not success:
                print("Failed to send command to hardware")
        
        return xhand_joints
    
    def send_to_hardware(self, joints):
        """发送关节命令到X-Hand M1硬件"""
        if not self.hardware_connected:
            return False
        
        try:
            # 将关节数组转换为字典
            joints_dict = {
                'pinky_fe':  joints[0],   # 小指屈曲伸展
                'ring_fe':   joints[1],   # 无名指屈曲伸展
                'middle_fe': joints[2],   # 中指屈曲伸展
                'index_fe':  joints[3],   # 食指屈曲伸展
                'thumb_fe':  joints[4],   # 拇指屈曲伸展
                'thumb_aa':  joints[5],   # 拇指内外展
            }
            
            success = self.can_interface.send_joint_command(joints_dict)
            return success
            
        except Exception as e:
            print(f"Hardware communication error: {e}")
            self.hardware_connected = False
            return False
    
    def _extract_manus_joints(self, pose):
        """提取Manus关节数据"""
        manus_joints = []
        
        if self.process:
            if pose.ndim == 3 and pose.shape[1] == 25 and pose.shape[2] == 7:
                manus_joints = pose[0] if pose.shape[0] > 0 else pose
            else:
                print(f"Warning: Unexpected pose shape {pose.shape}")
                manus_joints = self._create_default_manus_data()
        else:
            try:
                if hasattr(pose, 'poses') and len(pose.poses) >= 25:
                    for i in range(25):
                        p_msg = pose.poses[i]
                        joint_data = [
                            p_msg.position.x, p_msg.position.y, p_msg.position.z,
                            p_msg.orientation.w, p_msg.orientation.x,
                            p_msg.orientation.y, p_msg.orientation.z
                        ]
                        manus_joints.append(joint_data)
                else:
                    print(f"Warning: Expected 25 poses, got {len(pose.poses) if hasattr(pose, 'poses') else 'unknown'}")
                    manus_joints = self._create_default_manus_data()
            except Exception as e:
                print(f"Error extracting manus joints: {e}")
                manus_joints = self._create_default_manus_data()
        
        return manus_joints
    
    def _create_default_manus_data(self):
        """创建默认Manus数据"""
        default_data = []
        for i in range(25):
            if i == 0:
                pos = [0, 0, 0]
            else:
                finger_type = (i-1) // 4
                joint_in_finger = (i-1) % 4
                pos = [0.1 + joint_in_finger * 0.02, 0, 0.1 + finger_type * 0.05]
            
            quat = [1, 0, 0, 0]
            joint_data = pos + quat
            default_data.append(joint_data)
        
        return default_data
    
    def read_hardware_feedback(self):
        """读取硬件反馈数据"""
        if not self.hardware_connected:
            return None
        
        # GCANInterface可能没有read_feedback方法，需要检查
        if hasattr(self.can_interface, 'read_feedback'):
            return self.can_interface.read_feedback()
        else:
            # 如果没有反馈功能，返回None
            return None
    
    def disconnect(self):
        """断开连接"""
        if self.hardware_connected:
            self.can_interface.cleanup()


class XHandROSController(Node if ROS2_AVAILABLE else object):
    """
    ROS2节点封装，用于实时控制X-Hand M1
    """
    def __init__(self, is_left=True, use_gcan=False, gcan_device_index=0, gcan_can_index=0, gcan_so_path=None, reverse_direction=False):
        super().__init__('xhand_m1_controller')
        self.is_left = is_left
        
        # 创建控制器实例（支持GCAN和方向反转）
        self.controller = XHandController(
            process=False, 
            is_left=is_left,
            use_gcan=use_gcan,
            gcan_device_index=gcan_device_index,
            gcan_can_index=gcan_can_index,
            gcan_so_path=gcan_so_path,
            reverse_direction=reverse_direction
        )
        
        self.get_logger().info(f"X-Hand M1 ROS Controller initialized - Is left: {self.is_left}")
        
        # ROS话题设置
        if self.is_left:
            self.sub_skeleton = self.create_subscription(
                PoseArray, '/glove/l_full', self.glove_data_callback, 10
            )
            self.pub_hand_state = self.create_publisher(
                JointState, '/xhand_m1/state_left', 10
            )
        else:
            self.sub_skeleton = self.create_subscription(
                PoseArray, '/glove/r_full', self.glove_data_callback, 10
            )
            self.pub_hand_state = self.create_publisher(
                JointState, '/xhand_m1/state_right', 10
            )
        
        # 状态发布定时器
        self.state_pub_freq = 10  # Hz
        self.state_timer = self.create_timer(
            1.0 / self.state_pub_freq, self.publish_hand_state
        )
        
        # 校准服务
        self.calibration_service = self.create_service(
            Trigger, '/xhand_m1/calibrate_base', self.handle_calibration_request
        )
        
        # 存储当前关节状态
        self.current_joints = [0.0] * 6
    
    def handle_calibration_request(self, request, response):
        """处理校准请求"""
        try:
            self.get_logger().info("收到X-Hand M1基座校准请求")
            
            # 这里需要等待一个校准姿势的数据
            # 在实际使用中，可以要求用户做一个特定的手势来校准
            response.success = True
            response.message = "请做一个手部伸直姿势进行校准，然后再次调用此服务"
            self.get_logger().info("等待校准姿势...")
            
            # 在实际实现中，这里应该等待特定的校准姿势数据
            # 为了简化，我们假设校准成功
            success = self.controller.calibrate_base_frame()
            
            if success:
                response.success = True
                response.message = "X-Hand M1基座校准成功"
                self.get_logger().info("X-Hand M1基座校准成功")
            else:
                response.success = False
                response.message = "X-Hand M1基座校准失败"
                self.get_logger().error("X-Hand M1基座校准失败")
                
        except Exception as e:
            response.success = False
            response.message = f"X-Hand M1基座校准错误: {str(e)}"
            self.get_logger().error(f"X-Hand M1基座校准错误: {e}")
        
        return response
    
    def publish_hand_state(self):
        """发布手部状态"""
        try:
            # 读取硬件反馈数据
            feedback = self.controller.read_hardware_feedback()
            
            state_msg = JointState()
            state_msg.header.stamp = self.get_clock().now().to_msg()
            state_msg.header.frame_id = 'xhand_m1'
            
            if self.is_left:
                state_msg.name = [
                    "L_pinky_flexion",
                    "L_ring_flexion",
                    "L_middle_flexion",
                    "L_index_flexion",
                    "L_thumb_flexion",
                    "L_thumb_abduction"
                ]
            else:
                state_msg.name = [
                    "R_pinky_flexion",
                    "R_ring_flexion",
                    "R_middle_flexion",
                    "R_index_flexion",
                    "R_thumb_flexion",
                    "R_thumb_abduction"
                ]
            
            # 如果有硬件反馈，使用反馈数据
            if feedback:
                # 按照关节顺序填充位置
                joints = [
                    feedback.get('pinky_fe', 0.0),
                    feedback.get('ring_fe', 0.0),
                    feedback.get('middle_fe', 0.0),
                    feedback.get('index_fe', 0.0),
                    feedback.get('thumb_aa', 0.0),
                    feedback.get('thumb_fe', 0.0)
                ]
                state_msg.position = joints
                self.current_joints = joints
            else:
                # 使用当前命令的关节角度
                state_msg.position = self.current_joints
            
            self.pub_hand_state.publish(state_msg)
            
        except Exception as e:
            self.get_logger().error(f"发布X-Hand M1状态错误: {e}")
    
    def glove_data_callback(self, pose):
        """手套数据回调 - 实时处理并发送到硬件"""
        try:
            # 处理手套数据并发送到硬件（process_glove_data内部会调用send_to_hardware）
            xhand_joints = self.controller.process_glove_data(pose)
            
            # 更新当前关节状态
            self.current_joints = xhand_joints
            
            # 减少日志输出频率（每10条输出一次）
            if not hasattr(self, '_log_counter'):
                self._log_counter = 0
            self._log_counter += 1
            if self._log_counter % 10 == 0:
                self.get_logger().info(f"X-Hand M1关节角度: {xhand_joints}")
            
        except Exception as e:
            self.get_logger().error(f"处理手套数据错误: {e}")
    
    def destroy_node(self):
        """清理资源"""
        self.controller.disconnect()
        super().destroy_node()


def main(args=None):
    """主函数（ROS2节点）"""
    if not ROS2_AVAILABLE:
        print("错误: ROS2未安装，无法运行ROS2节点")
        print("请使用 xhand_from_file.py 从文件读取数据")
        return
    
    rclpy.init(args=args)
    
    # 解析参数
    import sys
    is_left = True  # 默认使用左手
    use_gcan = False
    gcan_device_index = 0
    gcan_can_index = 0
    gcan_so_path = None
    
    # 解析命令行参数
    if len(sys.argv) > 1:
        if '--right' in sys.argv or '-r' in sys.argv:
            is_left = False
        elif '--left' in sys.argv or '-l' in sys.argv:
            is_left = True
        
        if '--use-gcan' in sys.argv:
            use_gcan = True
            try:
                idx = sys.argv.index('--gcan-device-index')
                gcan_device_index = int(sys.argv[idx + 1])
            except (ValueError, IndexError):
                pass
            try:
                idx = sys.argv.index('--gcan-can-index')
                gcan_can_index = int(sys.argv[idx + 1])
            except (ValueError, IndexError):
                pass
            try:
                idx = sys.argv.index('--gcan-so-path')
                gcan_so_path = sys.argv[idx + 1]
            except (ValueError, IndexError):
                pass
    
    # 也可以通过ROS参数获取
    node = rclpy.create_node('temp_param_reader')
    use_gcan = node.declare_parameter('use_gcan', use_gcan).value
    gcan_device_index = node.declare_parameter('gcan_device_index', gcan_device_index).value
    gcan_can_index = node.declare_parameter('gcan_can_index', gcan_can_index).value
    is_left = node.declare_parameter('is_left', is_left).value
    node.destroy_node()
    
    controller = XHandROSController(
        is_left=is_left,
        use_gcan=use_gcan,
        gcan_device_index=gcan_device_index,
        gcan_can_index=gcan_can_index,
        gcan_so_path=gcan_so_path
    )
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        print("\nShutting down X-Hand M1 controller...")
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
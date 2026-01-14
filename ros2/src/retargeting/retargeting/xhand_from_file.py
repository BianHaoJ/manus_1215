"""
XHandM1Controller from File - 从文件读取数据控制X-Hand M1
适用于跨平台场景：Ubuntu保存数据，Windows读取并控制硬件
不需要ROS2环境，可以直接在Windows上运行
"""

import os
import time
import pickle
import argparse
import sys

# 添加当前目录到路径，确保可以导入模块
script_dir = os.path.dirname(os.path.abspath(__file__))
if script_dir not in sys.path:
    sys.path.insert(0, script_dir)

# 尝试导入X-Hand控制器类
try:
    # 首先尝试相对导入（作为包的一部分）
    from .xhand_without_sim import XHandController, ManusDataProcessor, XHandCANInterface, GCANInterface
except (ImportError, ValueError):
    try:
        # 如果相对导入失败，尝试直接导入（同一目录）
        from xhand_without_sim import XHandController, ManusDataProcessor, XHandCANInterface, GCANInterface
    except ImportError:
        # 如果都失败，尝试添加父目录到路径
        parent_dir = os.path.dirname(script_dir)
        if parent_dir not in sys.path:
            sys.path.insert(0, parent_dir)
        try:
            from retargeting.xhand_without_sim import XHandController, ManusDataProcessor, XHandCANInterface, GCANInterface
        except ImportError:
            raise ImportError(f"无法导入 xhand_without_sim 模块。\n"
                            f"当前脚本目录: {script_dir}\n"
                            f"请确保 xhand_without_sim.py 在同一目录下")

class PoseArrayMock:
    """模拟PoseArray消息的类，用于兼容XHandController"""
    def __init__(self, poses_data):
        self.poses = []
        for pose_data in poses_data:
            pose = PoseMock()
            pose.position.x = pose_data['position'][0]
            pose.position.y = pose_data['position'][1]
            pose.position.z = pose_data['position'][2]
            pose.orientation.w = pose_data['orientation'][0]
            pose.orientation.x = pose_data['orientation'][1]
            pose.orientation.y = pose_data['orientation'][2]
            pose.orientation.z = pose_data['orientation'][3]
            self.poses.append(pose)

class PoseMock:
    """模拟Pose消息"""
    class Position:
        def __init__(self):
            self.x = 0.0
            self.y = 0.0
            self.z = 0.0
    
    class Orientation:
        def __init__(self):
            self.w = 1.0
            self.x = 0.0
            self.y = 0.0
            self.z = 0.0
    
    def __init__(self):
        self.position = self.Position()
        self.orientation = self.Orientation()


class XHandFileController:
    """
    从文件读取数据并控制X-Hand M1
    不需要ROS2环境，可以直接在Windows上运行
    """
    def __init__(self, is_left=True, can_channel='can0', can_bustype=None, use_gcan=False, gcan_device_index=0, gcan_can_index=0, gcan_so_path=None, reverse_direction=False):
        """
        Args:
            is_left: 是否为左手机器手
            can_channel: CAN 通道名（标准接口使用）
            can_bustype: python-can bustype（标准接口使用）
            use_gcan: 是否使用GCAN-USB-Ⅱ接口
            gcan_device_index: GCAN设备索引
            gcan_can_index: GCAN CAN通道索引
            gcan_so_path: libECanVci.so.1的完整路径（可选，默认从linux64目录查找）
            reverse_direction: 是否反转动作方向（False=默认正确方向，True=反转用于旧版本兼容）
        """
        self.is_left = is_left
        self.reverse_direction = reverse_direction
        
        # 创建控制器，传递reverse_direction参数
        self.controller = XHandController(
            process=False,
            is_left=is_left,
            can_channel=can_channel,
            bustype=can_bustype,
            use_gcan=use_gcan,
            gcan_device_index=gcan_device_index,
            gcan_can_index=gcan_can_index,
            gcan_so_path=gcan_so_path,
            reverse_direction=reverse_direction
        )
        if use_gcan:
            print(f"X-Hand M1 File Controller initialized - Is left: {self.is_left}, "
                  f"GCAN device: {gcan_device_index}, CAN channel: {gcan_can_index}, "
                  f"Reverse direction: {reverse_direction}")
        else:
            print(f"X-Hand M1 File Controller initialized - Is left: {self.is_left}, "
                  f"channel: {can_channel}, bustype: {can_bustype}, "
                  f"Reverse direction: {reverse_direction}")
    
    
    def load_data_from_file(self, file_path):
        """从pickle文件加载数据"""
        try:
            with open(file_path, 'rb') as f:
                data = pickle.load(f)
            print(f"成功加载 {len(data)} 条数据从 {file_path}")
            return data
        except Exception as e:
            print(f"加载文件失败: {e}")
            return None
    
    def data_to_pose_array(self, data_item):
        """将数据项转换为PoseArray格式"""
        timestamp, poses_data = data_item
        pose_array = PoseArrayMock(poses_data)
        return pose_array
    
    def process_file_data(self, file_path, playback_speed=1.0, loop=False):
        """
        处理文件中的数据并控制硬件
        
        Args:
            file_path: pickle文件路径
            playback_speed: 播放速度倍数（1.0为原始速度）
            loop: 是否循环播放
        """
        data = self.load_data_from_file(file_path)
        if data is None or len(data) == 0:
            print("没有数据可处理")
            return
        
        print(f"开始处理 {len(data)} 条数据...")
        print("按 Ctrl+C 停止")
        
        try:
            while True:
                last_timestamp = None
                
                for i, data_item in enumerate(data):
                    timestamp, poses_data = data_item
                    
                    # 计算时间间隔
                    if last_timestamp is not None:
                        time_delta = (timestamp - last_timestamp) / playback_speed
                        if time_delta > 0:
                            time.sleep(time_delta)
                    else:
                        # 第一条数据，等待一小段时间
                        time.sleep(0.01)
                    
                    last_timestamp = timestamp
                    
                    # 转换为PoseArray格式
                    pose_array = self.data_to_pose_array(data_item)
                    
                    # 处理数据并发送到硬件
                    try:
                        xhand_joints = self.controller.process_glove_data(pose_array)
                        print(f"[{i+1}/{len(data)}] 关节角度: {xhand_joints}")
                    except Exception as e:
                        print(f"处理数据错误: {e}")
                        continue
                
                if not loop:
                    break
                
                print("\n数据播放完成，重新开始循环...")
                time.sleep(0.5)
                
        except KeyboardInterrupt:
            print("\n停止处理数据")
        finally:
            self.controller.disconnect()
            print("控制器已断开连接")


def main():
    """主函数"""
    parser = argparse.ArgumentParser(description="从文件读取数据控制X-Hand M1")
    parser.add_argument('--file', '-f', type=str, required=True,
                       help='数据文件路径 (pickle格式)')
    parser.add_argument('--left', '-l', action='store_true',
                       help='使用左手 (默认)')
    parser.add_argument('--right', '-r', action='store_true',
                       help='使用右手')
    parser.add_argument('--speed', '-s', type=float, default=1.0,
                       help='播放速度倍数 (默认: 1.0)')
    parser.add_argument('--loop', action='store_true',
                       help='循环播放')
    parser.add_argument('--can-channel', type=str, default='can0',
                       help='CAN通道名称 (标准接口使用，Linux: can0; Windows: 参考适配器文档)')
    parser.add_argument('--can-bustype', type=str, default=None,
                       help="python-can bustype（标准接口使用），如 'socketcan', 'usb2can', 'vector' 等")
    parser.add_argument('--use-gcan', action='store_true',
                       help='使用GCAN-USB-Ⅱ接口（而不是标准python-can）')
    parser.add_argument('--gcan-device-index', type=int, default=0,
                       help='GCAN设备索引 (默认: 0)')
    parser.add_argument('--gcan-can-index', type=int, default=0,
                       help='GCAN CAN通道索引 (0或1，默认: 0)')
    parser.add_argument('--gcan-so-path', type=str, default=None,
                       help='libECanVci.so.1的完整路径（可选，默认从linux64目录查找）')
    parser.add_argument('--reverse-direction', action='store_true',
                       help='反转动作方向（默认方向是正确的，此选项用于旧版本兼容）')
    
    args = parser.parse_args()
    
    # 确定左右手
    is_left = not args.right  # 默认左手，除非指定--right
    
    # 检查文件是否存在
    if not os.path.exists(args.file):
        print(f"错误: 文件不存在: {args.file}")
        return
    
    # 如果使用GCAN，不需要bustype
    if args.use_gcan:
        can_bustype = None
    else:
        # 如果用户未显式指定 bustype，则根据平台给一个合理的默认值
        can_bustype = args.can_bustype
        import platform
        if can_bustype is None:
            if platform.system() == 'Windows':
                can_bustype = 'usb2can'
            else:
                can_bustype = 'socketcan'
    
    # 创建控制器
    controller = XHandFileController(
        is_left=is_left,
        can_channel=args.can_channel,
        can_bustype=can_bustype,
        use_gcan=args.use_gcan,
        gcan_device_index=args.gcan_device_index,
        gcan_can_index=args.gcan_can_index,
        gcan_so_path=args.gcan_so_path,
        reverse_direction=args.reverse_direction
    )
    
    # 处理文件数据
    controller.process_file_data(
        args.file,
        playback_speed=args.speed,
        loop=args.loop
    )


if __name__ == '__main__':
    main()


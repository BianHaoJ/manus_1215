import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Point, Pose, Quaternion
from sensor_msgs.msg import JointState
from manus_ros2_msgs.msg import ManusGlove
import copy
import pickle
import os
from datetime import datetime

'''
修改后的GloveReader节点：
- 使用ROS2订阅方式接收Manus手套数据
- 保留原有的数据解析和发布功能
- 添加了防止冗余发布的优化逻辑
'''

DEBUG = False

class GloveReader(Node):
    def __init__(self):
        super().__init__('glove_reader')
        
        self.pub_skeleton_right_full = self.create_publisher(PoseArray, '/glove/r_full', 10)
        self.pub_skeleton_left_full = self.create_publisher(PoseArray, '/glove/l_full', 10)

        self.pub_skeleton_right_short = self.create_publisher(PoseArray, '/glove/r_short', 10)
        self.pub_skeleton_left_short = self.create_publisher(PoseArray, '/glove/l_short', 10)
        
        # 参数配置
        self.declare_parameter('glove_indexes', [0, 1])  # 添加手套索引参数
        self.glove_indexes = self.get_parameter('glove_indexes').value
        
        # 借鉴文档1的订阅方式
        self.sub_poses = []
        for glove_id in self.glove_indexes:
            topic_name = f"/manus_glove_{glove_id}"
            self.sub_poses.append(self.create_subscription(
                ManusGlove,
                topic_name,
                self.glove_callback,
                20,
            ))
            self.get_logger().info(f"Subscribed to {topic_name}")

        # 定时器用于发布数据（保留原有逻辑）
        self.freq = 60
        self.timer = self.create_timer(1/self.freq, self.timer_callback)
        
        # 数据存储
        self.l_short_msg = None
        self.r_short_msg = None
        self.l_full_msg = None
        self.r_full_msg = None

        # 防止冗余发布的变量
        self.last_l_full_msg = None
        self.last_r_full_msg = None
        self.last_l_short_msg = None
        self.last_r_short_msg = None
        
        self.same_count_l_full = 0
        self.same_count_r_full = 0
        self.same_count_l_short = 0
        self.same_count_r_short = 0
        
        self.same_count_threshold = 100
        
        # 数据保存功能
        self.declare_parameter('save_to_file', False)  # 是否保存到文件
        self.declare_parameter('save_dir', './glove_data')  # 保存目录
        self.save_to_file = self.get_parameter('save_to_file').value
        self.save_dir = self.get_parameter('save_dir').value
        
        if self.save_to_file:
            # 创建保存目录
            os.makedirs(self.save_dir, exist_ok=True)
            # 创建数据文件
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            self.left_file = os.path.join(self.save_dir, f'left_glove_{timestamp}.pkl')
            self.right_file = os.path.join(self.save_dir, f'right_glove_{timestamp}.pkl')
            self.left_data = []
            self.right_data = []
            self.get_logger().info(f"数据保存已启用: 左手 -> {self.left_file}, 右手 -> {self.right_file}")

    def glove_callback(self, msg: ManusGlove):
        """处理手套数据的回调函数"""
        self.get_logger().debug(f"Received data from glove {msg.glove_id}")
        # self.get_logger().info(f"Received data from glove {msg.glove_id}")
        # 解析全骨骼数据
        full_skeleton = self.parse_full_skeleton_from_msg(msg)
        short_skeleton = self.parse_short_skeleton_from_msg(msg)

        # 根据手套ID存储数据（请用自己设备的ID）
        if msg.glove_id == -778992614:  
            self.l_full_msg = full_skeleton
            self.l_short_msg = short_skeleton
        elif msg.glove_id == -237391614:  
            self.r_full_msg = full_skeleton
            self.r_short_msg = short_skeleton
        else:
            self.get_logger().warn(f"Unknown glove ID: {msg.glove_id}")

    def parse_full_skeleton_from_msg(self, msg: ManusGlove):
        """从ManusGlove消息解析全骨骼数据"""
        skeleton_list = []
        # 按照节点ID排序以确保一致性
        sorted_nodes = sorted(msg.raw_nodes, key=lambda x: x.node_id)
        
        for node in sorted_nodes:
            pose = node.pose
            position = Point(x=pose.position.x, y=pose.position.y, z=pose.position.z)
            orientation = Quaternion(x=pose.orientation.x, y=pose.orientation.y, 
                                   z=pose.orientation.z, w=pose.orientation.w)
            skeleton_pose = Pose(position=position, orientation=orientation)
            skeleton_list.append(skeleton_pose)
            
        output_array_msg = PoseArray()
        output_array_msg.header.stamp = self.get_clock().now().to_msg()
        output_array_msg.header.frame_id = "manus_glove"
        output_array_msg.poses = skeleton_list
        
        return output_array_msg

    def parse_short_skeleton_from_msg(self, msg: ManusGlove):
        """从ManusGlove消息解析短骨骼数据"""
        output_array_msg = PoseArray()
        output_array_msg.header.stamp = self.get_clock().now().to_msg()
        output_array_msg.header.frame_id = "manus_glove"
        
        # 短骨骼索引
        short_idx = [23, 24, 4, 5, 9, 10, 19, 20, 14, 15]
        
        # 按照节点ID排序
        sorted_nodes = sorted(msg.raw_nodes, key=lambda x: x.node_id)
        
        for i in short_idx:
            if i < len(sorted_nodes):
                node = sorted_nodes[i]
                pose = node.pose
                position = Point(x=pose.position.x, y=pose.position.y, z=pose.position.z)
                orientation = Quaternion(x=pose.orientation.x, y=pose.orientation.y, 
                                       z=pose.orientation.z, w=pose.orientation.w)
                skeleton_pose = Pose(position=position, orientation=orientation)
                output_array_msg.poses.append(skeleton_pose)
        
        return output_array_msg

    def pose_array_content_equal(self, msg1, msg2, tol=1e-6):
        """
        比较两个PoseArray消息内容是否相同
        保留原有逻辑，用于防止冗余发布
        """
        if msg1 is None or msg2 is None:
            return False
            
        if len(msg1.poses) != len(msg2.poses):
            return False
            
        for p1, p2 in zip(msg1.poses, msg2.poses):
            if abs(p1.position.x - p2.position.x) > tol or \
               abs(p1.position.y - p2.position.y) > tol or \
               abs(p1.position.z - p2.position.z) > tol or \
               abs(p1.orientation.x - p2.orientation.x) > tol or \
               abs(p1.orientation.y - p2.orientation.y) > tol or \
               abs(p1.orientation.z - p2.orientation.z) > tol or \
               abs(p1.orientation.w - p2.orientation.w) > tol:
                return False
        return True
        
    def timer_callback(self):
        """定时器回调函数，用于发布数据（保留原有逻辑）"""
        current_time = self.get_clock().now().to_msg()
        
        # 检查并发布左手全骨骼数据
        if self.l_full_msg is not None:
            if self.last_l_full_msg is not None and \
                self.pose_array_content_equal(self.l_full_msg, self.last_l_full_msg):
                self.same_count_l_full += 1
            else:
                self.same_count_l_full = 0
                
            self.last_l_full_msg = copy.deepcopy(self.l_full_msg)
            if self.same_count_l_full < self.same_count_threshold:
                self.l_full_msg.header.stamp = current_time
                self.pub_skeleton_left_full.publish(self.l_full_msg)
                
                # 保存数据到文件
                if self.save_to_file:
                    self._save_pose_array_to_list(self.l_full_msg, self.left_data)
            elif DEBUG:
                self.get_logger().info(f"Skipping left full skeleton publishing")
                    
        # 检查并发布右手全骨骼数据
        if self.r_full_msg is not None:
            if self.last_r_full_msg is not None and \
                self.pose_array_content_equal(self.r_full_msg, self.last_r_full_msg):
                self.same_count_r_full += 1
            else:
                self.same_count_r_full = 0
                
            self.last_r_full_msg = copy.deepcopy(self.r_full_msg)
            if self.same_count_r_full < self.same_count_threshold:
                self.r_full_msg.header.stamp = current_time
                self.pub_skeleton_right_full.publish(self.r_full_msg)
                
                # 保存数据到文件
                if self.save_to_file:
                    self._save_pose_array_to_list(self.r_full_msg, self.right_data)
            elif DEBUG:
                self.get_logger().info(f"Skipping right full skeleton publishing")
                    
        # 检查并发布左手短骨骼数据
        if self.l_short_msg is not None:
            if self.last_l_short_msg is not None and \
                self.pose_array_content_equal(self.l_short_msg, self.last_l_short_msg):
                self.same_count_l_short += 1
            else:
                self.same_count_l_short = 0
                
            self.last_l_short_msg = copy.deepcopy(self.l_short_msg)
            if self.same_count_l_short < self.same_count_threshold:
                self.l_short_msg.header.stamp = current_time
                self.pub_skeleton_left_short.publish(self.l_short_msg)
            elif DEBUG:
                self.get_logger().info(f"Skipping left short skeleton publishing")
                    
        # 检查并发布右手短骨骼数据
        if self.r_short_msg is not None:
            if self.last_r_short_msg is not None and \
                self.pose_array_content_equal(self.r_short_msg, self.last_r_short_msg):
                self.same_count_r_short += 1
            else:
                self.same_count_r_short = 0
                
            self.last_r_short_msg = copy.deepcopy(self.r_short_msg)
            if self.same_count_r_short < self.same_count_threshold:
                self.r_short_msg.header.stamp = current_time
                self.pub_skeleton_right_short.publish(self.r_short_msg)
            elif DEBUG:
                self.get_logger().info(f"Skipping right short skeleton publishing")
    
    def _save_pose_array_to_list(self, pose_array_msg, data_list):
        """将PoseArray消息转换为可序列化的格式并保存到列表"""
        # 提取时间戳（秒和纳秒）
        timestamp = pose_array_msg.header.stamp.sec + pose_array_msg.header.stamp.nanosec * 1e-9
        
        # 提取所有关节的位置和姿态数据
        poses_data = []
        for pose in pose_array_msg.poses:
            pose_data = {
                'position': [pose.position.x, pose.position.y, pose.position.z],
                'orientation': [pose.orientation.w, pose.orientation.x, 
                              pose.orientation.y, pose.orientation.z]  # w, x, y, z
            }
            poses_data.append(pose_data)
        
        # 保存为 (时间戳, 关节数据) 元组
        data_list.append((timestamp, poses_data))
    
    def _save_data_to_file(self):
        """将累积的数据保存到文件"""
        if not self.save_to_file:
            return
        
        try:
            if self.left_data:
                with open(self.left_file, 'wb') as f:
                    pickle.dump(self.left_data, f)
                # 使用print而不是logger，因为ROS2上下文可能已关闭
                try:
                    self.get_logger().info(f"已保存 {len(self.left_data)} 条左手数据到 {self.left_file}")
                except:
                    print(f"已保存 {len(self.left_data)} 条左手数据到 {self.left_file}")
            
            if self.right_data:
                with open(self.right_file, 'wb') as f:
                    pickle.dump(self.right_data, f)
                # 使用print而不是logger，因为ROS2上下文可能已关闭
                try:
                    self.get_logger().info(f"已保存 {len(self.right_data)} 条右手数据到 {self.right_file}")
                except:
                    print(f"已保存 {len(self.right_data)} 条右手数据到 {self.right_file}")
        except Exception as e:
            # 即使logger不可用，也要打印错误信息
            print(f"保存数据时出错: {e}")

def main(args=None):
    rclpy.init(args=args)
    glove_reader = GloveReader()
    
    try:
        rclpy.spin(glove_reader)
    except KeyboardInterrupt:
        # 在KeyboardInterrupt时先保存数据，再关闭
        glove_reader._save_data_to_file()
    except Exception as e:
        print(f"运行错误: {e}")
        glove_reader._save_data_to_file()
    finally:
        # 确保数据已保存（如果之前没有保存）
        try:
            glove_reader._save_data_to_file()
        except:
            pass
        # 清理资源
        try:
            glove_reader.destroy_node()
        except:
            pass
        try:
            rclpy.shutdown()
        except:
            pass

if __name__ == '__main__':
    main()
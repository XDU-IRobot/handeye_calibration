import rclpy  
from rclpy.node import Node  
import tf2_ros  
from geometry_msgs.msg import TransformStamped  
import serial  
import struct  
import math  


def quat_to_euler(w, x, y, z):
    roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = math.asin(max(-1.0, min(1.0, 2*(w*y - z*x))))
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return roll, pitch, yaw

def quat_from_euler(roll, pitch, yaw):
    cr = math.cos(roll / 2.0); sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0); sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0); sy = math.sin(yaw / 2.0)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return (w, x, y, z)

def quat_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    )
class RobotTFPublisher(Node):  
    def __init__(self):  
        super().__init__('robot_tf_publisher')  
          
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)  
          
        # 配置串口  
        self.serial_port = serial.Serial('/dev/ttyACM0', 115200, timeout=0.1)  
        self.get_logger().info(f'串口已打开: /dev/ttyACM0, 波特率: 115200')
          
        # SOF 协议相关  
        self.buffer = bytearray()  
        self.SOF_MARKER = 0x55  # 根据您的协议定义修改，需要根据实际值调整
        self.EOF_MARKER = 0xFF  # 包尾标记，需要根据实际值调整  
        self.get_logger().info(f'协议配置 - SOF: {hex(self.SOF_MARKER)}, EOF: {hex(self.EOF_MARKER)}, 帧大小: 25字节')
          
        # 创建定时器  
        self.timer = self.create_timer(0.1, self.publish_transform)
        self.get_logger().info('TF发布节点已启动，等待串口数据...')  
          
    def read_from_serial(self):  
        """解析 SOF 协议并返回位姿数据"""  
        # 读取串口数据  
        if self.serial_port.in_waiting > 0:  
            self.buffer.extend(self.serial_port.read(self.serial_port.in_waiting))  
          
        # 查找 SOF 标记  
        while len(self.buffer) >= self.get_frame_size():  
            if self.buffer[0] == self.SOF_MARKER:  
                # 解析帧数据  
                frame_data = self.parse_frame(self.buffer[:self.get_frame_size()])  
                if frame_data:  
                    self.buffer = self.buffer[self.get_frame_size():]  
                    return frame_data  
            else:  
                # 丢弃无效字节  
                self.buffer.pop(0)  
          
        return None  
    

    def parse_frame(self, frame):  
        """解析单个 SOF 帧,提取位姿数据"""  
        try:  
            # 验证包头和包尾
            if frame[0] != self.SOF_MARKER or frame[-1] != self.EOF_MARKER:
                self.get_logger().warn(f'Invalid frame markers: SOF={hex(frame[0])}, EOF={hex(frame[-1])}')
                return None
            
            # 解析数据包结构 (使用小端序 '<')
            # 偏移量: SOF(0), ID(1), TimeStamp(2-5), q0(6-9), q1(10-13), q2(14-17), q3(18-21), 
            #         robot_id(22), mode(23), EOF(24)
            packet_id = frame[1]
            timestamp = struct.unpack('<I', frame[2:6])[0]  # uint32
            q0 = struct.unpack('<f', frame[6:10])[0]  # float
            q1 = struct.unpack('<f', frame[10:14])[0]  # float
            q2 = struct.unpack('<f', frame[14:18])[0]  # float
            q3 = struct.unpack('<f', frame[18:22])[0]  # float
            robot_id = frame[22]
            mode = frame[23]
            self.get_logger().info(f'解析四元数 q0={q0}, q1={q1}, q2={q2}, q3={q3}')
            # raw = (q0, q1, q2, q3)
            # # # 补偿 yaw,roll互换，yaw,pitch取反

            # # # q_yaw180 = (0.0, 0.0, 0.0, 1.0)
            # # q_roll180 = (0.0, 1.0, 0.0, 0.0)  # 180° 绕 X（roll）
            # # # q_comp = quat_multiply(q_roll180, q_yaw180)  # 绕 Y（pitch） 180°
            # #  # raw 为传感器四元数 (w,x,y,z)
            # # q0, q1, q2, q3 = quat_multiply(q_roll180, raw)
            # orientation = (q0, q1, q2, q3)
            
            raw = (q0, q1, q2, q3)

            roll, pitch, yaw = quat_to_euler(*raw)
            pitch = -pitch                                    # 取反 pitch / yaw
            yaw = -yaw
            yaw = yaw + math.pi*5/4 - math.pi/9                    # 补偿 yaw 偏移 180°
            q_stage = quat_from_euler(roll, pitch, yaw)
            q_roll180 = (0.0, 1.0, 0.0, 0.0)                 # 绕 X 轴 180°
            q0, q1, q2, q3 = quat_multiply(q_roll180, q_stage)


            orientation = quat_from_euler(roll, pitch, yaw)
            
            
 
            # 打印调试信息（可见）
            # # 打印数据包大小
            # self.get_logger().info(f'成功解析数据包 - 帧大小: {len(frame)}')
            # raw = frame[6:22]
            # self.get_logger().info("完整帧: " + frame.hex())

            # self.get_logger().info(f'原始四元数字节: {raw.hex()}')
            # self.get_logger().info(f'解析四元数 q0={q0}, q1={q1}, q2={q2}, q3={q3}')
            
            # # 打印数据包内容
            self.get_logger().info(f'数据包 ID: {packet_id}, 时间戳: {timestamp}, 机器人 ID: {robot_id}, 模式: {mode}')
            # self.get_logger().info(f'四元数: q0={q0}, q1={q1}, q2={q2}, q3={q3}')
            
            # 返回四元数 (q0, q1, q2, q3)
            orientation = (q0, q1, q2, q3)
            
            return orientation, timestamp, robot_id, mode
        except Exception as e:  
            self.get_logger().warn(f'Failed to parse frame: {e}')  
            return None  
        
  
      
    def get_frame_size(self):  
        """返回 SOF 帧的大小"""  
        # 帧结构: SOF(1) + ID(1) + TimeStamp(4) + q0(4) + q1(4) + q2(4) + q3(4) + robot_id(1) + mode(1) + EOF(1)
        return 25  
      
    def publish_transform(self):  
        """发布 TF 变换"""  
        result = self.read_from_serial()  
        if result is None:  
            return  
          
        orientation, timestamp, robot_id, mode = result
        
        # # 确认成功发布TF
        # self.get_logger().info(f'正在发布TF变换，四元数: {orientation}')  
          
        t = TransformStamped()  
        t.header.stamp = self.get_clock().now().to_msg()
        # # 使用数据包中的时间戳（假设为毫秒）
        # t.header.stamp.sec = timestamp // 1000
        # t.header.stamp.nanosec = (timestamp % 1000) * 1000000  
        t.header.frame_id = 'robot_base_frame'  
        t.child_frame_id = 'robot_effector_frame'  
          
        # 您的数据包中只有姿态（四元数），没有位置信息
        # 如果需要位置信息，请在数据包中添加或设置为固定值
        t.transform.translation.x = 0.0  
        t.transform.translation.y = 0.0  
        t.transform.translation.z = 0.0  

        # 四元数顺序: q0, q1, q2, q3 -> 可能对应 w, x, y, z 或 x, y, z, w
        # 请根据实际情况调整映射关系
        t.transform.rotation.w = orientation[0]  # q0
        t.transform.rotation.x = orientation[1]  # q1
        t.transform.rotation.y = orientation[2]  # q2
        t.transform.rotation.z = orientation[3]  # q3

        self.tf_broadcaster.sendTransform(t)
def main(args=None):  
    rclpy.init(args=args)  
    node = RobotTFPublisher()  
    rclpy.spin(node)  
    node.destroy_node()  
    rclpy.shutdown()  
  
if __name__ == '__main__':  
    main()
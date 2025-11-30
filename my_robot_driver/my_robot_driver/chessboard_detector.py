#!/usr/bin/env python3
import math
import os
import rclpy
from rclpy.node import Node
import cv2
import numpy as np
import yaml
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped, PoseStamped
import tf2_ros
import tf2_geometry_msgs
from rclpy.duration import Duration


def _pdist(p1, p2):
    return float(np.linalg.norm(p1 - p2))


def _get_corners(gray_image, cols, rows, refine=True, checkerboard_flags=0):
    h, w = gray_image.shape[:2]
    ok, corners = cv2.findChessboardCorners(
        gray_image,
        (cols, rows),
        flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | checkerboard_flags,
    )

    if not ok:
        return ok, corners

    ok, corners = _validate_and_orient_corners(corners, cols, rows, w, h)
    if not ok:
        return False, corners

    if refine:
        corners = _refine_corners(gray_image, corners, cols, rows)

    return ok, corners


def _validate_and_orient_corners(corners, cols, rows, width, height, border=8):
    inside = (
        (border < corners[:, 0, 0])
        & (corners[:, 0, 0] < (width - border))
        & (border < corners[:, 0, 1])
        & (corners[:, 0, 1] < (height - border))
    )
    if not np.all(inside):
        return False, corners

    if rows != cols:
        if corners[0, 0, 1] > corners[-1, 0, 1]:
            corners = np.copy(np.flipud(corners))
    else:
        direction_corners = (corners[-1] - corners[0]) >= np.array([[0.0, 0.0]])
        if not np.all(direction_corners):
            if not np.any(direction_corners):
                corners = np.copy(np.flipud(corners))
            elif direction_corners[0][0]:
                corners = np.rot90(corners.reshape(rows, cols, 2)).reshape(rows * cols, 1, 2)
            else:
                corners = np.rot90(corners.reshape(rows, cols, 2), 3).reshape(rows * cols, 1, 2)
    return True, corners


def _refine_corners(gray_image, corners, cols, rows):
    min_distance = float("inf")
    for row in range(rows):
        for col in range(cols - 1):
            index = row * cols + col
            min_distance = min(min_distance, _pdist(corners[index, 0], corners[index + 1, 0]))
    for row in range(rows - 1):
        for col in range(cols):
            index = row * cols + col
            min_distance = min(min_distance, _pdist(corners[index, 0], corners[index + cols, 0]))

    if not math.isfinite(min_distance) or min_distance <= 0:
        min_distance = 5.0

    radius = max(1, int(math.ceil(min_distance * 0.5)))
    cv2.cornerSubPix(
        gray_image,
        corners,
        (radius, radius),
        (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.1),
    )
    return corners


def _fallback_corners_sb(gray_image, cols, rows, refine=True):
    if not hasattr(cv2, 'findChessboardCornersSB'):
        return False, None

    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    ok, corners = cv2.findChessboardCornersSB(gray_image, (cols, rows), flags=flags)
    if not ok:
        return False, corners

    corners = corners.reshape(rows * cols, 1, 2).astype(np.float32)
    h, w = gray_image.shape[:2]
    ok, corners = _validate_and_orient_corners(corners, cols, rows, w, h)
    if not ok:
        return False, corners

    if refine:
        corners = _refine_corners(gray_image, corners, cols, rows)

    return True, corners


class ChessboardDetector(Node):
    def __init__(self):
        super().__init__('chessboard_detector')
        
        # 声明参数
        self.declare_parameter('chessboard_width', 8)  # 内角点数量（列）
        self.declare_parameter('chessboard_height', 6)  # 内角点数量（行）
        self.declare_parameter('square_size', 0.025)  # 棋盘格边长（米）
        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('camera_info_yaml', '')
        self.declare_parameter('use_camera_info_topic', False)
        self.declare_parameter('enable_clahe', True)
        self.declare_parameter('clahe_clip_limit', 2.0)
        self.declare_parameter('clahe_tile_grid_size', [8, 8])
        self.declare_parameter('median_blur_kernel', 5)
        self.declare_parameter('use_findchessboard_sb', True)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_pose', True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')
        self.declare_parameter('chessboard_frame', 'chessboard')
        
        # 获取参数
        self.chessboard_width = self.get_parameter('chessboard_width').value
        self.chessboard_height = self.get_parameter('chessboard_height').value
        self.square_size = self.get_parameter('square_size').value
        self.image_topic = self.get_parameter('image_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.camera_info_yaml_path = self.get_parameter('camera_info_yaml').value
        self.use_camera_info_topic = self.get_parameter('use_camera_info_topic').value
        self.enable_clahe = self.get_parameter('enable_clahe').value
        self.clahe_clip_limit = float(self.get_parameter('clahe_clip_limit').value)
        tile_grid = self.get_parameter('clahe_tile_grid_size').value
        if isinstance(tile_grid, (list, tuple)) and len(tile_grid) >= 2:
            self.clahe_tile_grid_size = (max(1, int(tile_grid[0])), max(1, int(tile_grid[1])))
        else:
            self.clahe_tile_grid_size = (8, 8)
        self.median_blur_kernel = int(self.get_parameter('median_blur_kernel').value)
        self.use_findchessboard_sb = self.get_parameter('use_findchessboard_sb').value
        self.publish_tf_enabled = self.get_parameter('publish_tf').value
        self.publish_pose_enabled = self.get_parameter('publish_pose').value
        self.publish_debug_image_enabled = self.get_parameter('publish_debug_image').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.chessboard_frame = self.get_parameter('chessboard_frame').value
        
        # 初始化 CV Bridge
        self.bridge = CvBridge()
        
        # 相机内参
        self.camera_matrix = None
        self.dist_coeffs = None
        self.camera_info_received = False

        if self.camera_info_yaml_path:
            if self.load_camera_info_from_yaml(self.camera_info_yaml_path):
                self.camera_info_received = True
                self.get_logger().info(
                    f'已从 YAML 文件加载相机内参: {self.camera_info_yaml_path}'
                )
            else:
                if self.use_camera_info_topic:
                    self.get_logger().warn(
                        f'无法从 {self.camera_info_yaml_path} 读取相机内参，将等待 CameraInfo 话题'
                    )
                else:
                    self.get_logger().error(
                        f'无法从 {self.camera_info_yaml_path} 读取相机内参，且未启用 CameraInfo 订阅'
                    )
        
        # 订阅相机话题
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )
        
        self.camera_info_sub = None
        if not self.camera_info_received and self.use_camera_info_topic:
            self.camera_info_sub = self.create_subscription(
                CameraInfo,
                self.camera_info_topic,
                self.camera_info_callback,
                10
            )
        elif not self.camera_info_received:
            self.get_logger().warn(
                '未加载相机内参且 use_camera_info_topic 为 False，将无法处理图像',
                throttle_duration_sec=5.0
            )
        
        # 发布器
        if self.publish_debug_image_enabled:
            self.debug_image_pub = self.create_publisher(
                Image,
                '/chessboard/debug_image',
                10
            )
        
        if self.publish_pose_enabled:
            self.pose_pub = self.create_publisher(
                PoseStamped,
                '/chessboard/pose',
                10
            )
        
        if self.publish_tf_enabled:
            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # 准备棋盘格的3D点（世界坐标系）
        self.object_points = np.zeros(
            (self.chessboard_height * self.chessboard_width, 3),
            np.float32
        )
        self.object_points[:, :2] = np.mgrid[
            0:self.chessboard_width,
            0:self.chessboard_height
        ].T.reshape(-1, 2)
        self.object_points *= self.square_size
        
        self.get_logger().info(
            f'棋盘格检测节点已启动 - 尺寸: {self.chessboard_width}x{self.chessboard_height}, '
            f'格子大小: {self.square_size}m'
        )
        self.get_logger().info(f'订阅图像话题: {self.image_topic}')
        if self.use_camera_info_topic:
            self.get_logger().info(f'订阅相机信息话题: {self.camera_info_topic}')
        else:
            self.get_logger().info('已禁用 CameraInfo 订阅，仅使用 YAML/静态内参')
        if self.camera_info_yaml_path:
            self.get_logger().info(f'相机内参 YAML: {self.camera_info_yaml_path}')
    
    def camera_info_callback(self, msg):
        """接收相机内参"""
        if not self.camera_info_received:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.camera_info_received = True
            self.get_logger().info('已接收相机内参')
            self.get_logger().info(f'相机矩阵:\n{self.camera_matrix}')
    
    def image_callback(self, msg):
        """处理图像并检测棋盘格"""
        if not self.camera_info_received:
            if self.use_camera_info_topic:
                self.get_logger().warn('等待 CameraInfo 消息以获取内参...', throttle_duration_sec=5.0)
            else:
                self.get_logger().error('尚未加载相机内参，且 Disabled CameraInfo 订阅', throttle_duration_sec=5.0)
            return
        
        try:
            # frame_stamp = msg.header.stamp
            # if frame_stamp.sec == 0 and frame_stamp.nanosec == 0:
            #     frame_stamp = self.get_clock().now().to_msg()
            #     self.get_logger().warn(
            #         '输入图像时间戳为0，使用节点当前时间作为替代',
            #         throttle_duration_sec=5.0
            #     )
            # frame_stamp = self.get_clock().now().to_msg() 
            now = self.get_clock().now()
            frame_stamp = (now - Duration(seconds=0.005)).to_msg()

            header = Header()
            header.stamp = frame_stamp
            header.frame_id = self.camera_frame

            # 将 ROS 图像转换为 OpenCV 格式并预处理
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            gray = self.preprocess_image(cv_image)
            
            # 检测棋盘格角点
            ret, corners = _get_corners(
                gray,
                self.chessboard_width,
                self.chessboard_height,
                refine=True,
                checkerboard_flags=0,
            )

            used_sb = False
            if (not ret) and self.use_findchessboard_sb:
                ret, corners = _fallback_corners_sb(
                    gray,
                    self.chessboard_width,
                    self.chessboard_height,
                    refine=True,
                )
                used_sb = ret

            if ret:
                if used_sb:
                    self.get_logger().debug('使用 findChessboardCornersSB 检测棋盘格', throttle_duration_sec=5.0)

                # 求解 PnP 问题，获取相机到棋盘格的变换
                success, rvec, tvec = cv2.solvePnP(
                    self.object_points,
                    corners,
                    self.camera_matrix,
                    self.dist_coeffs
                )
                
                if success:
                    # 将旋转向量转换为旋转矩阵
                    rotation_matrix, _ = cv2.Rodrigues(rvec)
                    
                    # 转换为四元数
                    quaternion = self.rotation_matrix_to_quaternion(rotation_matrix)
                    
                    # 发布 TF
                    if self.publish_tf_enabled:
                        self.publish_transform(tvec, quaternion, header)
                    
                    # 发布位姿
                    if self.publish_pose_enabled:
                        self.publish_pose(tvec, quaternion, header)
                    
                    # 发布调试图像
                    if self.publish_debug_image_enabled:
                        debug_image = cv_image.copy()
                        cv2.drawChessboardCorners(
                            debug_image,
                            (self.chessboard_width, self.chessboard_height),
                            corners,
                            ret,
                        )
                        
                        # 绘制坐标轴
                        cv2.drawFrameAxes(
                            debug_image,
                            self.camera_matrix,
                            self.dist_coeffs,
                            rvec,
                            tvec,
                            self.square_size * 3
                        )
                        
                        # 添加文本信息
                        cv2.putText(
                            debug_image,
                            f'Position: [{tvec[0][0]:.3f}, {tvec[1][0]:.3f}, {tvec[2][0]:.3f}]',
                            (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6,
                            (0, 255, 0),
                            2
                        )
                        
                        debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
                        debug_msg.header = header
                        self.debug_image_pub.publish(debug_msg)
                    
                    self.get_logger().info(
                        f'检测到棋盘格 - 位置: [{tvec[0][0]:.3f}, {tvec[1][0]:.3f}, {tvec[2][0]:.3f}]',
                        throttle_duration_sec=1.0
                    )
                else:
                    self.get_logger().warn('PnP求解失败', throttle_duration_sec=5.0)
            else:
                self.get_logger().debug('未检测到棋盘格', throttle_duration_sec=5.0)
                
        except Exception as e:
            self.get_logger().error(f'图像处理错误: {str(e)}')
    
    def rotation_matrix_to_quaternion(self, R):
        """将旋转矩阵转换为四元数 (w, x, y, z)"""
        trace = np.trace(R)
        
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
        
        return (w, x, y, z)
    
    def publish_transform(self, tvec, quaternion, header):
        """发布 TF 变换"""
        t = TransformStamped()
        t.header.stamp = header.stamp
        t.header.frame_id = self.camera_frame
        t.child_frame_id = self.chessboard_frame
        
        t.transform.translation.x = float(tvec[0][0])
        t.transform.translation.y = float(tvec[1][0])
        t.transform.translation.z = float(tvec[2][0])
        
        t.transform.rotation.w = float(quaternion[0])
        t.transform.rotation.x = float(quaternion[1])
        t.transform.rotation.y = float(quaternion[2])
        t.transform.rotation.z = float(quaternion[3])
        
        self.tf_broadcaster.sendTransform(t)
    
    def publish_pose(self, tvec, quaternion, header):
        """发布位姿消息"""
        pose_msg = PoseStamped()
        pose_msg.header.stamp = header.stamp
        pose_msg.header.frame_id = self.camera_frame
        
        pose_msg.pose.position.x = float(tvec[0][0])
        pose_msg.pose.position.y = float(tvec[1][0])
        pose_msg.pose.position.z = float(tvec[2][0])
        
        pose_msg.pose.orientation.w = float(quaternion[0])
        pose_msg.pose.orientation.x = float(quaternion[1])
        pose_msg.pose.orientation.y = float(quaternion[2])
        pose_msg.pose.orientation.z = float(quaternion[3])
        
        self.pose_pub.publish(pose_msg)

    def preprocess_image(self, cv_image):
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)

        if self.median_blur_kernel >= 3 and self.median_blur_kernel % 2 == 1:
            gray = cv2.medianBlur(gray, self.median_blur_kernel)

        if self.enable_clahe:
            clip_limit = max(0.1, float(self.clahe_clip_limit))
            tile_w = max(1, min(64, int(self.clahe_tile_grid_size[0])))
            tile_h = max(1, min(64, int(self.clahe_tile_grid_size[1])))
            clahe = cv2.createCLAHE(clipLimit=clip_limit, tileGridSize=(tile_w, tile_h))
            gray = clahe.apply(gray)

        return gray

    def load_camera_info_from_yaml(self, yaml_path):
        """从相机标定 YAML 文件加载内参"""
        if not os.path.exists(yaml_path):
            self.get_logger().error(f'相机内参文件不存在: {yaml_path}')
            return False

        try:
            with open(yaml_path, 'r') as f:
                data = yaml.safe_load(f)
        except Exception as exc:
            self.get_logger().error(f'读取相机内参 YAML 失败: {exc}')
            return False

        camera_matrix_data = None
        distortion_data = None

        if isinstance(data, dict):
            if 'camera_matrix' in data:
                camera_matrix_entry = data['camera_matrix']
                if isinstance(camera_matrix_entry, dict) and 'data' in camera_matrix_entry:
                    camera_matrix_data = camera_matrix_entry['data']
                else:
                    camera_matrix_data = camera_matrix_entry
            elif 'K' in data:
                camera_matrix_data = data['K']

            if 'distortion_coefficients' in data:
                distortion_entry = data['distortion_coefficients']
                if isinstance(distortion_entry, dict) and 'data' in distortion_entry:
                    distortion_data = distortion_entry['data']
                else:
                    distortion_data = distortion_entry
            elif 'D' in data:
                distortion_data = data['D']

        if camera_matrix_data is None:
            self.get_logger().error('相机内参 YAML 缺少 camera_matrix / K 字段')
            return False

        if distortion_data is None:
            self.get_logger().warn('相机内参 YAML 缺少 distortion_coefficients / D 字段，默认零畸变')
            distortion_data = [0.0, 0.0, 0.0, 0.0, 0.0]

        try:
            self.camera_matrix = np.array(camera_matrix_data, dtype=np.float64).reshape(3, 3)
            self.dist_coeffs = np.array(distortion_data, dtype=np.float64)
        except ValueError as exc:
            self.get_logger().error(f'解析相机内参失败: {exc}')
            return False

        return True


def main(args=None):
    rclpy.init(args=args)
    node = ChessboardDetector()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

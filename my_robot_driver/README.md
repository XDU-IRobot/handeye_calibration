# My Robot Driver Package

这个包包含了机器人驱动相关的节点。

## 节点说明

### 1. robot_tf_publisher
从串口读取IMU数据并发布TF变换。

**功能**：
- 通过串口接收机器人姿态数据（四元数格式）
- 解析自定义的二进制协议
- 发布TF变换

**数据包格式**：
```c
typedef struct __attribute__((packed)) {
  uint8_t SOF;        // 包头标记 (0x55)
  uint8_t ID;         // 数据包ID
  uint32_t TimeStamp; // 时间戳
  float q0;           // 四元数 w
  float q1;           // 四元数 x
  float q2;           // 四元数 y
  float q3;           // 四元数 z
  uint8_t robot_id;   // 机器人ID
  uint8_t mode;       // 模式
  uint8_t EOF;        // 包尾标记 (0xFF)
} Gimaballmurname_SCM_t;
```

**运行**：
```bash
ros2 run my_robot_driver robot_tf_publisher
```

---

### 2. chessboard_detector
检测相机图像中的棋盘格标定板并发布其位姿。

**功能**：
- 实时检测棋盘格角点
- 使用 ROS camera_calibration 同款边界/方向校验与自适应亚像素精炼，提高角点稳定性
- 附加可选图像预处理（中值滤波 + CLAHE）与 OpenCV `findChessboardCornersSB` 兜底，提高复杂光照与噪声条件下的鲁棒性
- 计算棋盘格相对于相机的6D位姿
- 发布TF变换和位姿消息
- 发布带有检测可视化的调试图像

**参数**：

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `chessboard_width` | int | 8 | 棋盘格内角点列数 |
| `chessboard_height` | int | 6 | 棋盘格内角点行数 |
| `square_size` | float | 0.025 | 棋盘格边长（米） |
| `image_topic` | string | /image_raw | 输入图像话题 |
| `camera_info_topic` | string | /camera/camera_info | 相机内参话题 |
| `camera_info_yaml` | string | (空) | 相机标定 YAML 文件路径，设置后可直接加载内参 |
| `use_camera_info_topic` | bool | false | 是否订阅 CameraInfo 话题（默认仅依赖 YAML） |
| `enable_clahe` | bool | true | 是否启用 CLAHE 对比度自适应均衡 |
| `clahe_clip_limit` | double | 2.0 | CLAHE 剪裁限制，数值越大对比度越强 |
| `clahe_tile_grid_size` | int | 8 | CLAHE 网格大小，越大越平滑 |
| `median_blur_kernel` | int | 5 | 中值滤波核大小，0/1/偶数表示禁用 |
| `use_findchessboard_sb` | bool | true | 是否在常规检测失败时使用 `findChessboardCornersSB` 兜底 |
| `publish_tf` | bool | true | 是否发布TF |
| `publish_pose` | bool | true | 是否发布位姿 |
| `publish_debug_image` | bool | true | 是否发布调试图像 |
| `camera_frame` | string | camera_color_optical_frame | 相机坐标系名称 |
| `chessboard_frame` | string | chessboard | 棋盘格坐标系名称 |

**发布的话题**：
- `/chessboard/pose` (geometry_msgs/PoseStamped) - 棋盘格位姿
- `/chessboard/debug_image` (sensor_msgs/Image) - 带检测结果的调试图像
- `/tf` - 棋盘格TF变换

**基本运行**：
```bash
ros2 run my_robot_driver chessboard_detector
```

**带参数运行示例**：
```bash
ros2 run my_robot_driver chessboard_detector \
  --ros-args \
  -p chessboard_width:=9 \
  -p chessboard_height:=7 \
  -p square_size:=0.03 \
  -p image_topic:=/camera/color/image_raw \
  -p camera_info_yaml:=/path/to/camera_info.yaml
```

**使用 RealSense 相机示例**：
```bash
# 启动 RealSense 相机
ros2 launch realsense2_camera rs_launch.py

# 在另一个终端启动棋盘格检测
ros2 run my_robot_driver chessboard_detector \
  --ros-args \
  -p image_topic:=/camera/camera/color/image_raw \
  -p camera_frame:=camera_color_optical_frame \
  -p camera_info_yaml:=/path/to/camera_info.yaml
```

**查看调试图像**：
```bash
# 使用 rqt_image_view
ros2 run rqt_image_view rqt_image_view /chessboard/debug_image

# 或使用 rviz2 查看TF
rviz2
```

---

## 安装依赖

### ROS2 依赖
```bash
sudo apt install ros-humble-cv-bridge ros-humble-image-geometry
```

### Python 依赖
```bash
pip3 install opencv-python numpy pyserial
```

---

## 编译

```bash
cd ~/easy_handeye2_ws
colcon build --packages-select my_robot_driver
source install/setup.bash
```

---

## 与 easy_handeye2 配合使用
easy_handeye2 手眼标定包: https://github.com/marcoesposito1988/easy_handeye2
棋盘格检测节点可以与 `easy_handeye2` 手眼标定包配合使用：

1. 启动机器人TF发布节点：
```bash
ros2 run my_robot_driver robot_tf_publisher
```

2. 启动相机（如 RealSense）：
```bash
ros2 launch realsense2_camera rs_launch.py
```

3. 启动棋盘格检测：
```bash
ros2 run my_robot_driver chessboard_detector \
  --ros-args \
  -p image_topic:=/camera/camera/color/image_raw \
  -p camera_info_topic:=/camera/camera/color/camera_info \
  -p use_camera_info_topic:=True
```

4. 启动 easy_handeye2 标定：
```bash
ros2 launch easy_handeye2 calibrate.launch.py
```

---

## 故障排除

### 棋盘格检测问题

**问题：无法检测到棋盘格**
- 确认棋盘格参数（行列数）设置正确
- 检查棋盘格是否清晰可见、光照充足
- 尝试调整相机到棋盘格的距离
- 确保棋盘格完全在视野内

**问题：检测不稳定**
- 提高图像分辨率
- 改善光照条件
- 减少运动模糊
- 使用更大的棋盘格

**问题：TF 报错 “extrapolation into the future”**
- 相机驱动若未在 `/image_raw` 的 `header.stamp` 中写入时间，`chessboard_detector` 会自动使用节点当前时间，但仍需保证图像持续刷新。
- 通过 `ros2 run tf2_ros tf2_echo camera_color_optical_frame chessboard` 确认 TF 时间戳已经前进（不为 0），否则检查相机话题是否正常发布。
- 如需回退到 `CameraInfo` 话题，可在启动参数中设置 `-p use_camera_info_topic:=True` 并确保对应的话题存在。

### 串口通信问题

**问题：无法打开串口 /dev/ttyACM0**
```bash
# 添加用户到 dialout 组
sudo usermod -a -G dialout $USER
# 重新登录使生效

# 或直接修改权限
sudo chmod 666 /dev/ttyACM0
```

**问题：没有收到数据**
- 检查串口设备路径是否正确
- 确认波特率设置（默认 115200）
- 验证数据包的包头包尾标记（SOF=0x55, EOF=0xFF）

---


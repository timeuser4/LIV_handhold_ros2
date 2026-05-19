# LIV_handhold_ros2

LIV_handhold 硬件同步方案的 **ROS2 Humble** 移植版。

## 与原版 [LIV_handhold](https://github.com/xuankuzcr/LIV_handhold) 的差异

| 维度 | 原版 | 本仓库 |
|------|------|--------|
| ROS 版本 | ROS1 (noetic) | **ROS2 (Humble)** |
| LiDAR 驱动 | `livox_ros_driver` + `livox_ros_driver2` | **仅 `livox_ros_driver2`**（双版本 CMake，ROS1/ROS2 切换） |
| 相机驱动 | `mvs_ros_driver` (catkin) | `mvs_ros_driver` (ament_cmake) |
| 时间同步 | 依赖 STM32 串口发 GPRMC | **软件生成 GPRMC**，无需 STM32 串口连接 |
| 启动文件 | `.launch` (XML) | `.launch.py` (Python) + 保留 `.launch` |
| 共享内存 | `/home/nvidia/timeshare` | `/home/<user>/timeshare`（动态用户名） |

### 关键改动

**livox_ros_driver2:**
- 共享内存时间戳导出（`/home/<user>/timeshare`），每帧点云写入 PPS 时间戳
- 持续 GPRMC 时间同步线程（`StartContinuousRmcSync`）：无需 STM32 串口，用系统时间生成 GPRMC 报文，每秒通过 `SetLivoxLidarRmcSyncTime` 发送给雷达
- `DRIVER_ERROR` 宏替换（ROS1 `ROS_ERROR` → 跨版本 `DRIVER_ERROR`）
- `package_ros1.xml` / `package_ros2.xml` 双版本切换
- 新增 `launch_ROS1/mid360.launch`

**mvs_ros_driver:**
- 完整 ROS1 → ROS2 API 移植（`rclcpp`、`image_transport`、`cv_bridge`）
- 共享内存时间戳读取（`/home/<user>/timeshare`），相机图像与 LiDAR 使用同一 PPS 时间源
- 多相机 SerialNumber 匹配
- 多种 PixelFormat 支持（RGB8, BayerRG8, BayerRG12Packed, BayerGB12Packed, BayerGB8）
- aarch64 / x86_64 自适应
- `Transport Hint: compressed` 修复（RViz2 ARM64 raw transport 兼容性问题）

## 硬件要求

- Livox MID360 LiDAR
- Hikrobot MVS 相机（MV-CU013-A0UC 或其他）
- 硬件同步盒（PPS 电平转换器：LiDAR Sync ↔ 相机 LINE0）

## 编译 (ROS2 Humble)

```bash
# 前置依赖
sudo apt install ros-humble-cv-bridge ros-humble-image-transport ros-humble-pcl-ros
# Livox SDK2: https://github.com/Livox-SDK/Livox-SDK2

cd ~/fast_ws/src
git clone https://github.com/timeuser4/LIV_handhold_ros2.git

# livox_ros_driver2
cd livox_ros_driver2
cp package_ros2.xml package.xml
cd ~/fast_ws
colcon build --packages-select livox_ros_driver2 --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble

# mvs_ros_driver (需要 /opt/MVS SDK)
colcon build --packages-select mvs_ros_driver
```

## 运行

```bash
source ~/fast_ws/install/setup.bash

# 1. 启动 LiDAR
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 2. 启动相机（触发模式）
ros2 run mvs_ros_driver grabImgWithTrigger \
  $(ros2 pkg prefix mvs_ros_driver)/share/mvs_ros_driver/config/left_camera_trigger.yaml

# 3. 查看图像
ros2 run rqt_image_view rqt_image_view /img_color
```

## 许可

基于原版 [LIV_handhold](https://github.com/xuankuzcr/LIV_handhold) (GPLv3) 修改。`livox_ros_driver2` 原始代码版权归 Livox Technology 所有 (MIT)。

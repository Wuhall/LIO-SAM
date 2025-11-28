# LIO-SAM ROS2 Humble 迁移指南

## 概述

本项目已从ROS1迁移到ROS2 Humble。本文档说明如何构建和运行项目。

## 已完成的工作

1. ✅ 更新了`package.xml`为ROS2格式（ament_cmake）
2. ✅ 更新了`CMakeLists.txt`为ROS2格式
3. ✅ 更新了`utility.h`中的ROS1头文件为ROS2
4. ✅ 更新了`imageProjection.cpp`为ROS2 API
5. ✅ 创建了ROS2 Python格式的launch文件
6. ✅ 创建了`setup.py`用于安装launch文件

## 待完成的工作

以下源代码文件仍需要从ROS1转换为ROS2：
- `src/featureExtraction.cpp`
- `src/imuPreintegration.cpp`
- `src/mapOptmization.cpp`

转换要点：
- 将`ros::Subscriber`改为`rclcpp::Subscription<MessageType>::SharedPtr`
- 将`ros::Publisher`改为`rclcpp::Publisher<MessageType>::SharedPtr`
- 将`ConstPtr`改为`SharedPtr`
- 将`ros::Time`改为`rclcpp::Time`
- 将`.toSec()`改为`rclcpp::Time(...).seconds()`
- 将`ROS_INFO/ERROR/WARN`改为`RCLCPP_INFO/ERROR/WARN`
- 将`ros::init`改为`rclcpp::init`
- 将`ros::spin()`改为`rclcpp::spin(node)`
- 将`tf::`改为`tf2::`
- 参数获取方式改为ROS2格式（使用node->declare_parameter和node->get_parameter）

## 构建项目

### 前提条件

1. 安装ROS2 Humble：
```bash
sudo apt install ros-humble-desktop
```

2. 安装依赖：
```bash
sudo apt install ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
                 ros-humble-tf2-eigen ros-humble-cv-bridge ros-humble-pcl-conversions \
                 ros-humble-pcl-ros ros-humble-robot-state-publisher \
                 ros-humble-xacro ros-humble-rviz2
```

3. 安装GTSAM：
```bash
sudo apt install libgtsam-dev
```

### 构建步骤

1. 创建工作空间（如果还没有）：
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
```

2. 将LIO-SAM项目复制到工作空间：
```bash
cp -r /home/lucas/workspace/LIO-SAM ~/ros2_ws/src/
```

3. 安装Python依赖（如果需要）：
```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
pip3 install -r src/LIO-SAM/requirements.txt  # 如果有requirements.txt
```

4. 构建项目：
```bash
cd ~/ros2_ws
colcon build --packages-select lio_sam
```

## 运行项目

### 1. 配置参数

编辑`config/params.yaml`文件，确保参数名称使用点号分隔（ROS2格式）：
```yaml
lio_sam:
  pointCloudTopic: "/rslidar_points"
  imuTopic: "/dog_imu_raw"
  # ... 其他参数
```

### 2. 启动项目

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch lio_sam run.launch.py
```

### 3. 单独运行节点（用于调试）

```bash
# 终端1: IMU预积分
ros2 run lio_sam lio_sam_imuPreintegration

# 终端2: 图像投影
ros2 run lio_sam lio_sam_imageProjection

# 终端3: 特征提取
ros2 run lio_sam lio_sam_featureExtraction

# 终端4: 地图优化
ros2 run lio_sam lio_sam_mapOptmization
```

## 参数配置说明

ROS2中参数使用点号分隔，例如：
- ROS1: `lio_sam/pointCloudTopic`
- ROS2: `lio_sam.pointCloudTopic`

在代码中，参数通过以下方式获取：
```cpp
node->declare_parameter<std::string>("lio_sam.pointCloudTopic", "default_value");
node->get_parameter("lio_sam.pointCloudTopic", pointCloudTopic);
```

## 常见问题

### 1. 消息类型错误
确保所有消息类型使用`msg`命名空间，例如：
- `sensor_msgs::msg::Imu`而不是`sensor_msgs::Imu`
- `nav_msgs::msg::Odometry`而不是`nav_msgs::Odometry`

### 2. 参数加载失败
确保YAML文件中的参数名使用点号分隔，并且通过launch文件正确加载。

### 3. TF转换错误
ROS2使用tf2，确保：
- 使用`tf2::Quaternion`而不是`tf::Quaternion`
- 使用`tf2::fromMsg`而不是`tf::quaternionMsgToTF`

## 下一步

1. 完成剩余源代码文件的ROS2转换
2. 测试所有功能
3. 优化性能
4. 更新文档

## 参考资源

- [ROS2迁移指南](https://docs.ros.org/en/humble/Contributing/Migration-Guide.html)
- [ROS2 C++ API文档](https://docs.ros2.org/humble/api/rclcpp/)
- [ROS2 Launch系统](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html)

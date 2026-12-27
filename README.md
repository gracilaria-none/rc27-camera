# rgbd_cube_and_tower_arm_fast · 四轴机械臂末端视觉加速版

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [性能报告](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md)

本分支只含 [rgbd_cube_and_tower_arm_fast](src/rgbd_cube_and_tower_arm_fast)，面向 **Ubuntu 22.04 / ROS 2 Humble**。保留全分辨率分割和原有判定阈值，并行处理支撑面投影和分层拟合。

## 安装与构建

在已安装 Git、ROS 2 Humble 和 colcon 的终端执行。

```bash
git clone --single-branch --branch rgbd_cube_and_tower_arm_fast https://github.com/gracilaria-none/rc27-camera.git rgbd_cube_and_tower_arm_fast
cd rgbd_cube_and_tower_arm_fast
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev python3-numpy python3-pytest \
    ros-humble-ament-cmake-python ros-humble-ament-cmake-pytest ros-humble-pybind11-vendor \
    ros-humble-ros2launch libopencv-dev python3-opencv python3-pyqt5 ros-humble-cv-bridge ros-humble-message-filters ros-humble-visualization-msgs
colcon build --packages-select rgbd_cube_and_tower_arm_fast --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 无设备演示

请选择空闲的 ROS 域，先停止使用同名话题的旧节点。按 Ctrl+C 退出。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch rgbd_cube_and_tower_arm_fast cube_and_tower.launch.py source:=synthetic dashboard:=false
```

默认话题前缀为 `/rgbd_cube_and_tower_arm`。模拟使用同步位姿，真实机械臂需要先填写 [arm.json](src/rgbd_cube_and_tower_arm_fast/config/arm.json)。节点只读取关节反馈。单独构建时可运行 `ros2 run rgbd_cube_and_tower_arm_fast benchmark --frames 120 --check`，使用 `--compare` 还需要原 ARM 包。

## 测试与性能

```bash
QT_QPA_PLATFORM=offscreen colcon test --packages-select rgbd_cube_and_tower_arm_fast --return-code-on-test-failure
colcon test-result --verbose
```

ARM 120 帧离线场景平均提速 **1.84 倍**。带界面模拟运行 180 帧，实测 29.99 Hz，标注图和标记全部配对。数据来自同机 Docker 回放，未连接实际设备。完整复测方法和原始数据见[无设备验证报告](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md)。

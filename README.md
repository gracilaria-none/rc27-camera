# robocon_map_v4 · IMU 定位与地图 V4

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [性能报告](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md)

本分支只含 [robocon_map_v4](src/robocon_map_v4)，面向 **Ubuntu 22.04 / ROS 2 Humble**。从 V3 迁移到 Humble，处理 IMU、配准深度、目标跟踪、建塔位置及抓取反馈。

## 安装与构建

在已安装 Git、ROS 2 Humble 和 colcon 的终端执行。

```bash
git clone --single-branch --branch robocon_map_v4 https://github.com/gracilaria-none/rc27-camera.git robocon_map_v4
cd robocon_map_v4
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev python3-numpy python3-pytest \
    ros-humble-ament-cmake-python ros-humble-ament-cmake-pytest ros-humble-pybind11-vendor \
    ros-humble-ros2launch libeigen3-dev libsimdjson-dev qtbase5-dev python3-pyqt5 python3-yaml
colcon build --packages-select robocon_map_v4 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 无设备演示

请选择空闲的 ROS 域，先停止使用同名话题的旧节点。按 Ctrl+C 退出。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch robocon_map_v4 field.launch.py mode:=sim gui:=false
```

默认沿用 `/robocon_map_v3`。在同一 ROS 域另开终端发送 `ros2 topic pub --once /robocon_map_v3/start std_msgs/msg/Bool "{data: true}"` 启动。可用 `map_node:=robocon_map_v4` 切换名称。实机前检查 [系统配置](src/robocon_map_v4/config/system.yaml)。ARM 底座系矩阵不能直接作为相机系矩阵使用。

## 测试与性能

```bash
QT_QPA_PLATFORM=offscreen colcon test --packages-select robocon_map_v4 --return-code-on-test-failure
colcon test-result --verbose
```

相对 V3，地图回放提速 **1.12～1.16 倍**，加入离屏 Qt 界面后为 **1.01～1.11 倍**。数据来自同机 Docker 回放，未连接实际设备。完整复测方法和原始数据见[无设备验证报告](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md)。

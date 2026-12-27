# grasp_detector_fast · 腕部 RGB-D 抓取检测加速版

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [性能报告](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md)

本分支只含 [grasp_detector_fast](src/grasp_detector_fast)，面向 **Ubuntu 22.04 / ROS 2 Humble**。通过 C++ 处理颜色和深度统计，保留原有试提确认、空抓和掉落状态机。

## 安装与构建

在已安装 Git、ROS 2 Humble 和 colcon 的终端执行。

```bash
git clone --single-branch --branch grasp_detector_fast https://github.com/gracilaria-none/rc27-camera.git grasp_detector_fast
cd grasp_detector_fast
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev python3-numpy python3-pytest \
    ros-humble-ament-cmake-python ros-humble-ament-cmake-pytest ros-humble-pybind11-vendor \
    ros-humble-ros2launch libopencv-dev python3-opencv ros-humble-cv-bridge ros-humble-message-filters
colcon build --packages-select grasp_detector_fast --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 无设备演示

请选择空闲的 ROS 域，先停止使用同名话题的旧节点。按 Ctrl+C 退出。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch grasp_detector_fast grasp.launch.py simulate:=true scenario:=drop show_window:=false
```

在同一 ROS 域另开终端运行 `ros2 topic echo /grasp/status`，观察抓稳和掉落状态。实机前检查 [相机话题及阈值](src/grasp_detector_fast/config/detector.yaml)。节点只发布视觉判断，不控制吸盘。

## 测试与性能

```bash
QT_QPA_PLATFORM=offscreen colcon test --packages-select grasp_detector_fast --return-code-on-test-failure
colcon test-result --verbose
```

标准模拟场景平均提速 **12.82 倍**，带噪声场景为 **5.50 倍**。数据来自同机 Docker 回放，未连接实际设备。完整复测方法和原始数据见[无设备验证报告](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md)。

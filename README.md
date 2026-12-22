# robocon_map · 场地定位与目标跟踪

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [验证记录](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/validation.md)

将相机观测投影到场地，显示机器人位姿、路径和已确认目标。本分支是只含 [`robocon_map`](src/robocon_map) 的 ROS 2 Humble 工作区。

## 安装与构建

使用 Ubuntu 22.04 和 ROS 2 Humble。先安装 Git、colcon 并初始化 rosdep。编译 C++ 扩展还需要 C++17、CMake、Python 3 开发头文件及 pybind11。以下命令从新终端开始，已克隆时直接进入工作区。

```bash
git clone --single-branch --branch robocon_map https://github.com/gracilaria-none/rc27-camera.git robocon_map
cd robocon_map
source /opt/ros/humble/setup.bash
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-select robocon_map
source install/setup.bash
```

## 无设备演示

测试时选择空闲的 ROS 域，避免模拟话题进入实机系统。图形演示需要可用桌面。按 Ctrl+C 停止启动进程。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch robocon_map field.launch.py mode:=sim start:=R1
```

在窗口点“启动定位”，等静止校准完成，再点“前进 0.5 m”或“右转 45°”。青色箭头表示机器人，虚线表示轨迹。无桌面时可追加 `gui:=false`，在另一个同域终端用 `ros2 topic echo /robocon_map/state` 查看状态。

内置模拟可独立运行。实机模式需另行启动 IMU 和视觉节点。请先核对 [起点和场地尺寸](src/robocon_map/config/field.yaml)、[话题和外参](src/robocon_map/config/system.yaml)。缺少绝对位置校正时，IMU 积分会累积漂移。

[查看接口、外参约定、校准和地图测试](src/robocon_map/README.md)

## 运行效果

以下为模拟数据录制的画面。从 R1 出发，沿青色虚线移动并记录 5 个目标。[查看原始截图](docs/demo/field.png)

![场地定位与目标跟踪模拟运行](docs/demo/field.gif)

## 复测

在工作区根目录运行。测试使用合成数据或固定样例，硬件精度和持续运行稳定性仍需实测。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104 QT_QPA_PLATFORM=offscreen
colcon test --packages-select robocon_map --return-code-on-test-failure
colcon test-result --verbose
```

# rgbd_cube_and_tower_free · Free · 无地面参考的目标识别

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [验证记录](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/validation.md)

根据目标自身几何形状识别单箱、叠放和塔，适合看不到地面的视角。本分支是只含 [`rgbd_cube_and_tower_free`](src/rgbd_cube_and_tower_free) 的 ROS 2 Humble 工作区。

## 安装与构建

使用 Ubuntu 22.04 和 ROS 2 Humble。先安装 Git、colcon 并初始化 rosdep。编译 C++ 扩展还需要 C++17、CMake、Python 3 开发头文件及 pybind11。以下命令从新终端开始，已克隆时直接进入工作区。

```bash
git clone --single-branch --branch rgbd_cube_and_tower_free https://github.com/gracilaria-none/rc27-camera.git rgbd_cube_and_tower_free
cd rgbd_cube_and_tower_free
source /opt/ros/humble/setup.bash
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-select rgbd_cube_and_tower_free
source install/setup.bash
```

## 无设备演示

测试时选择空闲的 ROS 域，避免模拟话题进入实机系统。图形演示需要可用桌面。按 Ctrl+C 停止启动进程。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=synthetic
```

无相机时由 `source:=synthetic` 启动合成相机。窗口左侧显示彩色标注与深度图，右侧列出目标及按距离排序的矩阵。无桌面时追加 `dashboard:=false`，在同域终端运行 `ros2 topic echo /rgbd_cube_and_tower_free/object_matrix --once`。

| 输出 | 用途 |
|---|---|
| `/rgbd_cube_and_tower_free/detections` | 检测状态、逐目标信息和时间戳，JSON 格式 |
| `/rgbd_cube_and_tower_free/object_matrix` | 每行依次为类型码、中心距离（米）、水平角（默认弧度） |

停止合成相机后，已有驱动时选择 `source:=external`。安装 RealSense ROS 2 驱动且设备空闲时可选 `source:=realsense`。运行前核对图像话题、对齐方式、深度单位和内参。

[检测参数](src/rgbd_cube_and_tower_free/config/cube_and_tower.json) · [完整说明与离线性能验收](src/rgbd_cube_and_tower_free/README.md)

## 运行效果

以下为模拟数据录制的画面。Free 版在无地面参考的合成场景中识别蓝塔、红箱和双色箱。[查看原始截图](docs/demo/free.png)

![Free · 无地面参考的目标识别模拟运行](docs/demo/free.gif)

## 复测

在工作区根目录运行。测试使用合成数据或固定样例，硬件精度和持续运行稳定性仍需实测。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104 QT_QPA_PLATFORM=offscreen
colcon test --packages-select rgbd_cube_and_tower_free --return-code-on-test-failure
colcon test-result --verbose
```

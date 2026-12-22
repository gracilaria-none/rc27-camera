# grasp_detector · 真空吸盘抓取检测

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [验证记录](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/validation.md)

用腕部 RGB-D 图像和试提信号区分抓稳、空抓、掉落与证据不足。本分支是只含 [`grasp_detector`](src/grasp_detector) 的 ROS 2 Humble 工作区。

## 安装与构建

使用 Ubuntu 22.04 和 ROS 2 Humble。先安装 Git、colcon 并初始化 rosdep。以下命令从新终端开始，已克隆时直接进入工作区。

```bash
git clone --single-branch --branch grasp_detector https://github.com/gracilaria-none/rc27-camera.git grasp_detector
cd grasp_detector
source /opt/ros/humble/setup.bash
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-select grasp_detector
source install/setup.bash
```

## 无设备演示

测试时选择空闲的 ROS 域，避免模拟话题进入实机系统。图形演示需要可用桌面。按 Ctrl+C 停止启动进程。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch grasp_detector grasp.launch.py simulate:=true scenario:=cycle show_window:=true
```

启动后模拟器会循环切换场景。单独测试可将 `scenario:=cycle` 换成 `mixed`、`miss` 或 `drop`。无桌面时使用 `show_window:=false`。在同域终端执行 `ros2 topic echo /grasp/status` 可以读取状态。

| 状态 | 含义 |
|---|---|
| `GRASPED` | 试提后，目标颜色和近距离证据持续稳定 |
| `NOT_GRASPED` | 试提后目标仍在远处 |
| `DROPPED` | 此前已经抓稳，随后连续检测到远距证据 |
| `UNKNOWN` | 等待试提、数据过期或证据不足 |

[检测参数](src/grasp_detector/config/detector.yaml) · [试提信号、实机接入和标定步骤](docs/grasp_detector.md)

输出只用于辅助判断。使用实机前需标定目标区域、深度阈值和颜色范围，另行设置机械防坠保护。

## 运行效果

以下为模拟数据录制的画面。抓取成功 → 空抓 → 抓稳后掉落。[抓稳](docs/demo/grasp-mixed.png) · [空抓](docs/demo/grasp-miss.png) · [掉落](docs/demo/grasp-drop.png)

![真空吸盘抓取检测模拟运行](docs/demo/grasp.gif)

## 复测

在工作区根目录运行。测试使用合成数据或固定样例，硬件精度和持续运行稳定性仍需实测。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104 QT_QPA_PLATFORM=offscreen
colcon test --packages-select grasp_detector --return-code-on-test-failure
colcon test-result --verbose
```

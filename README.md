# rc27-camera · 分支目录

ROBOCON「女娲补天」机器人感知工作区，面向 **Ubuntu 22.04 / ROS 2 Humble**。`main` 只维护目录。每个交付分支的根目录都是可独立构建的工作区。

要联调相机、IMU 和地图，先取 [`2204_ws`](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws)。只需单个功能时，从下表进入对应分支。

## 目录

| 分支 | 类型 | 交付物 | 一句话效果 |
|---|---|---|---|
| [`2204_ws`](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) | 集成工作区 | Ubuntu 22.04 / ROS 2 Humble | 一次构建 9 个包，在 Docker 中用虚拟串口和合成图像跑完整联调。 |
| [`grasp_detector`](https://github.com/gracilaria-none/rc27-camera/tree/grasp_detector) | ROS 2 包（Python） | 真空吸盘抓取检测 | 用腕部 RGB-D 图像和试提信号区分抓稳、空抓、掉落与证据不足。 |
| [`imu_map`](https://github.com/gracilaria-none/rc27-camera/tree/imu_map) | ROS 2 包（Python） | FDILink 串口驱动 | 解析加速度、角速度和四元数，按有效姿态帧发布 `/imu/data_raw`。 |
| [`robocon_map`](https://github.com/gracilaria-none/rc27-camera/tree/robocon_map) | ROS 2 包（C++ / Python） | 场地定位与目标跟踪 | 将相机观测投影到场地，显示机器人位姿、路径和已确认目标。 |
| [`rgbd_cube_and_tower_free`](https://github.com/gracilaria-none/rc27-camera/tree/rgbd_cube_and_tower_free) | ROS 2 包（C++ / Python） | Free · 无地面参考的目标识别 | 根据目标自身几何形状识别单箱、叠放和塔，适合看不到地面的视角。 |
| [`rgbd_cube_and_tower_rt`](https://github.com/gracilaria-none/rc27-camera/tree/rgbd_cube_and_tower_rt) | ROS 2 包（C++ / Python） | RT · 移动相机目标识别 | 逐帧估计支撑面，识别单箱、叠放和塔，适合支撑面可见的移动相机。 |
| [`rgbd_cube_and_tower_arm`](https://github.com/gracilaria-none/rc27-camera/tree/rgbd_cube_and_tower_arm) | ROS 2 包（C++ / Python） | ARM · 四轴机械臂末端视觉 | 从关节反馈求取相机位姿，输出相对 J1 轴心的水平距离和底座方位角。 |
| [`rgbd_cube_and_tower_arm_fast`](https://github.com/gracilaria-none/rc27-camera/tree/rgbd_cube_and_tower_arm_fast) | ROS 2 包（C++ / Python） | ARM 视觉加速版 | 并行分割与分层拟合，输出沿用 ARM 话题和 J1 底座坐标约定。 |
| [`robocon_map_v4`](https://github.com/gracilaria-none/rc27-camera/tree/robocon_map_v4) | ROS 2 包（C++ / Python） | 地图 V4 | 融合 IMU、相机观测和抓取反馈，跟踪目标并判断建塔位置。 |
| [`grasp_detector_fast`](https://github.com/gracilaria-none/rc27-camera/tree/grasp_detector_fast) | ROS 2 包（C++ / Python） | 腕部抓取检测加速版 | 用 C++ 统计颜色与深度，保留试提、空抓和掉落判定。 |

## 各交付物的具体效果

### `2204_ws` · 九包集成

通过 Linux 虚拟串口送入 FDILink 数据，先后接入 Free、RT 的合成相机，检查地图是否确认红箱、双色箱和蓝塔，并验证 IMU 断流后进入 `lost`。抓取节点另用腕部相机模拟器测试。

[九包无设备验证](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md) 中，colcon 共报告 468 项检查，0 错误、0 失败、1 跳过，另有 15 项联调通过。尚未连接真实硬件。

### 三个加速版的实测结果

同机 Docker 回放中，ARM 提速 1.84 倍，地图 V4 相对 V3 无界面提速 1.12～1.16 倍，带界面提速 1.01～1.11 倍。抓取在标准模拟画面上提速 12.82 倍，加入噪声后为 5.50 倍。只有标准模拟抓取达到 10 倍。[查看场景、耗时和复测方法](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/fast_validation/README.md)。

ARM 和抓取沿用旧版话题。V4 默认使用 V3 话题。运行前请停止对应的旧节点，各独立分支首页均提供构建和模拟命令。

### `grasp_detector` · 抓取状态

试提后同时检查颜色和深度。连续帧稳定才输出 `GRASPED`。目标远离时，依据此前是否抓稳区分 `NOT_GRASPED` 和 `DROPPED`。数据不足时输出 `UNKNOWN`。

### `imu_map` · 串口输入

校验 FDILink 数据帧，合并最近一次加速度与当前姿态。无设备时可用固定样例检查分段输入、错误校验和恢复同步。串口波特率默认 921600。

### `robocon_map` · 场地地图

支持内置模拟和外部话题两种输入，跟踪场地坐标中的目标。定位依赖初始位姿，未接入外部校正时会累积漂移。窗口用于调试和观测，程序不控制底盘。

### `rgbd_cube_and_tower_free` 与 `rgbd_cube_and_tower_rt` · 两种深度识别方式

两版都输出检测 JSON、按距离排列的 N×3 矩阵和标注图。监控窗口可同时查看彩色图、伪彩深度图和检测结果。Free 依赖物体轮廓和尺寸。RT 利用当前帧的支撑面，地面可见区域不足时需检查检测状态。

### `rgbd_cube_and_tower_arm` · 四轴机械臂末端视觉

读取四轴关节反馈，结合连杆尺寸、相机外参和地面估计，将目标中心投影到底座坐标系。窗口同时显示相机斜距和 J1 水平距离。实机使用前须完成[机械臂标定](https://github.com/gracilaria-none/rc27-camera/blob/rgbd_cube_and_tower_arm/src/rgbd_cube_and_tower_arm/README.md)。默认配置未标定，关节节点只发布角度，不控制机械臂。

## 运行效果

展开查看 Docker 中录制的模拟画面。图像、串口输入和运动均由软件生成，实机表现还需单独验证。

<details>
<summary>真空吸盘抓取检测</summary>

抓取成功 → 空抓 → 抓稳后掉落。[抓稳](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/grasp_detector/docs/demo/grasp-mixed.png) · [空抓](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/grasp_detector/docs/demo/grasp-miss.png) · [掉落](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/grasp_detector/docs/demo/grasp-drop.png)

![真空吸盘抓取检测模拟运行](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/grasp_detector/docs/demo/grasp.gif)

</details>

<details>
<summary>场地定位与目标跟踪</summary>

从 R1 出发，沿青色虚线移动并记录 5 个目标。[查看原始截图](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/robocon_map/docs/demo/field.png)

![场地定位与目标跟踪模拟运行](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/robocon_map/docs/demo/field.gif)

</details>

<details>
<summary>Free · 无地面参考的目标识别</summary>

Free 版在无地面参考的合成场景中识别蓝塔、红箱和双色箱。[查看原始截图](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/rgbd_cube_and_tower_free/docs/demo/free.png)

![Free · 无地面参考的目标识别模拟运行](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/rgbd_cube_and_tower_free/docs/demo/free.gif)

</details>

<details>
<summary>RT · 移动相机目标识别</summary>

RT 版在带红蓝地面的合成场景中估计支撑面并识别三个目标。[查看原始截图](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/rgbd_cube_and_tower_rt/docs/demo/rt.png)

![RT · 移动相机目标识别模拟运行](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/rgbd_cube_and_tower_rt/docs/demo/rt.gif)

</details>

<details>
<summary>ARM · 四轴机械臂末端视觉</summary>

合成相机观察蓝塔、红箱和双色箱。右上显示相机斜距，右下按 J1 水平距离排序。[查看原始截图](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/rgbd_cube_and_tower_arm/docs/demo/arm.png)

![ARM 版标注、深度图和 J1 底座矩阵](https://raw.githubusercontent.com/gracilaria-none/rc27-camera/rgbd_cube_and_tower_arm/docs/demo/arm.gif)

</details>

## 取用与安装

### 用 Docker 运行完整工作区

安装 Docker 后，在能访问 Docker Hub 和 Ubuntu、ROS 软件源的环境中运行。测试容器关闭外部网络，无需相机、串口或桌面。

```bash
git clone --single-branch --branch 2204_ws https://github.com/gracilaria-none/rc27-camera.git 2204_ws
cd 2204_ws
./scripts/docker.sh
```

### 在原生 Humble 环境中运行单包

以 Free 版为例。先安装 ROS 2 Humble、colcon 并初始化 rosdep，使用未加载其他 ROS 版本的终端。其余分支的 README 也包含各自的安装和启动命令。

```bash
git clone --single-branch --branch rgbd_cube_and_tower_free https://github.com/gracilaria-none/rc27-camera.git rgbd_cube_and_tower_free
cd rgbd_cube_and_tower_free
source /opt/ros/humble/setup.bash
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-select rgbd_cube_and_tower_free
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=synthetic
```

## 维护约定

- `main` 仅保存本目录及 Git 忽略规则。新增交付分支时，同步更新目录和用法。
- 功能分支按 `src/<包名>` 放置代码，安装和测试命令从分支根目录运行。
- 需要组合运行时使用 `2204_ws`，保留各包原有许可证声明。各分支的后续改动需分别同步。

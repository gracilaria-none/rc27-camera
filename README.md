# 2204_ws · 机器人感知集成工作区

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [九包验证和性能报告](docs/fast_validation/README.md) · [历史验证记录](docs/validation.md)

面向 **Ubuntu 22.04 / ROS 2 Humble**。九个包共用一个 `src/`，可用 Docker 运行无设备测试，也可在原生桌面查看图形界面。

| 来源 | 功能包 | 用途 |
|---|---|---|
| catch_or_not | [grasp_detector](docs/grasp_detector.md) | 腕部相机判断试提成功、空抓或掉落 |
| imu_workspace | [imu_map](src/imu_map/imu_map/imu_map.py) | 解码 FDILink 串口数据，发布 `/imu/data_raw` |
| imu_workspace | [robocon_map](src/robocon_map/README.md) | IMU 定位、相机观测投影和目标跟踪 |
| depth_camera_workspace | [rgbd_cube_and_tower_free](src/rgbd_cube_and_tower_free/README.md) | 根据目标自身几何形状检测，无需看见地面 |
| depth_camera_workspace | [rgbd_cube_and_tower_rt](src/rgbd_cube_and_tower_rt/README.md) | 逐帧拟合支撑面，检测立方体、叠放和塔 |
| depth_camera_workspace | [rgbd_cube_and_tower_arm](src/rgbd_cube_and_tower_arm/README.md) | 四轴机械臂末端相机检测，输出相对 J1 的水平距离和底座方位角 |
| depth_camera_workspace | [rgbd_cube_and_tower_arm_fast](src/rgbd_cube_and_tower_arm_fast/README.md) | 并行分割与分层拟合，输出沿用 ARM 话题和 J1 底座坐标约定。 |
| imu_workspace | [robocon_map_v4](src/robocon_map_v4/README.md) | 融合 IMU、相机观测和抓取反馈，跟踪目标并判断建塔位置。 |
| catch_or_not | [grasp_detector_fast](src/grasp_detector_fast/README.md) | 用 C++ 统计颜色与深度，保留试提、空抓和掉落判定。 |

三组新旧版本的已测输出一致。ARM 平均提速 1.84 倍，地图 V4 无界面提速 1.12～1.16 倍，抓取标准模拟与带噪声场景分别提速 12.82 倍和 5.50 倍。只有标准模拟抓取达到 10 倍。详见[复测命令与逐场景结果](docs/fast_validation/README.md)。

## Docker 构建与无设备测试

新机器需要安装 Git 和 Docker，当前用户需有权访问 Docker。首次构建要下载 ROS 基础镜像及软件依赖。在任意空目录执行以下命令，已克隆时直接从最后一行开始。

```bash
git clone --single-branch --branch 2204_ws https://github.com/gracilaria-none/rc27-camera.git 2204_ws
cd 2204_ws
./scripts/docker.sh
```

[构建脚本](scripts/docker.sh) 使用 [Dockerfile](Dockerfile) 创建 `robocon-2204:humble`，然后在隔离网络内运行单元测试和 15 项跨进程联调。无需连接真实相机或串口。成功时退出码为 0，测试汇总显示 `0 errors, 0 failures`，联调输出 15 行 `PASS`。IMU 包的版权检查已标记为跳过。

已有镜像时可直接复测。修改源码后需重新执行构建脚本。

```bash
docker run --rm --init --network none --shm-size=512m robocon-2204:humble
docker run --rm --init --network none --shm-size=512m robocon-2204:humble ./scripts/test.sh performance
```

## 运行效果

展开查看模拟数据实录。抓取和深度相机使用合成图像，地图采用内置运动与观测模拟。串口联调通过 Linux 伪终端输入 FDILink 帧。

<details>
<summary>真空吸盘抓取检测</summary>

抓取成功 → 空抓 → 抓稳后掉落。[抓稳](docs/demo/grasp-mixed.png) · [空抓](docs/demo/grasp-miss.png) · [掉落](docs/demo/grasp-drop.png)

![真空吸盘抓取检测模拟运行](docs/demo/grasp.gif)

</details>

<details>
<summary>场地定位与目标跟踪</summary>

从 R1 出发，沿青色虚线移动并记录 5 个目标。[查看原始截图](docs/demo/field.png)

![场地定位与目标跟踪模拟运行](docs/demo/field.gif)

</details>

<details>
<summary>Free · 无地面参考的目标识别</summary>

Free 版在无地面参考的合成场景中识别蓝塔、红箱和双色箱。[查看原始截图](docs/demo/free.png)

![Free · 无地面参考的目标识别模拟运行](docs/demo/free.gif)

</details>

<details>
<summary>RT · 移动相机目标识别</summary>

RT 版在带红蓝地面的合成场景中估计支撑面并识别三个目标。[查看原始截图](docs/demo/rt.png)

![RT · 移动相机目标识别模拟运行](docs/demo/rt.gif)

</details>

<details>
<summary>ARM · 四轴机械臂末端视觉</summary>

合成相机观察蓝塔、红箱和双色箱。右上显示相机斜距，右下按 J1 水平距离排序。[查看原始截图](docs/demo/arm.png)

![ARM 版标注、深度图和 J1 底座矩阵](docs/demo/arm.gif)

</details>

## 原生 Ubuntu 22.04 部署

在已安装 ROS 2 Humble、colcon 和 rosdep 的干净终端中执行。若 rosdep 尚未初始化，先执行一次 `sudo rosdep init`。避免混用其他 ROS 发行版、虚拟环境和不同版本的 OpenCV。

```bash
source /opt/ros/humble/setup.bash
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev libsimdjson-dev qtbase5-dev
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble --skip-keys="libsimdjson-dev qtbase5-dev" -y
./scripts/build.sh
source install/setup.bash
./scripts/test.sh
```

后续每个原生终端都要在工作区根目录加载 `/opt/ros/humble/setup.bash` 和 `install/setup.bash`。内存较小时可用 `COLCON_WORKERS=1 CMAKE_BUILD_PARALLEL_LEVEL=1 ./scripts/build.sh` 串行编译。

## 无设备演示

在已加载工作区的终端中，每次选择一个场景。使用独立空闲域，避免模拟话题进入机器人系统。只有原生图形桌面才需要打开窗口。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104

# 抓稳后掉落，约 2.5 秒时目标消失
ros2 launch grasp_detector grasp.launch.py simulate:=true scenario:=drop show_window:=false

# 地图使用内置运动和观测模拟，无需串口
ros2 launch robocon_map field.launch.py mode:=sim gui:=false

# 深度相机的三个独立实现
ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=synthetic dashboard:=false
ros2 launch rgbd_cube_and_tower_rt cube_and_tower.launch.py source:=synthetic dashboard:=false
ros2 launch rgbd_cube_and_tower_arm cube_and_tower.launch.py source:=synthetic dashboard:=false

# 三个新增包，每次单独运行一个，先停止同名节点
ros2 launch rgbd_cube_and_tower_arm_fast cube_and_tower.launch.py source:=synthetic dashboard:=false
ros2 launch robocon_map_v4 field.launch.py mode:=sim gui:=false
ros2 launch grasp_detector_fast grasp.launch.py simulate:=true scenario:=drop
```

ARM 和抓取加速版沿用原版话题。V4 默认使用 `/robocon_map_v3`，可在同域发送 `ros2 topic pub --once /robocon_map_v3/start std_msgs/msg/Bool '{data: true}'` 启动。

原生环境可另开同域终端查看 `/grasp/status`、`/robocon_map/state` 或检测器前缀下的 `detections`。地图默认待机，在同域发送 `ros2 topic pub --once /robocon_map/start std_msgs/msg/Bool '{data: true}'` 启动。无设备联调脚本另用虚拟串口和真实节点走完整的传感器接口。

### 四轴机械臂版本

ARM 的模拟源提供同步相机位姿。在桌面运行时去掉 `dashboard:=false` 可同时查看相机斜距和 J1 水平距离。接入设备前，按实测数据填写 [arm.json](src/rgbd_cube_and_tower_arm/config/arm.json) 的尺寸、零位和相机外参。默认关节节点仅输出角度。

ARM 的 `object_matrix` 使用底座系，不能直接代入地图的相机系矩阵接口。地图默认输入仍为 Free。详见 [ARM 坐标约定](src/rgbd_cube_and_tower_arm/README.md)。

## 接入硬件

在原生 Humble 环境中，使用与驱动一致的域和发现设置，先退出所有模拟程序。下面的命令按需在不同终端执行。测试容器未安装 RealSense 驱动，也没有 USB 透传。

1. **IMU**。检查串口权限和实际设备路径。默认 FDILink、921600 波特、8N1。执行 `ros2 run imu_map imu_map --ros-args -p port:=/dev/ttyUSB0 -p baud:=921600`。用 `ros2 topic hz /imu/data_raw` 检查频率，静止时核对重力方向、四元数和安装角。串口驱动按解析时间打戳。
2. **深度相机**。先确认驱动已发布彩色图、对齐到彩色坐标的深度图和内参。已有驱动时运行 `ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=external dashboard:=false`。若已安装 `realsense2_camera` 且没有运行驱动，可改用 `source:=realsense`。四个深度检测包默认订阅 `/camera/camera/` 下的话题。
3. **地图**。按实测值修改 [system.yaml](src/robocon_map/config/system.yaml) 和 [field.yaml](src/robocon_map/config/field.yaml)。默认读 Free 的检测结果，使用 RT 时把 `camera_prefix` 改为 `/rgbd_cube_and_tower_rt`。运行 `ros2 launch robocon_map field.launch.py mode:=live gui:=false config:="$PWD/src/robocon_map/config/system.yaml" field:="$PWD/src/robocon_map/config/field.yaml"`。启动前保持静止至少 0.8 秒。固定相机标定并锁定后才能发送 `/robocon_map/camera_ready`，移动机械臂需要同步外参，详见[地图说明](src/robocon_map/README.md)。
4. **腕部抓取**。按照实际相机话题修改 [detector.yaml](src/grasp_detector/config/detector.yaml)，该包默认前缀为 `/camera/`。运行 `ros2 launch grasp_detector grasp.launch.py config:="$PWD/src/grasp_detector/config/detector.yaml"`。试提前由控制程序发送 `/grasp/lifted=false`，试提完成后发送 true。按实测样本标定距离、ROI 和 HSV，详见[抓取说明](docs/grasp_detector.md)。

尚未验证真机精度、相机对齐、串口时延和定位漂移。请先用实物做静态、运动和断流检查。抓取判断只提供视觉证据，不能替代防坠保护。

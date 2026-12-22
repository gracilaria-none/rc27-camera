# imu_map · FDILink 串口驱动

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [验证记录](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/validation.md)

解析加速度、角速度和四元数，按有效姿态帧发布 `/imu/data_raw`。本分支是只含 [`imu_map`](src/imu_map) 的 ROS 2 Humble 工作区。

## 安装与构建

使用 Ubuntu 22.04 和 ROS 2 Humble。先安装 Git、colcon 并初始化 rosdep。以下命令从新终端开始，已克隆时直接进入工作区。

```bash
git clone --single-branch --branch imu_map https://github.com/gracilaria-none/rc27-camera.git imu_map
cd imu_map
source /opt/ros/humble/setup.bash
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-select imu_map
source install/setup.bash
```

## 无设备测试

测试时选择空闲的 ROS 域，避免模拟话题进入实机系统。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
python3 -m pytest -q src/imu_map/test/test_fdilink.py
```

测试使用固定样例字节和模拟串口，验证分段输入、帧校验、丢弃坏帧和重新同步。要跑虚拟串口到地图的整条链路，请使用 [集成分支](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) 的 Docker 测试。

## 接入设备

先停止模拟程序。在能读取串口的终端中加载工作区，并按实际设备路径和波特率调整参数。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run imu_map imu_map --ros-args -p port:=/dev/ttyUSB0 -p baud:=921600
```

另开同域终端，加载 ROS 环境后执行 `ros2 topic echo /imu/data_raw --once` 或 `ros2 topic hz /imu/data_raw`。需要排查串口时，先停掉驱动，再用 [串口探测脚本](tools/imu_probe.py) 检查候选波特率和帧头。

| 参数 | 默认值 | 用途 |
|---|---|---|
| `port` | `/dev/ttyUSB0` | 串口设备 |
| `baud` | `921600` | 通信速率，8N1 |
| `frame_id` | `imu_link` | 消息坐标系 |
| `topic` | `imu/data_raw` | 发布 `sensor_msgs/msg/Imu` 的相对话题名 |

[驱动](src/imu_map/imu_map/imu_map.py) 解析 `0x40` 加速度帧和 `0x41` 姿态帧。收到第一份有效加速度后，每个有效姿态帧触发一次发布，时间戳取自节点时钟。设备坐标系原样保留，上车前需核对重力方向、角速度符号和安装角。

## 复测

在工作区根目录运行。测试使用合成数据或固定样例，硬件精度和持续运行稳定性仍需实测。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104 QT_QPA_PLATFORM=offscreen
colcon test --packages-select imu_map --return-code-on-test-failure
colcon test-result --verbose
```

IMU 模板中的版权头检查标记为跳过。

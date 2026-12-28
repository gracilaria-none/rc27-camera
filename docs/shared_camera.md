# ARM 和抓取检测共用一台 RGB-D 相机

Ubuntu 22.04 / ROS 2 Humble 下同时构建并加载 `rgbd_cube_and_tower_arm_fast` 和 `grasp_detector_fast`。只运行一次[联合启动文件](../src/rgbd_cube_and_tower_arm_fast/launch/shared_camera.launch.py)。两个检测节点各自订阅同一对彩色图和对齐深度图。无需转发图像，也无需另开抓取模拟器。

## 已有相机驱动或 rosbag

在已加载工作空间的终端执行以下命令。默认的 `external` 模式不启动驱动。

```bash
ros2 launch rgbd_cube_and_tower_arm_fast shared_camera.launch.py source:=external
```

| 默认输入 | 类型 | 订阅者 |
| --- | --- | --- |
| `/camera/camera/color/image_raw` | Image，RGB8 或 BGR8 | ARM、抓取 |
| `/camera/camera/aligned_depth_to_color/image_raw` | Image，16UC1 毫米或 32FC1 米 | ARM、抓取 |
| `/camera/camera/color/camera_info` | CameraInfo | ARM |
| `/grasp/lifted` | std_msgs/Bool，控制器提供试提状态 | 抓取 |

彩色图与深度图须像素对齐、尺寸相同，时间戳与节点使用同一时钟。回放旧数据时，播放端发布 `/clock` 并给联合启动命令追加 `use_sim_time:=true`。抓取检测在试提信号为真后才确认抓取，缺少信号时查看 `/grasp/reason`。不要根据相机距离自动生成实机试提信号。

如需启动一台 RealSense 相机，在已安装 `realsense2_camera` 且能访问 USB 的环境中改用以下命令。它会启动一个驱动并启用同步和深度对齐。已有驱动时继续用 `external`。

```bash
ros2 launch rgbd_cube_and_tower_arm_fast shared_camera.launch.py source:=realsense
```

## 配置和检查

- `config:=/绝对路径/camera.json` 指向 [ARM 配置](../src/rgbd_cube_and_tower_arm_fast/config/cube_and_tower.json)。联合启动时两节点统一使用其中的 `color_topic`、`depth_topic`、`depth_scale` 和 `reliable_input`。相机命名空间不同还要修改 `camera_info_topic`。深度比例为 0 时按编码换算，非零值为每个原始单位对应的米数。默认 Best Effort 可接收两种可靠性级别的发布者。
- `grasp_config:=/绝对路径/detector.yaml` 指向[抓取配置](../src/grasp_detector_fast/config/detector.yaml)，保留独立的试提话题、ROI 和判定阈值。默认近距区间 0.10–0.22 米仅供演示，实机需确认相机近距能力和抓取视野，按安装位置标定。ARM 基座坐标还依赖[机械臂标定](../src/rgbd_cube_and_tower_arm_fast/config/arm.json)和关节反馈。
- ARM 与抓取保留各自的配对容差（12 ms 和 40 ms）及过期帧处理。共享输入不保证在高负载下逐帧同步输出。联合启动默认关闭窗口，可追加 `dashboard:=true show_window:=true`。关节反馈节点可用 `arm:=false` 关闭。
- 用以下命令检查实机默认话题。关闭窗口且没有其他查看器时，两个图像话题应各有一个发布者、两个检测订阅者。结果分别在 `/rgbd_cube_and_tower_arm/detections` 和 `/grasp/status`。

```bash
ros2 topic info /camera/camera/color/image_raw --verbose
ros2 topic info /camera/camera/aligned_depth_to_color/image_raw --verbose
ros2 topic echo /grasp/status
```

## Docker 无设备验证

在仓库根目录构建并运行隔离测试。镜像不含 RealSense 驱动。

```bash
docker build -t robocon-2204:humble-shared .
docker run --rm --init --network none --shm-size=512m \
  -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=165 \
  robocon-2204:humble-shared python3 tools/check_shared_camera.py --frames 240
```

测试先用一个 Best Effort 发布者在实机话题上模拟 BGR8 和 32FC1，再启动一个 Reliable 合成相机发布 640×480 RGB8 和 16UC1。测试检查发布者与订阅者、场景识别、抓取后掉落、节点退出，并比较 ARM 检测结果与抓取调试图的原始时间戳。延迟从合成图像打时间戳算到测试节点收到输出，未包含真实相机曝光和 USB 传输。

持续运行模拟场景可使用以下命令，按 Ctrl+C 退出。

```bash
docker run --rm -it --init --network none --shm-size=512m \
  robocon-2204:humble-shared ros2 launch rgbd_cube_and_tower_arm_fast \
  shared_camera.launch.py source:=synthetic
```

合成相机在 `/rgbd_cube_and_tower_arm/sim/` 下发布图像、内参和模拟试提信号。近距方块遮挡远景时，ARM 可暂时看不到地面和远处目标。方块离开后远景恢复，抓取状态由 `GRASPED` 转为 `DROPPED`。模拟与实机使用相同的结果话题，请保持 ROS 域隔离。

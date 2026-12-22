# robocon_map · 女娲补天场地地图

ROS 2 Humble。C++17 / Eigen 负责惯性推算、投影和跟踪，rclpy 负责接口，PyQt5 窗口独立运行。仅用于观测、调试和粗定位，程序不发底盘、机械臂或其他执行器指令。模拟与实机请用不同的 ROS_DOMAIN_ID，避免同名话题混入机器人系统。

## 无设备演示

在工作区根目录执行

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select robocon_map
source install/setup.bash
export ROS_DOMAIN_ID=104
export ROS_LOCALHOST_ONLY=1
ros2 launch robocon_map field.launch.py
```

1. 选择 R1、R2、B1 或 B2，点「启动定位」。窗口显示模拟 IMU 静止就绪后开始写图。R3/B3 供 L1 重试演练。
2. 点「前进 0.5 m」「右转 45°」，观察机器人的移动与同一目标的坐标。示例场景按起点生成，支持原地旋转与直行，无碰撞约束。演示用解析轨迹生成理想 IMU 和相机观测，经过正式的解析、积分、投影和关联流程。模拟不包含真实传感器误差。
3. 暂停后保持原位可恢复。搬动后应选择重试位置再点「重试定位」，此时重置位姿并保留已确认物体，降低历史可信度。「重置全场」清空地图回到待机。「清除轨迹」仅清空轨迹。关闭窗口不停止节点，在启动终端按 Ctrl+C 退出。
4. 可选启动参数包括 source:=matrix、start:=B1、gui:=false。单独打开窗口用 ros2 run robocon_map dashboard。需要 Python 3、NumPy、PyYAML、PyQt5、Eigen3、pybind11_vendor 和 ROS 2 Humble 的常规构建工具。

## 实机接入

另开终端并使用与实际驱动一致的 ROS 域。此包不会自行启动串口或相机。确保只有一个 IMU 驱动和一个识别节点运行。先检查安装和标定，再做静止、已知距离平移、90° 转向和重复观测对照试验。

```bash
# 在克隆的工作区根目录执行
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robocon_map field.launch.py mode:=live start:=R1
```

- 在 config/field.yaml 中填写实际底盘中心和车头方向。原点在场地西南内角，东为 +X，北为 +Y，向上为 +Z。角度从 +X 逆时针计。底图按[国内赛 V3 附录 3](https://robocon.org.cn/sys-nd/136.html)绘制，现场有制造公差。起点只给先验，按按钮不能测出摆放偏差。R3/B3 仅在规则允许时使用。启动须遵守比赛授权，机械安全与急停由原控制系统负责。
- config/system.yaml 的外参均为示例。先确认 IMU 方向、姿态四元数的参考系、加速度正负号和单位。输入需为同一右手系的机体到世界旋转，若设备是 NED，须先转换为统一的 Z 向上约定。imu_to_base_rpy_deg 表示 IMU 到底盘的固定安装旋转，accel_sign 只更改加速度符号。启动时应在水平面静止至少 0.8 s。连续收到有效数据后通过按钮触发，提前触发会在满足静止条件时初始化，搬运期间请勿触发。
- 固定观测姿态 arm:=fixed 默认关闭实机写图。将实测光心偏移 camera_xyz 和 camera_rpy_deg 写入配置。光学点先从右、下、前转换到前、左、上，再施加 Rz Ry Rx 安装旋转和平移。机械臂锁定后可发 camera_ready=true，离开姿态前发 false；只有始终锁定的测试才设置 fixed_camera_ready 为 true。
- 运动中的相机用 arm:=dynamic。由外部正运动学和手眼标定程序提供时间戳对齐的 base_link 到 camera_link 位姿，原点为光心，轴为前左上。取缓存中距图像最近且相差不超过 40 ms 的样本，缺失则跳过。暂不直接处理原始电机角度。
- 可传 config:=/绝对路径/system.yaml 和 field:=/绝对路径/field.yaml。实机默认接 /imu/data_raw 与 /rgbd_cube_and_tower_free/detections。RT 版本修改 camera_prefix 即可。推荐带时间戳、frame_id 和 objects[].centroid 的 JSON。相机与 IMU 必须共用时间基准，当前 IMU 驱动用解析时间打戳，仍需测量时延。三维检测按时间插值，最多允许向后取最近姿态 25 ms，超过 max_age 的观测会丢弃。
- source:=matrix 订阅同前缀的 object_matrix，格式为 N×3 类型码、斜距、角度，默认右为零、向前为正、弧度。按 matrix_height_delta_m 估算水平距离。无时间戳，取当前 IMU 位姿，只适合近似水平、已知高度差的慢速粗定位。多层目标、相机俯仰和臂运动时优先使用 detections。

## ROS 接口

以下名称均以 /robocon_map/ 为前缀。所有 String 数据用 UTF-8，结构化数据用 JSON。

| 名称 | 类型 | 用途 |
|---|---|---|
| start | std_msgs/Bool | true 在待机时触发初始化 |
| command | std_msgs/String | start、pause、resume、select R1、retry、reset、clear。模拟另支持 forward、left、right |
| camera_ready | std_msgs/Bool | 固定观测姿态有效开关，状态保持至下次更新 |
| camera_mount | geometry_msgs/TransformStamped | 动态相机位姿，父 base_link，子 camera_link |
| stationary | std_msgs/Bool | 实机可靠停车信号，停车时以 10 Hz 以上持续发 true，运动前发 false；150 ms 失效 |
| correction | geometry_msgs/PoseStamped | 选用对齐到本场地 map 的底盘米制位姿，校正当前位姿和航向，保留原有速度大小。历史目标不会整体变换 |
| yolo_2d | std_msgs/String | 可选的 objects 列表，仅统计数量，不凭像素生成地图点 |
| robot_pose | geometry_msgs/PoseStamped | 运行时发布的底盘平面位姿，frame_id 为 map |
| objects | std_msgs/String | mode、valid、drift_warning、stamp、frame_id 和已确认目标列表 |
| state | std_msgs/String | 约 10 Hz 的完整界面状态，pose 为 x,y,z,yaw(rad),vx,vy，含待确认物体和轨迹 |

无窗口时可从同一 ROS 域触发并查看结果

```bash
ros2 topic pub --once /robocon_map/start std_msgs/msg/Bool '{data: true}'
ros2 topic echo /robocon_map/objects --once
```

目标含 id、code、x/y/z（米）、confidence、age（秒）、hits、confirmed。类型码 0 未知，1 红箱，2 蓝箱，3 双色塔顶，20–23 蓝红、红蓝、蓝蓝、红红（下到上），24/25 红塔/蓝塔。地图使用识别器给出的中心，未推断各层实际落点或判分。默认关联半径 14 cm，3 次匹配确认，候选间隔超过 0.6 s 淘汰。已确认目标保留到重置，历史分数衰减。遮挡、物体移动、相邻目标、层级变化可能导致重复或错误关联。最多 256 条记录。置信度为观测分数，不能解释为厘米精度。下游应同时检查时间、模式、漂移和有效性。

## 限制与验证

没有位移参考时，IMU 双积分无法保证全程精度。机体高度按启动区或外部校正值保持，不会自动识别上下坡。默认 5 秒无绝对校正就提示可能漂移，提示不会纠正误差。断流超过 150 ms 进入 lost，停止写图，重新摆放后重试。实机自动零速更新默认关闭，若启用 zupt 则匀速运动可能误判为停车。地图不替代导航、避障或抓取的实时反馈。

```bash
colcon test --packages-select robocon_map
colcon test-result --test-result-base build/robocon_map/test_results --verbose
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104 python3 src/robocon_map/test/check_launch.py
```

最后一项需选空闲 ROS 域，自动拉起并退出模拟与合成实机接口测试，Qt 使用离屏模式，不连接硬件。

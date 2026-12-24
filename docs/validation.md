# Ubuntu 22.04 无设备验证

[返回集成工作区](../README.md) · [分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main)

## 2026-12-24 发布复测

本次在集成分支从 [Dockerfile](../Dockerfile) 构建镜像，使用 Ubuntu 22.04、ROS 2 Humble 和 Python 3.10。镜像内对六个包执行 `colcon test`。运行时关闭外部网络，分配 512 MiB 共享内存，不映射硬件。

| 包 | pytest 通过 | 跳过 | 内容 |
|---|---:|---:|---|
| grasp_detector | 55 | 0 | 颜色和距离判定、同步、超时、切换及重播模拟场景 |
| imu_map | 7 | 1 | 固定样例帧、分段输入、校验错误、重新同步和代码风格 |
| robocon_map | 6 | 0 | 姿态积分、插值、校正、地图关联和状态转换 |
| rgbd_cube_and_tower_free | 64 | 0 | 几何与颜色、斜视多目标、空心轮廓排除、消息接口和窗口 |
| rgbd_cube_and_tower_rt | 36 | 0 | 支撑面和目标检测、消息接口、队列和窗口 |
| rgbd_cube_and_tower_arm | 70 | 0 | 四轴关节反馈、相机位姿、J1 地面投影、几何检测及窗口 |
| **合计** | **238** | **1** | **0 失败，0 错误** |

colcon 还统计 4 个 CTest 测试入口，因此其汇总为 243 项。唯一跳过项是原 IMU 模板的版权头检查，源码未声明相应版权。原有 flake8 插件发出两条旧接口弃用警告。

## 跨进程联调

[传感器联调](../tools/check_pipeline.py)和[地图启动测试](../src/robocon_map/test/check_launch.py)共 7 项通过。

| 场景 | 验证结果 |
|---|---|
| 腕部相机 | 试提确认 `GRASPED`，目标离开后进入 `DROPPED` |
| 虚拟串口 + Free | 收到 IMU 数据，确认类型码 1、3、25，断流后进入 `lost` |
| 虚拟串口 + RT | 收到 IMU 数据，确认类型码 1、3、25，断流后进入 `lost` |
| 地图内置模拟 | JSON、矩阵两种输入各通过一次 |
| 地图实机接口接收合成消息 | JSON、矩阵两种输入各通过一次 |

## ARM 无设备验证

集成镜像使用 Ubuntu 22.04.5、ROS 2 Humble、Python 3.10.12 和 OpenCV 4.5.4。ARM 另在空白工作区独立构建，70 项 pytest 用例全部通过。默认未标定配置仅发布有序关节角。临时填入模拟尺寸和外参后，关节节点发布的光心坐标为 (−0.02, 0.56, 0.18) m，与预期一致，时间戳沿用关节反馈。模拟参数没有写入发布配置。

| ARM 测试 | 结果 |
|---|---|
| 单帧检测基准 | 120/120 帧类别和数量正确，耗时 P95 为 9.08 ms，最大相机测距误差 8.4 mm |
| 无窗口流测试 | 30.01 Hz，图像打戳至 JSON 订阅 P95 为 20.55 ms，标注和标记匹配 300/300 |
| Qt 离屏流测试 | 30.00 Hz，图像打戳至 JSON 订阅 P95 为 21.27 ms，标注和标记匹配 300/300 |

两次流测试均检查 `sim_base` 坐标系、J1 水平距离、方位角和矩阵排序。合成相机直接提供同步位姿，关节反馈采用单独的模拟消息验证。仍需测量真实连杆、标定光心外参并检查相机与关节的时钟同步。

[运行实录](demo/arm.gif) · [ARM 说明与复测命令](../src/rgbd_cube_and_tower_arm/README.md)

## 2026-12-21 Free 与 RT 合成场景性能记录

以下为相同算法在 x86_64 Docker 环境中的一轮测试。速度随 CPU、负载和 DDS 配置变化，未计入真实相机曝光、USB 传输和深度配准时间。

| 640×480 合成场景 | 类别及数量匹配 | 检测耗时 P95 | 最大距离误差 |
|---|---:|---:|---:|
| Free，无地面 | 120/120 | 3.40 ms | 7.9 mm |
| Free，有地面 | 120/120 | 3.46 ms | 7.6 mm |
| RT | 120/120 | 9.72 ms | 8.4 mm |

合成画面含 2 mm 标准差的深度噪声和 1% 空洞。单帧基准检查类别及数量、最大距离误差不超过 5 cm、检测 P95 小于 33.33 ms。

| ROS 输出流 | 频率 | 图像打戳至 JSON 订阅 P95 | 标注图及标记时间戳匹配 |
|---|---:|---:|---:|
| Free，无窗口 | 30.01 Hz | 16.21 ms | 180/180 |
| RT，无窗口 | 30.01 Hz | 21.45 ms | 180/180 |
| Free，Qt 离屏 | 29.98 Hz | 22.72 ms | 90/90 |
| RT，Qt 离屏 | 30.03 Hz | 21.27 ms | 90/90 |

## Docker 复测

从工作区根目录执行。复用已构建的镜像可跳过第一行。默认命令执行单元测试和跨进程联调，性能门槛及离屏窗口另行检查。

```bash
docker build --no-cache --progress=plain -t robocon-2204:humble .
docker run --rm --init --network none --shm-size=512m robocon-2204:humble
docker run --rm --init --network none --shm-size=512m robocon-2204:humble ./scripts/test.sh performance
docker run --rm --init --network none --shm-size=512m \
  -e QT_QPA_PLATFORM=offscreen -e ROS_DOMAIN_ID=104 robocon-2204:humble bash -ec '
    for p in rgbd_cube_and_tower_free rgbd_cube_and_tower_rt rgbd_cube_and_tower_arm; do
      python3 "src/$p/test/check_stream.py" --frames 90 --dashboard
    done'
```

## 尚需验证

接入设备后需检查 IMU 安装方向和串口稳定性、相机驱动及深度对齐、机械臂外参、抓取阈值、动态误差与长期定位漂移。合成场景结果无法推断实际比赛场地的精度或抓取可靠性。

# 抓取检测加速版

Ubuntu 22.04 / ROS 2 Humble。保留 grasp_detector 节点名、参数和 /grasp 话题，启动前请停止原版。

与 ARM 共用一台已启动的相机时，构建两个 Fast 包后运行
`ros2 launch rgbd_cube_and_tower_arm_fast shared_camera.launch.py source:=external`。
默认相机命名空间为 `/camera/camera`，控制器仍需发布 `/grasp/lifted`。
见[共享相机配置与无设备测试](../../docs/shared_camera.md)。

仅测试抓取节点时可单独启动模拟器。

```bash
ros2 launch grasp_detector_fast grasp.launch.py simulate:=true scenario:=drop
```

原状态机按原帧数确认抓取与掉落。C++ 在原 ROI 上处理每个像素，颜色转换使用 OpenCV。
毫米深度采用精确直方图中位数，浮点深度保留有效值并选择中位数。均匀区域先逐字节验证，
不跨帧缓存结果。支持有行填充的相机数据、16UC1 和 32FC1。

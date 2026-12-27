# robocon_map_v4

Ubuntu 22.04 / ROS 2 Humble。需要 libsimdjson-dev、qtbase5-dev、Eigen、pybind11 和 PyQt5。
默认沿用 V3 节点名和话题，启动前请停止旧节点。可用 map_node:=robocon_map_v4 更改命名空间。
保留原来的相机前缀，连接 ARM 时传 camera_prefix:=/rgbd_cube_and_tower_arm。

```bash
ros2 launch robocon_map_v4 field.launch.py mode:=sim gui:=false
```

地图判断、机械臂变换、抓取确认和丢失保护均沿用 V3 配置。bench/replay.py 支持 v3 / v4，
回放包括时间戳、IMU、观测和消息生成，传 --gui 可额外测量界面。运行时设置 ROS_LOCALHOST_ONLY=1 和独立非零 ROS_DOMAIN_ID。

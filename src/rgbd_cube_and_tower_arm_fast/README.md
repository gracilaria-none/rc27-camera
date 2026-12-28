# ARM 全分辨率加速版

Ubuntu 22.04 / ROS 2 Humble。保留原节点名称、话题和配置，不能与原版同时向同一组话题发布。

与 `grasp_detector_fast` 共用一台已启动的相机时，构建两个 Fast 包后运行
`ros2 launch rgbd_cube_and_tower_arm_fast shared_camera.launch.py source:=external`。
无设备时改用 `source:=synthetic`。见[共享相机配置与测试](../../docs/shared_camera.md)。

单独运行 ARM 检测和基准测试

```bash
ros2 launch rgbd_cube_and_tower_arm_fast cube_and_tower.launch.py source:=synthetic dashboard:=false
ros2 run rgbd_cube_and_tower_arm_fast benchmark --frames 120 --compare
```

对比选项需要同时构建原 ARM 包。RANSAC 保留随机序列和采样顺序，按连续数组并行计分。
投影和断层检查按行并行，连通域只扫描包含全部前景的矩形。各层独立拟合后按原顺序合并。
无实机时仅验证模拟输入。实机前按机械臂标定值检查 config/arm.json。

# rgbd_cube_and_tower_arm · 四轴机械臂末端视觉

[分支目录](https://github.com/gracilaria-none/rc27-camera/tree/main) · [完整工作区](https://github.com/gracilaria-none/rc27-camera/tree/2204_ws) · [无设备验证记录](https://github.com/gracilaria-none/rc27-camera/blob/2204_ws/docs/validation.md)

本分支只含 [ARM 功能包](src/rgbd_cube_and_tower_arm)。使用 **Ubuntu 22.04 / ROS 2 Humble**，从腕部 RGB-D 画面识别单箱、叠放和塔，结合关节反馈求取目标相对 J1 轴心的水平距离和方位角。节点只读取关节反馈，不发送运动指令。

## 安装与构建

在安装了 Git、ROS 2 Humble 和 colcon 的终端中执行。首次使用 rosdep 时先运行 `sudo rosdep init`。

```bash
git clone --single-branch --branch rgbd_cube_and_tower_arm https://github.com/gracilaria-none/rc27-camera.git rgbd_cube_and_tower_arm
cd rgbd_cube_and_tower_arm
source /opt/ros/humble/setup.bash
sudo apt-get install -y build-essential cmake python3-dev pybind11-dev
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-select rgbd_cube_and_tower_arm
source install/setup.bash
```

## 无设备演示

使用空闲的 ROS 域。无桌面时在启动命令后追加 `dashboard:=false`，按 Ctrl+C 退出。模拟模式直接提供同步相机位姿，以 `sim_base` 为参考系，无需连接相机或关节驱动。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104
ros2 launch rgbd_cube_and_tower_arm cube_and_tower.launch.py source:=synthetic
```

## 运行效果

左侧显示彩色标注和深度图。右上表格显示相机斜距，右下矩阵显示 J1 水平距离和底座方位角。两者的参考系不同。[查看原始截图](docs/demo/arm.png)

![Ubuntu 22.04 容器中的 ARM 模拟运行](docs/demo/arm.gif)

## 话题与实机标定

| 话题 | 内容 |
|---|---|
| `/joint_states` | 四轴关节反馈，单位为弧度 |
| `/rgbd_cube_and_tower_arm/joint_angles` | 按 J1 至 J4 排序的关节角 |
| `/rgbd_cube_and_tower_arm/camera_transform` | 相机光学系到机械臂底座系的变换 |
| `/rgbd_cube_and_tower_arm/detections` | 相机坐标系下的目标、时间戳与投影状态 |
| `/rgbd_cube_and_tower_arm/object_matrix` | 按水平距离升序排列的类型码、距离（米）、方位角（默认弧度） |

接入设备前，停止模拟节点，在新终端加载同一工作区和驱动环境。按实测值填写 [arm.json](src/rgbd_cube_and_tower_arm/config/arm.json) 的连杆尺寸、零位与相机外参。默认配置保留空值，此时关节节点只发布角度。下游应先检查 `stats.matrix_status` 是否为 `ok`。ARM 矩阵以 J1 为基准，不能按相机坐标系的矩阵直接解读。

[完整说明与坐标约定](src/rgbd_cube_and_tower_arm/README.md) · [视觉配置](src/rgbd_cube_and_tower_arm/config/cube_and_tower.json)

## 复测

以下命令需要先完成构建。流测试会自行启动和关闭合成相机，任选空闲域，并先退出上面的演示。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=104 QT_QPA_PLATFORM=offscreen
colcon test --packages-select rgbd_cube_and_tower_arm --return-code-on-test-failure
colcon test-result --verbose
ros2 run rgbd_cube_and_tower_arm benchmark --frames 120 --check
python3 src/rgbd_cube_and_tower_arm/test/check_stream.py --frames 300
python3 src/rgbd_cube_and_tower_arm/test/check_stream.py --frames 300 --dashboard
```

无设备测试覆盖模拟关节反馈、相机变换和 J1 投影。还需用实际机械臂、相机和标定数据检查同步误差与测量精度。

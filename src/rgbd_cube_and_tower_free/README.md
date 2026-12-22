# rgbd_cube_and_tower_free

ROS 2 Humble 独立 RGB-D 立方体与塔检测包。无需地面、预先标定相机高度、历史帧或 IMU。
Python 节点和 C++ 扩展 `_rgbd_free_geometry` 均由本包构建，不需要其他立方体检测包。

## 构建与启动

在工作区根目录执行，需安装 ROS 2、colcon、OpenCV、NumPy、pybind11 及 package.xml 所列依赖。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select rgbd_cube_and_tower_free
source install/setup.bash
ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=synthetic
```

模拟源默认无地面，循环发布带深度噪声与空洞的三目标场景。改用真实输入时，停止模拟源，选择：

- `source:=external`（默认）：已有彩色图、对齐至彩色坐标的深度图和 CameraInfo。回放时可加 `use_sim_time:=true`。
- `source:=realsense`：额外需要 realsense2_camera，自动开启彩深对齐。

配置见 `config/cube_and_tower.json`，支持 `config:=/绝对路径/配置.json` 覆盖部分字段。
默认输入为 `/camera/camera/color/image_raw`、`/camera/camera/aligned_depth_to_color/image_raw`、
`/camera/camera/color/camera_info`。深度 16UC1 默认毫米、32FC1 默认米。

## 监控窗口

安装 `python3-pyqt5` 后，三种启动方式默认同时打开原布局的监控窗口。
可取消“显示标注”查看原始彩色图。暂停仅冻结显示，关闭窗口不会停止检测。
无图形桌面时自动跳过窗口，也可在启动时显式禁用：

```bash
ros2 launch rgbd_cube_and_tower_free cube_and_tower.launch.py source:=realsense dashboard:=false
```

已有检测节点和默认相机话题时，可另开终端加载环境后运行
`ros2 run rgbd_cube_and_tower_free dashboard`。自定义配置需传相同的 `--ros-args -p config_file:=/绝对路径/配置.json`。

窗口以独立进程订阅彩色、深度、`detections` 和 `object_matrix`，队列深度为 1。
图像订阅跟随检测器的 `reliable_input`（合成模式自动开启），其他订阅使用 Best Effort。
窗口本地按时间戳匹配最近缓存中的图像并绘制标注，不要求检测进程生成标注图。未匹配时显示原图；
矩阵无时间戳，展示最新值。保留默认的 JSON 与矩阵发布开关以显示全部信息。
状态栏为最近一秒各路接收帧数；窗口约 15 Hz 刷新，独立于识别频率。检测耗时不含显示耗时。

## 输出与算法

话题前缀 `/rgbd_cube_and_tower_free/`：`detections`（JSON）、`object_matrix`（按距离升序的类型码、中心距离米、水平角）、
`annotated_image`（BGR8）、`markers`（RViz），以及可选的 `debug/color_mask`。
单体红、蓝、混色分别为 1、2、3；自下而上蓝红、红蓝、蓝蓝、红红分别为 20–23；红塔、蓝塔为 24、25。

颜色不确定时保留有可靠几何证据的目标，矩阵类型码为 **0**，JSON 中的 `color` 为 `unknown`。
未能定色的叠放和塔分别标为 `unknown-stack` 和 `unknown-tower`。下游按类型操作前应检查类型码。

1. 仅用对齐深度产生候选。按有效范围、深度断点和局部深度斜率分割，去除狭窄噪声连接，再检查四连通区域的面积、占比和投影尺寸。单体因斜视在水平框内占比不足时，用旋转外接框按同一填充率门槛复核。无需看到地面。
2. 若最远处的小箱投影仍有至少 24 像素，按隔行隔列采样原始深度并同步缩放内参，否则使用原分辨率。检测框和中心像素按原图输出，面积按采样步长估算。
3. 按相对位置、深度和尺寸合并被肩部分开的塔顶。每个区域最多采样 1600 个三维点，拟合可见面并估计局部竖轴。单箱检查尺寸、长宽比和球形特征。叠放和塔检查投影高度以及各层的面和宽度。
4. 只在通过几何筛选的区域内计算颜色。无色单箱需要可靠平面或相互垂直的面。塔色取顶层上半部。深度轮廓向下延伸到画面外且超过塔高时，用颜色边界辅助核验可见端的方形部分。可选调试话题仍输出整幅颜色掩码。
5. 中心在相机光学系表示。用最大已接受候选的上方向估算本帧水平面，投影相机 +X 为零，向前为正，默认弧度。该角不是世界坐标航向。

检测结果的 `stats.discarded.background` 统计被滤掉的大背景或稀疏区域，`too_small` 统计过小区域，
`stats.candidates` 为进入三维拟合的区域数。无候选时请先检查深度范围、有效深度、对齐和边缘质量。

**兼容旧窗口**。新版窗口可直接显示未知颜色。仅在保留旧版窗口、单独启动新版检测节点时使用 ROS 参数
`-p legacy_dashboard:=true`。此时未知目标放入同一 JSON 的 `unknown_objects` 字段，旧窗口不为它们画框，
总数和矩阵仍包含这些目标。默认关闭该参数，所有目标都在 `objects` 字段。

**使用边界**。仍需同步的 RGB、对齐深度及内参。目标应直立，相机大幅侧翻或俯视、严重截断、深度空洞和连续表面粘连会影响分割和分层。
颜色不足时无法区分红蓝，其他具有相近几何尺寸的物体也可能被列为未知目标。
无有效深度时输出空列表，不沿用上一帧结果。完全断流需下游检查时间戳。

## 离线验收

```bash
colcon test --packages-select rgbd_cube_and_tower_free --return-code-on-test-failure
colcon test-result --test-result-base build/rgbd_cube_and_tower_free/test_results --verbose
ros2 run rgbd_cube_and_tower_free benchmark --frames 120 --check
ros2 run rgbd_cube_and_tower_free benchmark --frames 120 --floor --check
ROS_DOMAIN_ID=103 python3 src/rgbd_cube_and_tower_free/test/check_stream.py --frames 300
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=104 python3 src/rgbd_cube_and_tower_free/test/check_stream.py --frames 300 --dashboard
```

基准覆盖九类目标、错位、多目标及空场，要求类型与数量一致、最大距离误差不超过 5 cm、核心 P95 小于 33.33 ms。
流测试使用空闲的本机 ROS 域，要求至少 29 Hz、发布至 JSON 接收 P95 不超过 33.33 ms、图像和标记时间戳匹配率至少 95%。
模拟延迟不包含实机曝光、传输和深度对齐耗时。

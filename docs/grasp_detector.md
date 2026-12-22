# grasp_detector · 真空吸盘抓取检测

[返回工作区](../README.md) · ROS 2 Humble · Python 3.10

`grasp_detector` 用腕部相机已对齐的彩色图和深度图，检测纯红、纯蓝及半红半蓝物体。物体可以占满视野，不要求可见背景或表面纹理。包只发布视觉判断，不控制机械臂或真空泵。

## 安装

功能包位于 [src/grasp_detector](../src/grasp_detector/)。按[工作区说明](../README.md)准备 Ubuntu 22.04 和 ROS 2 Humble。下文在已安装依赖的 Humble 终端中运行，工作目录为工作区根目录。模拟运行无需相机驱动。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select grasp_detector
source install/setup.bash
```

## 不接相机，先跑演示

执行以下命令启动模拟相机和检测节点。按 Ctrl+C 结束。按 Q 或 Esc 可以只关闭窗口，节点继续运行。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch grasp_detector grasp.launch.py simulate:=true scenario:=cycle show_window:=true
```

模拟相机以约 15 Hz 发布 640×480 图像，自动发出试提信号。循环模式每 4 秒换一次场景。没有图形桌面时省略 `show_window:=true`，仍可订阅调试图。模拟与实机共用输出话题，分开运行，避免真实控制器使用模拟结果。

![半红半蓝模拟抓取成功，白框内是检测区域](demo/grasp-mixed.png)

在另一个终端进入同一个工作区，查看状态或切换场景。以下命令先切换到抓稳后掉落的场景。重新设置同一个场景也会从头播放。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 param set /sim_camera scenario drop
ros2 topic echo /grasp/status
```

| scenario | 试提后的预期结果 |
|---|---|
| `red`、`blue`、`mixed` | 分别识别纯红、纯蓝、斜分界红蓝，稳定后输出 GRASPED |
| `miss` | 物体留在原位，显示远处背景，输出 NOT_GRASPED |
| `drop` | 先 GRASPED，约第 2.5 秒目标消失，确认后输出 DROPPED |
| `invalid_depth` | 整幅红色但深度无效，输出 UNKNOWN |
| `wrong_color` | 近处绿色物体，输出 UNKNOWN |
| `far_color` | 远处纯红背景，输出 NOT_GRASPED |
| `unstable` | 物体深度跳动，输出 UNKNOWN |
| `contact` | 已接触但没有完成试提，始终 UNKNOWN |
| `cycle` | 依次循环以上 10 种场景 |

## 实机接入

先确认驱动能发布同步且已配准的 RGB-D 图像。修改 [检测配置](../src/grasp_detector/config/detector.yaml) 后重启检测节点。检测参数在启动时读取，只有模拟场景支持运行时切换。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch grasp_detector grasp.launch.py show_window:=true config:="$PWD/src/grasp_detector/config/detector.yaml"
```

| 默认输入话题 | 消息类型 | 约定 |
|---|---|---|
| `/camera/color/image_raw` | sensor_msgs/msg/Image | rgb8、bgr8、rgba8 或 bgra8 |
| `/camera/aligned_depth_to_color/image_raw` | sensor_msgs/msg/Image | 16UC1 毫米，或 32FC1 米 |
| `/grasp/lifted` | std_msgs/msg/Bool | 机械臂程序发出的试提完成标志，可重复发布 |

### 如何避免刚接触就判成功

红色物体接触吸盘时与吸起后的外观可能完全相同。检测器需要上层程序告知试提阶段，这个布尔量不需要额外传感器。每轮在接近或释放前发送 false 清除历史。确认机械臂完成足以区分空抓和带物提升的试提动作后发送 true，搬运期间保持 true。没有收到 true 时仍发布颜色和深度，但状态为 UNKNOWN。放置前先发 false，避免把主动释放报成掉落。

联调时可以手动发送阶段标志，以下命令只通知检测器，不会驱动机械臂。请在各自对应时刻分别执行。

```bash
# 新一轮抓取前
ros2 topic pub --once /grasp/lifted std_msgs/msg/Bool '{data: false}'
# 已完成试提后
ros2 topic pub --once /grasp/lifted std_msgs/msg/Bool '{data: true}'
```

图像订阅采用传感器 QoS，试提信号使用可靠传输。图像须有非零、递增且与节点同一时钟的时间戳。两帧时间差须小于 40 ms，过期、重复和试提前排队的图像不计入确认。超过 0.6 s 没有新图像对时，看门狗在下一次检查时输出 UNKNOWN 并清除原有抓取记录。数据恢复后需要重新提供有效的试提信号。仿真使用独立的 `/sim_camera/color`、`/sim_camera/depth` 和 `/sim_camera/lifted` 输入。

## 输出和判断依据

| 输出话题 | 类型 | 含义 |
|---|---|---|
| `/grasp/status` | std_msgs/msg/String | GRASPED 已抓取，NOT_GRASPED 空抓，DROPPED 已确认后掉落，UNKNOWN 无法确认 |
| `/grasp/reason` | std_msgs/msg/String | 这次判断的原因，例如 waiting_for_lift、invalid_depth、ambiguous_color、no_fresh_frames |
| `/grasp/object_type` | std_msgs/msg/String | 当前画面中的 RED、BLUE、RED_BLUE 或 UNKNOWN，不代表是否抓住 |
| `/grasp/distance` | std_msgs/msg/Float32 | 检测区域内有效深度中位数，单位米，数据不足时为 NaN |
| `/grasp/red_ratio`、`/grasp/blue_ratio` | std_msgs/msg/Float32 | 红、蓝像素各占整个检测区域的比例，0 至 1，无图像时为 NaN |
| `/grasp/debug_image` | sensor_msgs/msg/Image | bgr8 调试图，白框显示检测区域，左上角显示状态和各项测量值 |

下游使用 `status` 作判断。独立的标量话题可能先后到达，调试图展示同一帧的完整结果。UNKNOWN 或节点失联时不应沿用旧的 GRASPED。

1. 默认分析居中 60% 宽、60% 高的方框。OpenCV HSV 色相取 0–179，红色范围为 0–10 和 170–179，蓝色范围为 95–135。过滤暗部和低饱和区域。
2. 单色需覆盖至少 85%。双色需合计至少 85%，每色至少 20%。各色经过 3×3 开运算后的最大连通块需达到该色像素的 75%。双色块的归一化质心间距至少为 0.18，不限定分界方向。
3. 排除无效深度、零、非正值及 16 位饱和值 65535。至少 65% 的像素须有有效深度。有效深度中至少 75% 落在 0.10–0.22 m，且近距与目标颜色重合的像素覆盖整个检测区域至少 50%，才产生近距候选。
4. 试提后连续 5 帧颜色类别一致且深度中位数的波动不超过 0.025 m，输出 GRASPED。确认后颜色变化或距离偏离已确认值过大时输出 UNKNOWN。
5. 有效深度中至少 75% 达到 0.30 m 算作远距证据。连续 3 帧远距，之前未抓到则输出 NOT_GRASPED，已抓到则锁定 DROPPED，直至本轮复位。证据不足或互相矛盾时输出 UNKNOWN。

## 实机标定

默认值仅用于演示，真实相机还需做以下检查。

1. 用调试图选择吸盘旁边可见物体的区域，避开吸盘、支架和气管。红蓝交界应尽可能落在框内。只看到一种颜色时，视觉无法推断另一半的颜色。
2. 分别收集三类成功抓取与空抓试提后的深度分布。用成功样本确定近距上下限，按空抓样本设置远距起点，中间留出不确定区。若两组重合，先检查试提行程和相机安装位置。
3. 在实际光照下调整 HSV、颜色占比和连续帧参数。用远处红蓝背景、反光、过近失焦、深度空洞和掉落样本复验。若物体处于相机最小量程以内，深度无效时保持 UNKNOWN。
4. 若空抓时同色背景也落在近距区间，视觉仍可能误判。该包不能测量真空密封程度，也不能作为防坠安全联锁。

## 重新构建及测试

测试无需相机。当前版本在 ROS 2 Humble 下通过了 55 项自动化测试和模拟话题联调，尚未连接真实相机验证。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select grasp_detector
source install/setup.bash
colcon test --packages-select grasp_detector --return-code-on-test-failure
colcon test-result --verbose
```

[单帧检测](../src/grasp_detector/grasp_detector/vision.py) 与 [连续帧判断](../src/grasp_detector/grasp_detector/tracking.py) 可以脱离 ROS 使用。完整节点和模拟器在 [功能包目录](../src/grasp_detector/grasp_detector/)，测试用例在 [test](../src/grasp_detector/test/)。

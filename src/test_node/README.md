# deep_node 前哨站调试

`deep_node` 使用 `test_node_deep.cpp` 主流程。新增两个独立的 ROS 参数，均默认关闭，启动时读取。

| 参数 | 默认值 | 开启后的行为 |
| --- | --- | --- |
| `debug_outpost` | `false` | YOLOv5/YOLO11 跳过名称和名称关联的大小检查；主流程在跟踪前统一设置 `name=outpost`、`type=small`，并同步 `rank` |
| `debug_model_image` | `false` | 将整车模型全部装甲板的四个角点重投影到当前图像，用 OpenCV 绘制四边形轮廓和角点，并显示窗口 |

## 检测行为

`debug_outpost=true` 时保留原来的初步 `score_threshold` 筛选、NMS、YOLOv5 传统角点修正和中心归一化。`check_name()` 内的 `min_confidence` 检查也随名称检查一起跳过。

检测器保留原始颜色、置信度和角点；前哨站身份由节点主流程覆盖。该模式适用于无标签的小装甲板前哨站转台，模型仍采用已有的三板、120°等假设。

`debug_outpost=false` 时保留原有检测过滤和目标身份。

## 整车模型图像

主流程遍历 `armor_xyza_list()` 返回的全部模型装甲板，将 `reproject_armor_out()` 计算出的四个图像角点送入现有可视化线程。

窗口名为 `armor_detection`，使用 `cv::line` 连接四个角点、`cv::circle` 标记角点，并通过 `cv::imshow` / `cv::waitKey` 显示。前哨站输出三块模型装甲板，包括模型预测的未观测板。

关闭 `debug_model_image` 时跳过整车模型图像重投影、可视化队列写入和显示线程启动。ROS 调试数据发布保持原有流程。

## 编译

在仓库根目录执行，使用已安装的 ROS 2、OpenVINO 和相机 SDK：

```bash
source /opt/ros/humble/setup.bash
source /opt/intel/openvino_2024/setupvars.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build \
  --symlink-install --packages-up-to test_pipeline --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 启动

在仓库根目录执行，并显式传入配置文件路径。

无标签前哨站测试，同时显示整车模型：

```bash
ros2 run test_pipeline deep_node src/config/standard4.yaml \
  --ros-args -p debug_outpost:=true -p debug_model_image:=true
```

正常识别，同时显示整车模型：

```bash
ros2 run test_pipeline deep_node src/config/standard4.yaml \
  --ros-args -p debug_model_image:=true
```

关闭两个调试开关：

```bash
ros2 run test_pipeline deep_node src/config/standard4.yaml \
  --ros-args -p debug_outpost:=false -p debug_model_image:=false
```

完整主流程需要配置对应的相机和云台串口；图像显示还需要可用的图形会话。

## 本机验证结果

- 上述 Release 编译成功，`9 packages finished`，构建退出码为 `0`；存在原有代码编译警告。
- `ros2 run test_pipeline deep_node --help` 成功打印帮助，退出码为 `0`。
- 使用 `standard4.yaml`、显式关闭两个调试开关启动主流程，配置、YOLOv5 模型、Solver、Tracker 和 Planner 初始化完成。
- 相机日志报告 `未找到可用的海康相机`；随后云台串口初始化因 `/dev/gimbal` 不存在失败，进程退出码为 `1`。本机未进入图像采集、跟踪和显示循环，整车图像输出需连接实车硬件后验证。

启动尝试采用 20 秒超时保护，进程实际因串口缺失自行退出：

```bash
timeout --signal=INT --kill-after=5s 20s \
  ros2 run test_pipeline deep_node src/config/standard4.yaml \
  --ros-args -p debug_outpost:=false -p debug_model_image:=false
```

连接配置所需的海康相机和云台串口后，在仓库根目录加载上述运行环境，再使用“无标签前哨站测试”命令开启两个调试开关。

## 修改位置

- `src/core/auto_aim/detected/include/{yolov5,yolo11}.hpp`：检测器开关及默认值。
- `src/core/auto_aim/detected/src/{yolov5,yolo11}.cpp`：名称、大小检查门控。
- `src/core/auto_aim/detected/include/detect_node.hpp` 和对应 `.cpp`：包装层透传开关。
- `src/test_node/include/test_node_deep.hpp`：节点开关成员及默认值。
- `src/test_node/src/test_node_deep.cpp`：ROS 参数读取、前哨站身份覆盖和模型图像门控。
# 仿真接入节点

`sim_standard3_node` 复用 `standard3` 的 Detector → Solver → Tracker → Planner → Shooter，
通过 `rm_aim_sim` 的本机共享内存取图、读取实际姿态和下发指令，不打开工业相机或串口。
程序直接读取独立 YAML；没有 ROS2 参数声明、参数服务器或 topic 控制配置。

节点同时发布两个 ROS2 调试话题，使用现有消息类型：

| 话题 | 类型 | 内容与频率 |
| --- | --- | --- |
| `/sim/gimbal_cmd` | `autoaim_msgs/msg/GimbalCmd` | 成功写入共享内存的控制使能、开火建议，以及 yaw/pitch 的角度、速度、加速度；按 `sim.control_hz` 发布，退出时发布停控命令 |
| `/sim/gimbal_state` | `autoaim_msgs/msg/GimbalState` | 实际角度、速度、姿态四元数、弹速和累计出膛数；每次收到新状态时发布，出膛数超过 65535 时饱和 |

两者的 `header.stamp` 使用对应状态的 `sim_time`，`frame_id` 为 `rm_world`。
角度、角速度、角加速度分别使用 rad、rad/s、rad/s²，弹速使用 m/s。
暂停时仿真时间不前进，重置时归零；状态断流时反馈停止，停控命令沿用最近状态的时间戳。
命令话题反映发送端最终控制/开火许可，反馈来自仿真实际状态。
这些话题独立于 `sim.debug` 图像开关，可直接用于 PlotJuggler 或录包：

```bash
ros2 topic echo /sim/gimbal_cmd
ros2 topic echo /sim/gimbal_state
ros2 bag record /sim/gimbal_cmd /sim/gimbal_state
```

支持标准 ROS 重映射，例如启动参数追加
`--ros-args -r gimbal_cmd:=/debug/command -r gimbal_state:=/debug/state`。

在 `Auto_aim` 根目录加载现有构建环境后编译：

```bash
source /opt/ros/humble/setup.bash
source /opt/intel/openvino_2024/setupvars.sh
source install/setup.bash
colcon build --packages-select test_pipeline --cmake-target sim_standard3_node
```

默认复用相邻 `rm_aim_sim/examples/cpp/sim_debug.hpp`。仓库不相邻时，在编译命令末尾添加
`--cmake-args -DRM_AIM_SIM_ROOT=/absolute/path/to/rm_aim_sim`，不需要安装新的仿真 SDK。

先在 `rm_aim_sim` 根目录启动图形仿真：

```bash
./run.sh -- --remote
```

再在 `Auto_aim` 根目录启动节点：

```bash
source install/setup.bash
./build/test_pipeline/sim_standard3_node src/config/sim_standard3.yaml
```

上述 `--cmake-target` 命令只编译指定目标。若需要 `ros2 run test_pipeline sim_standard3_node`，
先去掉 `--cmake-target sim_standard3_node`，用常规 `colcon build --packages-select test_pipeline`
完成工作区构建与安装，再加载 `install/setup.bash`；运行时仍传入同一 YAML 文件路径。

默认关闭开火；需要闭环射击时在独立配置里设置 `Shooter.auto_fire: true`。
`--no-fire` 可强制关闭开火，`--channel=NAME` 覆盖通道，`--duration=SECONDS` 用于限时联调。
同通道只能有一个相机/控制客户端，请退出 `control_demo`、`camera_demo` 等其他客户端。

`sim.debug: true` 时上传同帧的 EKF 中心估计和检测标注图像，显示在仿真新增的两个 debug 面板。
尚未得到有效跟踪目标时不上传伪造中心。中心取采样时的估计，不使用 MPC 外推后的中心；
上传前加上 `gimbal.origin`，从算法的云台原点坐标换到仿真的地面原点坐标。
默认配置匹配蓝色靶，修改阵营时同步修改 `Tracker.enemy_color`。

取图和控制由主线程独占客户端，检测与跟踪在工作线程处理最新帧。
Solver 使用每帧元数据里的实际内外参及同帧四元数；跟踪与预测统一使用仿真时间，
墙钟用于线程调度和断流判断。暂停、重置、外部控制切换、车型或标定变化会使旧结果失效，
下一帧重新建立跟踪；状态或观测过期时停控停火。

核心算法保持原样：PnP 灯条模型高度为 55 mm，而仿真默认是 56 mm；
算法弹道未计算枪管长度。做精确几何/命中率对比时，可在仿真场景中设置
`target.lightbar_length=0.055`、`gimbal.barrel_length=0.0`，保持仿真重力为 `9.7833`。
配置中的 Planner 延迟为额外延迟，仿真反馈的 `weapon.delay` 会另行加入。

接口验证使用独立临时通道：

```bash
colcon build --packages-select test_pipeline --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/test_pipeline -R sim_mailbox_roundtrip --output-on-failure
python3 src/test_node/test/sim_integration.py \
  --client build/test_pipeline/sim_client_test \
  --node build/test_pipeline/sim_standard3_node
```

第二项启动独立图形仿真，验证真实像素经已有算法形成控制目标，并回传同帧 debug；
不开火，不占用默认通道。它是接口和链路验收，不是任意场景的识别率或命中率证明。

# 飞镖链路测试节点

飞镖链路统一使用 `dart_protocol` V2 解析器。`base_hit_node` 已切换为真实 `io::Dart`
串口通信；新增的两个测试节点使用同一个 `dart.yaml` 配置。

## camera_input_node

只启动相机输入、OpenVINO 检测模型和 `LightTracker`，不启动 `LightAimer` 和飞镖串口通信。
适合先确认相机画面、模型推理和追踪器状态。

```bash
ros2 run test_pipeline camera_input_node src/config/dart.yaml
```

无图形界面时关闭预览窗口：

```bash
ros2 run test_pipeline camera_input_node src/config/dart.yaml --no-show
```

## dart_full_pipeline_node

运行完整飞镖链路：相机 → 检测 → 追踪 → 瞄准 → V2 飞镖通信。默认要求打开
`lower_Dart.com_port` 配置的串口，并通过 V2 解析器接收下位机状态。

```bash
ros2 run test_pipeline dart_full_pipeline_node src/config/dart.yaml
```

无下行消息模式：

```bash
ros2 run test_pipeline dart_full_pipeline_node src/config/dart.yaml --no-downlink
```

`--no-downlink` 不依赖下位机下行消息。串口可用时仍通过 V2 协议发送瞄准命令；串口不可用时
使用默认飞镖状态（1 号飞镖）继续运行相机、检测、追踪和瞄准链路，不会因为缺少下行消息退出。
配合 `--no-show` 可在无图形界面下运行：

```bash
ros2 run test_pipeline dart_full_pipeline_node src/config/dart.yaml --no-downlink --no-show
```

`base_hit_node` 仍是飞镖主链路入口，通信路径同样使用 `dart_protocol` V2 解析器：

```bash
ros2 run test_pipeline base_hit_node src/config/dart.yaml
```

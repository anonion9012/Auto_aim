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

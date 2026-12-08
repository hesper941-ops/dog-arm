# 四足平台机械臂视觉伺服

在四足机器人平台上，用 Orbbec RGB-D 相机和 RoArm-M3 机械臂定位并抓取红色物块。主工程使用 ROS 2 Humble 和 Python，面向 RDK X5 部署。

## 系统架构

```text
Orbbec RGB-D → target_localizer_node → /red_block/target_base
                       ↑                         ↓
               /roarm_m3/state          visual_servo_task_node
                       ↑                         ↓
               roarm_driver_node ← /roarm_m3/cmd
```

- **目标定位** · YOLO11 检测物块，利用深度反投影、手眼标定和末端位姿计算基座坐标系下的目标。
- **闭环控制** · 先让目标在画面中居中，再根据反馈自适应调整步长。下降阶段检查目标新鲜度、图像 ROI、工作空间和最低高度。
- **执行与协同** · 驱动节点统一管理机械臂串口。任务可记录 JSONL 日志，另有 ROS 1/ROS 2 桥接接口用于四足平台下发任务、接收结果及调整请求。

主 launch 实现预抓取与分段下降，并可选启用闭爪、抬升和放置。完整放置序列默认关闭，相关高度、步长和落点需要按实际安装调试。仓库附带模型权重和标定文件，现场运行需核对本机标定。

## 构建与运行

准备 ROS 2 Humble、colcon、`roarm_msgs`（由对应的 RoArm ROS 2 工作区提供）、Orbbec Python SDK（`pyorbbecsdk`）、PySerial、OpenCV、NumPy 和 Ultralytics。使用 RDK X5 时应使用与板端系统和 Python 环境匹配的依赖。

从仓库根目录执行。若 `roarm_msgs` 来自单独工作区，在构建前加载该工作区的环境。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select red_block_grasp_ros2
source install/setup.bash
if ! ros2 pkg prefix red_block_grasp_ros2 >/dev/null 2>&1; then
  export AMENT_PREFIX_PATH="$PWD/install/red_block_grasp_ros2${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
fi
ros2 launch red_block_grasp_ros2 visual_servo_task.launch.py --show-args
```

当前包清单重复声明了部分依赖，colcon 可能按普通 Python 包构建。若 ROS 2 未自动发现包，上面的命令会在当前终端加载包的安装前缀。

硬件联调时，先连接相机与机械臂并确认串口、手眼外参和工作空间。以下入口启动后机械臂可能移动。

```bash
package_dir="$PWD/src/red_block_grasp_ros2"
ros2 launch red_block_grasp_ros2 visual_servo_task.launch.py \
  model_path:="$package_dir/models/red_block_yolo11n_v3_mix.pt" \
  handeye_path:="$package_dir/handeye/handeye_cam_to_eef.json" \
  show_window:=false
```

可查看 `/red_block/target_base`、`/red_block/visual_servo_state` 和 `/roarm_m3/state`。详见 [包级运行与调参指南](src/red_block_grasp_ros2/README.md) 和 [ROS 1/ROS 2 任务桥接](docs/ros1_ros2_bridge_arm_side.md)。

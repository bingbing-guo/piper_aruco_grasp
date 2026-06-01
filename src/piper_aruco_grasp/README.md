# Copyright 2026 fkq

# piper_aruco_grasp

面向 AgileX Piper 的 ArUco 桌面抓取节点。

当前流程：

`到观察位 -> 检测 ArUco -> 深度拟合码面 -> 生成抓取位姿 -> 到预抓取 -> 直线贴近 -> 夹爪闭合 -> 抬起 -> 延时张开 -> 回待机位`

## 前提

- ROS 2 Humble
- Orbbec DaBai DCW 相机
- 官方 `agx_arm_ctrl` 与 `agx_arm_moveit`
- MoveIt 可控制真机，`tcp_link` 正常
- 手眼标定文件存在：
  `/home/fkq/piper_grasp_ws/src/handeye_config.json`
- 码面应朝上或近似朝上，当前只面向桌面单目标

默认话题：

- 彩图：`/camera/color/image_raw`
- 彩图内参：`/camera/color/camera_info`
- 深度图：`/camera/depth/image_raw`
- 深度内参：`/camera/depth/camera_info`
- 深度到彩色外参：`/camera/depth_to_color`
- 夹爪控制：`/control/joint_states`
- TCP 反馈：`/feedback/tcp_pose`
- 夹爪反馈：`/feedback/gripper_status`

DaBai DCW 默认深度未对齐，配置里应保持：

```yaml
depth_registered_to_color: false
```

## 构建

```bash
cd /home/fkq/piper_grasp_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select piper_aruco_grasp
source install/setup.bash
```

## 关键配置

配置文件：

- [config/piper_real_hw.yaml](/home/fkq/piper_grasp_ws/src/piper_aruco_grasp/config/piper_real_hw.yaml)

常改参数：

- `observation_pose`：观察位 `[x, y, z, roll, pitch, yaw]`
- `home_pose`：流程结束后的待机位 `[x, y, z, roll, pitch, yaw]`
- `table_height`：桌面高度
- `workspace_min` / `workspace_max`：抓取工作区
- `depth_min` / `depth_max`：有效深度范围
- `grasp_surface_offset_m`：最终抓取点离码面的偏移
- `lift_distance_m`：夹住后抬起高度
- `release_after_lift_delay_s`：抬起后等待多少秒再张开
- `require_gripper_open_feedback`：是否严格要求抓取前张开夹爪反馈达标
- `require_gripper_release_feedback`：是否严格要求放开后的夹爪宽度反馈达标

## 启动

相机先单独启动：

```bash
cd ~/Orbbec_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch orbbec_camera dabai_dcw.launch.py
```

一键启动官方驱动、MoveIt 和抓取节点：

```bash
cd ~/piper_grasp_ws
source /opt/ros/humble/setup.bash
source ~/Orbbec_ws/install/setup.bash
source ~/agx_arm_ws/install/setup.bash
source install/setup.bash

ros2 launch piper_aruco_grasp piper_aruco_grasp.launch.py \
  bringup_arm:=true \
  can_port:=can0 \
  params_file:=/home/fkq/piper_grasp_ws/src/piper_aruco_grasp/config/piper_real_hw.yaml
```

如果官方驱动和 MoveIt 已经手动启动，只启动抓取节点：

```bash
ros2 launch piper_aruco_grasp piper_aruco_grasp.launch.py \
  bringup_arm:=false \
  params_file:=/home/fkq/piper_grasp_ws/src/piper_aruco_grasp/config/piper_real_hw.yaml
```

## 使用

执行完整流程：

```bash
cd ~/piper_grasp_ws
source /opt/ros/humble/setup.bash
source ~/Orbbec_ws/install/setup.bash
source ~/agx_arm_ws/install/setup.bash
source install/setup.bash
ros2 service call /aruco_grasp_executor/grab_nearest piper_aruco_grasp/srv/GrabNearestAruco "{}"
```

只移动到观察位：

```bash
ros2 service call /aruco_grasp_executor/move_to_observation std_srvs/srv/Trigger "{}"
```

查看当前目标：

```bash
ros2 topic echo /aruco_grasp_executor/target
```

RViz 调试标记：

```text
/aruco_grasp_executor/debug_markers
```

## 排查

- `waiting for perception data`：检查相机图像、内参、深度图和 `/camera/depth_to_color`
- `当前画面未检测到 ArUco`：检查码是否在彩色图视野内
- `marker X 被过滤`：看终端过滤原因，常见是工作区、高度、倾角或深度点不足
- `cartesian path fraction too low`：预抓取可达，但直线贴近/抬起段 IK 或碰撞检查失败
- `gripper width not reached target`：夹爪反馈宽度没有到目标；若实际已动作，可先保持 `require_gripper_open_feedback: false` 和 `require_gripper_release_feedback: false`
- 抓取高度系统性偏差：优先检查 `grasp_surface_offset_m`、`tcp_offset` 和 `handeye_config.json`
- 远处目标偏差变大：优先检查手眼标定旋转误差和深度到彩色外参

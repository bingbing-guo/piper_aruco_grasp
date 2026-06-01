# Copyright 2026 fkq

# piper_aruco_grasp

`piper_aruco_grasp` 是面向 AgileX Piper 机械臂的一版 ArUco 垂直抓取节点。
当前实现按以下链路工作：

`固定观察位 -> ArUco 检测 -> 对齐深度拟合码面平面 -> 生成垂直抓取位姿 -> MoveIt 到预抓取 -> 笛卡尔直线贴近 -> 夹爪闭合 -> 笛卡尔抬起 -> 延时张开`

## 1. 当前实现边界

- 仅支持单字典 `DICT_4X4_50`
- 只面向桌面单目标
- 码面应朝上或近似朝上
- 默认抓取后抬起，延时后张开夹爪，不做放置点规划
- 默认使用名义 TCP `tcp_offset=[0.0, 0.0, 0.1358, 0.0, 0.0, 0.0]`
- 默认将 `handeye_config.json` 解释为零 TCP 偏移下的 `link6 -> camera_color_optical_frame`

## 2. 依赖与前提

- ROS 2 Humble
- OpenCV ArUco
- MoveIt2
- 官方 `agx_arm_ctrl` 与 `agx_arm_moveit`
- 手眼标定文件：
  `/home/fkq/piper_grasp_ws/src/handeye_config.json`

建议先确认以下组件单独可用：

1. `agx_arm_ctrl` 可正常控制 Piper 与夹爪
2. `agx_arm_moveit` 可跟随真实机械臂
3. `/camera/color/image_raw`、`/camera/color/camera_info`、深度图与外参话题已稳定发布
4. `handeye_config.json` 已对应当前相机安装方式

## 3. 现场话题默认值

当前 launch 和模板参数已经默认对齐到你现场提供的话题与设备：

- 相机：Orbbec DaBai DCW
- 相机启动命令：

```bash
cd ~/Orbbec_ws
source install/setup.bash
ros2 launch orbbec_camera dabai_dcw.launch.py
```

- 彩图：`/camera/color/image_raw`
- 彩图内参：`/camera/color/camera_info`
- 深度图：`/camera/depth/image_raw`
- 深度内参：`/camera/depth/camera_info`
- 深度到彩色外参：`/camera/depth_to_color`
- 深度是否已对齐到彩色：`depth_registered_to_color=false`
- 夹爪控制：`/control/joint_states`
- TCP 反馈：`/feedback/tcp_pose`
- 关节反馈：`/feedback/joint_states`

注意：

- 本节点不再假设 `/camera/depth_to_color` 是图像消息
- 当前实现按 Orbbec 结构使用：
  `depth image + depth camera info + depth_to_color extrinsics`
- `dabai_dcw.launch.py` 默认 `depth_registration=false`
- 所以当前模板固定按“未对齐深度 + /camera/depth_to_color 外参”工作
- 如果你后续改成：

```bash
ros2 launch orbbec_camera dabai_dcw.launch.py depth_registration:=true
```

  则需要把 `piper_real_hw.yaml` 或 launch 参数里的 `depth_registered_to_color` 同步改成 `true`
- 抓取节点内部会把 `joint_states` remap 到 `/feedback/joint_states`
- 如果 MoveIt 当前状态暂时取不到，会回退使用 `/feedback/tcp_pose` 做目标排序与观察位 fallback

## 4. 构建

```bash
cd /home/fkq/piper_grasp_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select piper_aruco_grasp
source install/setup.bash
```

## 5. 推荐参数模板

推荐先复制或直接修改：

- [config/piper_real_hw.yaml](/home/fkq/piper_grasp_ws/src/piper_aruco_grasp/config/piper_real_hw.yaml)

现场最先要改的通常是：

- `observation_pose`
- `table_height`
- `workspace_min`
- `workspace_max`
- `depth_min`
- `depth_max`
- `depth_registered_to_color`
- `release_after_lift_delay_s`
- `depth_topic`
- `depth_camera_info_topic`
- `depth_to_color_extrinsics_topic`

## 6. 启动方式

### 6.1 仅启动抓取节点

适合你已经手动启动了官方驱动和 MoveIt 的情况：

```bash
cd /home/fkq/piper_grasp_ws
source /opt/ros/humble/setup.bash
source ~/Orbbec_ws/install/setup.bash
source install/setup.bash

ros2 launch piper_aruco_grasp piper_aruco_grasp.launch.py \
  bringup_arm:=false \
  params_file:=/home/fkq/piper_grasp_ws/src/piper_aruco_grasp/config/piper_real_hw.yaml
```

### 6.2 一键启动官方驱动 + MoveIt + 抓取节点

```bash
cd /home/fkq/piper_grasp_ws
source /opt/ros/humble/setup.bash
source ~/Orbbec_ws/install/setup.bash
source ~/agx_arm_ws/install/setup.bash
source install/setup.bash

ros2 launch piper_aruco_grasp piper_aruco_grasp.launch.py \
  bringup_arm:=true \
  can_port:=can0 \
  params_file:=/home/fkq/piper_grasp_ws/src/piper_aruco_grasp/config/piper_real_hw.yaml
```

默认一键启动时会透传：

- `arm_type:=piper`
- `effector_type:=agx_gripper`
- `follow:=true`
- `publish_gripper_joint:=false`
- `tcp_offset:='[0.0, 0.0, 0.1358, 0.0, 0.0, 0.0]'`

推荐真机联调时分两个终端：

终端 A，先起相机：

```bash
cd ~/Orbbec_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch orbbec_camera dabai_dcw.launch.py
```

终端 B，再起机械臂和抓取：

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

## 7. 服务与话题

### 服务

- `~/grab_nearest`
  触发一次完整抓取流程
- `~/move_to_observation`
  只移动到观察位

如果节点名为默认 `aruco_grasp_executor`，完整服务名通常是：

- `/aruco_grasp_executor/grab_nearest`
- `/aruco_grasp_executor/move_to_observation`

### 话题

- `~/target`
  当前选中的抓取目标
- `~/debug_markers`
  RViz 调试标记

## 8. 调试命令

先移动到观察位：

```bash
cd ~/piper_grasp_ws
source /opt/ros/humble/setup.bash
source ~/Orbbec_ws/install/setup.bash
source ~/agx_arm_ws/install/setup.bash
source install/setup.bash
ros2 service call /aruco_grasp_executor/move_to_observation std_srvs/srv/Trigger "{}"
```

执行一次抓取：

```bash
cd ~/piper_grasp_ws
source /opt/ros/humble/setup.bash
source ~/Orbbec_ws/install/setup.bash
source ~/agx_arm_ws/install/setup.bash
source install/setup.bash
ros2 service call /aruco_grasp_executor/grab_nearest piper_aruco_grasp/srv/GrabNearestAruco "{}"
```

一键串联：先到观察位，再执行抓取：

```bash
cd ~/piper_grasp_ws
source /opt/ros/humble/setup.bash
source ~/Orbbec_ws/install/setup.bash
source ~/agx_arm_ws/install/setup.bash
source install/setup.bash

ros2 service call /aruco_grasp_executor/move_to_observation std_srvs/srv/Trigger "{}"
sleep 1
ros2 service call /aruco_grasp_executor/grab_nearest piper_aruco_grasp/srv/GrabNearestAruco "{}"
```

查看调试目标：

```bash
ros2 topic echo /aruco_grasp_executor/target
```

查看当前感知状态建议同时盯住 launch 终端里 `aruco_grasp_executor` 的日志。当前版本会持续打印：

- `waiting for perception data: ...`
- `当前画面未检测到 ArUco`
- `marker X 被过滤: ...`

## 9. 真机联调建议顺序

1. 先启动 DaBai DCW，相机话题稳定后再启动抓取节点
2. 单独启动官方驱动和 MoveIt，确认 `tcp_link` 存在且末端跟随正常
3. 启动本节点，只调用 `move_to_observation`
4. 在 RViz 中确认 `debug_markers`、桌面碰撞体和目标姿态方向是否正确
5. 在桌面放置单个贴 `DICT_4X4_50` 码的目标，只看检测与目标选择
6. 再执行 `grab_nearest`
7. 如果抓取深度偏高或偏低，优先调：
   `grasp_surface_offset_m`
8. 如果整体位姿有系统偏差，优先调：
   `tcp_offset` 与 `handeye_config.json`

## 10. 当前已知风险

- DaBai DCW 默认是未对齐深度，不应把 `depth_registered_to_color` 误设为 `true`
- `/camera/depth_to_color` 是外参消息，不是图像消息
- `observation_pose` 需要根据你真实相机可视范围实测
- 名义 TCP 来自 URDF，不一定等于真实接触中心
- 当前未做放置点、复杂避障和多观察位扫描

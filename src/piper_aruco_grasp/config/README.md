# Copyright 2026 fkq

# Config 目录说明

- `piper_real_hw.yaml`
  面向当前 Piper 真机 + 手眼相机 + MoveIt 的推荐参数模板。
- `handeye_config.json`
  不在本目录内，默认仍使用工作区根目录的 `/home/fkq/piper_grasp_ws/src/handeye_config.json`。

联调时通常只需要先修改以下参数：

- `observation_pose`
- `table_height`
- `workspace_min`
- `workspace_max`
- `depth_min`
- `depth_max`
- `depth_registered_to_color`

如果现场的深度对齐图不是 `/camera/depth_to_color`，也需要改：

- `depth_to_color_extrinsics_topic`

当前真机模板还依赖：

- `feedback_tcp_pose_topic`
  默认 `/feedback/tcp_pose`
- `depth_registered_to_color`
  对 DaBai DCW 默认启动命令 `ros2 launch orbbec_camera dabai_dcw.launch.py`，这里应保持 `false`
- `depth_to_color_extrinsics_topic`
  默认 `/camera/depth_to_color`，这是 Orbbec 发布的深度到彩色外参消息

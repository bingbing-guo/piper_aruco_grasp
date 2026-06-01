# piper_grasp_ws

AgileX Piper ArUco 桌面抓取 ROS 2 工作区。

主要功能包在：

- `src/piper_aruco_grasp`

使用、构建、配置手眼标定和启动方式请看：

- [src/piper_aruco_grasp/README.md](src/piper_aruco_grasp/README.md)

发布给别人使用时，推荐只 clone `src/piper_aruco_grasp` 这个包到对方自己的 ROS 2 workspace；如果直接发布整个 workspace，也不要提交 `build/`、`install/`、`log/` 和本机私有标定文件。

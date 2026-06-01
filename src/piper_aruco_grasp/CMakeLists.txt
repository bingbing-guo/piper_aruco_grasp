cmake_minimum_required(VERSION 3.16)
project(piper_aruco_grasp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(agx_arm_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS aruco calib3d core imgproc)
find_package(orbbec_camera_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArucoGraspTarget.msg"
  "srv/GrabNearestAruco.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(${PROJECT_NAME}_core
  src/geometry_utils.cpp
  src/aruco_grasp_executor.cpp
)

target_include_directories(${PROJECT_NAME}_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(${PROJECT_NAME}_core
  agx_arm_msgs
  cv_bridge
  geometry_msgs
  image_geometry
  moveit_msgs
  moveit_ros_planning_interface
  orbbec_camera_msgs
  pluginlib
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  trajectory_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

target_link_libraries(${PROJECT_NAME}_core
  ${OpenCV_LIBRARIES}
)

target_link_libraries(${PROJECT_NAME}_core
  ${cpp_typesupport_target}
)

add_executable(aruco_grasp_executor_node src/aruco_grasp_executor_main.cpp)
target_link_libraries(aruco_grasp_executor_node ${PROJECT_NAME}_core)
ament_target_dependencies(aruco_grasp_executor_node rclcpp)
target_link_libraries(aruco_grasp_executor_node
  ${cpp_typesupport_target}
)

install(TARGETS
  ${PROJECT_NAME}_core
  aruco_grasp_executor_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/calibrate_gripper.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  ament_add_gtest(test_geometry
    test/test_geometry.cpp
    src/geometry_utils.cpp
  )
  if(TARGET test_geometry)
    target_include_directories(test_geometry
      PRIVATE
        include
        ${EIGEN3_INCLUDE_DIRS}
    )
    target_link_libraries(test_geometry ${OpenCV_LIBRARIES})
  endif()
endif()

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

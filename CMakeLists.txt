cmake_minimum_required(VERSION 3.8)
project(baton_mini_use_demo)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(USE_ROS "Enable ROS support" ON)

find_package(OpenCV REQUIRED)

set(SDK_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/baton_cmd.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/sdk/Base64.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/sdk/CHttpRequest.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/sdk/cJSON.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/sdk/CommonSocket.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/sdk/syslib.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/sdk/vio_msg.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src/sdk/vio_sdk.cpp
)

set(ODOM_NAV_SOURCES
  src/app/odom_nav_demo_main.cpp
  src/logging/async_file_logger.cpp
  src/control/baton_mini_simple_controller.cpp
  src/control/command_plan_executor.cpp
  src/calibration/extrinsic_calibrator.cpp
  src/io/fast_odom_tcp_receiver.cpp
  src/io/ros_interface.cpp
  src/tracking/pose_tracker.cpp
  src/parsing/terminal_command_parser.cpp
  ${SDK_SOURCES}
)

set(STEREO_VIEW_COMMON_SOURCES
  src/demo/baton_mini_stereo_view_demo.cpp
  src/io/ros_interface.cpp
  ${SDK_SOURCES}
)

set(STEREO_VIEW_ROS_SOURCES
  src/app/stereo_view_demo_main.cpp
  ${STEREO_VIEW_COMMON_SOURCES}
)

set(STEREO_VIEW_NON_ROS_SOURCES
  src/app/stereo_view_demo_non_ros_main.cpp
  ${STEREO_VIEW_COMMON_SOURCES}
)

set(COMMON_INCLUDE_DIRS
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../baton_mini_sdk_demo/src
)

if(USE_ROS)
  set(X_ROS_VERSION $ENV{ROS_VERSION})
  if(NOT X_ROS_VERSION)
    set(X_ROS_VERSION 1)
  endif()

  if("${X_ROS_VERSION}" STREQUAL "2" AND CMAKE_VERSION VERSION_LESS 3.8)
    message(FATAL_ERROR "ROS2 build requires CMake >= 3.8")
  endif()

  add_definitions(-DBATON_USE_ROS)

  if("${X_ROS_VERSION}" STREQUAL "2")
    add_definitions(-DROS2)

    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(nav_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(std_msgs REQUIRED)

    add_executable(baton_mini_odom_nav_demo ${ODOM_NAV_SOURCES})
    target_include_directories(baton_mini_odom_nav_demo PRIVATE ${COMMON_INCLUDE_DIRS})
    target_link_libraries(baton_mini_odom_nav_demo pthread)
    ament_target_dependencies(
      baton_mini_odom_nav_demo
      rclcpp
      nav_msgs
      geometry_msgs
      std_msgs
    )

    add_executable(baton_mini_stereo_view_demo ${STEREO_VIEW_ROS_SOURCES})
    target_include_directories(
      baton_mini_stereo_view_demo
      PRIVATE
        ${COMMON_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(baton_mini_stereo_view_demo ${OpenCV_LIBS} pthread)
    ament_target_dependencies(
      baton_mini_stereo_view_demo
      rclcpp
      nav_msgs
      geometry_msgs
      std_msgs
    )

    install(TARGETS baton_mini_odom_nav_demo baton_mini_stereo_view_demo
      DESTINATION lib/${PROJECT_NAME})
    install(DIRECTORY launch
      DESTINATION share/${PROJECT_NAME})

    ament_package()
  else()
    find_package(catkin REQUIRED COMPONENTS
      roscpp
      nav_msgs
      geometry_msgs
      std_msgs
    )

    catkin_package(
      INCLUDE_DIRS include
    )

    add_executable(baton_mini_odom_nav_demo ${ODOM_NAV_SOURCES})
    target_include_directories(
      baton_mini_odom_nav_demo
      PRIVATE
        ${catkin_INCLUDE_DIRS}
        ${COMMON_INCLUDE_DIRS}
    )
    target_link_libraries(baton_mini_odom_nav_demo
      ${catkin_LIBRARIES}
      pthread
    )

    add_executable(baton_mini_stereo_view_demo ${STEREO_VIEW_ROS_SOURCES})
    target_include_directories(
      baton_mini_stereo_view_demo
      PRIVATE
        ${catkin_INCLUDE_DIRS}
        ${COMMON_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(baton_mini_stereo_view_demo
      ${catkin_LIBRARIES}
      ${OpenCV_LIBS}
      pthread
    )
  endif()
else()
  message(STATUS "Building baton_mini_use_demo without ROS support")

  add_executable(baton_mini_stereo_view_demo_non_ros ${STEREO_VIEW_NON_ROS_SOURCES})
  target_include_directories(
    baton_mini_stereo_view_demo_non_ros
    PRIVATE
      ${COMMON_INCLUDE_DIRS}
      ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(baton_mini_stereo_view_demo_non_ros
    ${OpenCV_LIBS}
    pthread
  )

  install(TARGETS baton_mini_stereo_view_demo_non_ros DESTINATION bin)
endif()

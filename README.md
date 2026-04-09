# baton_mini_use_demo

English documentation: [README_EN.md](README_EN.md)

`baton_mini_use_demo` 是一个 Baton Mini 示例工程。当前提供两个功能 demo：

- `odom_nav_demo`：仅提供 ROS 版本，结合 Baton Mini 位姿和轮速里程计实现简单的命令式导航
- `stereo_view_demo`：双目图像预览 demo，同时提供 ROS1、ROS2 和 non-ROS 独立版本

这个工程的目标是提供一组能编译、能启动、能收数、能演示的 Baton Mini 接入参考实现。

## 1. 工程包含内容

### 1.1 Demo 范围

- `baton_mini_odom_nav_demo`
  - 通过同级目录 `../baton_mini_sdk_demo` 中的 SDK 源码登录 Baton Mini 设备
  - 接收设备 stream 位姿，并在启用时接收 fast odom TCP 数据
  - 订阅 `wheel_odom_topic` 对应的轮速里程计
  - 在终端命令执行且检测到实际运动时，积累轮速与 Baton 位姿样本，用于平面外参验证与估计
  - 验证已保存的外参先验，或激活新收敛的控制外参
  - 当控制外参可用后，将控制位姿优先源从 `wheel_odom` 切换到 `baton_base`
  - 支持终端输入串行命令，例如 `ahead 1m`、`ahead 2m then right 90deg then ahead 0.2m`
  - 向 `cmd_vel_topic` 发布速度指令
  - 向 `odom_topic` 发布当前控制位姿
  - 输出位姿、控制、标定、速度命令等 CSV 日志
- `baton_mini_stereo_view_demo`
  - 登录设备
  - 打开双目图像流
  - 通过左右目独立 TCP 通道接收灰度图像
  - 在窗口中显示左右目实时预览
- `baton_mini_stereo_view_demo_non_ros`
  - 复用同一套双目预览逻辑，但不依赖 ROS
  - 支持通过命令行传参，例如 `server_ip:=192.168.1.10` 或 `--server_ip=192.168.1.10`

### 1.2 代码结构

工程按“示例逻辑”和“运行环境适配”分层：

- `ROS_IO`：统一封装参数、日志、时间，以及 ROS 或 non-ROS 运行环境适配
- `BatonMiniSimpleController`：里程计导航主控制器
- `BatonMiniStereoViewDemo`：ROS 与 non-ROS 共用的双目预览实现
- `PoseTracker`：在 `wheel_odom` 与 `baton_base` 之间选择当前控制位姿源
- `ExtrinsicCalibrator`：在线求解平面外参
- `CommandPlanExecutor`：执行终端命令序列
- `TerminalCommandParser`：解析 `ahead/back/left/right` 文本命令

## 2. 目录结构

```text
baton_mini_use_demo/
├── CMakeLists.txt
├── package.xml
├── ros_build.sh
├── build_non_ros.sh
├── launch/
│   ├── odom_nav_demo.launch
│   ├── odom_nav_demo.launch.py
│   ├── stereo_view_demo.launch
│   └── stereo_view_demo.launch.py
├── include/
│   ├── demo/
│   ├── calibration/
│   ├── control/
│   ├── io/
│   ├── logging/
│   ├── math/
│   ├── parsing/
│   └── tracking/
└── src/
    ├── app/
    │   ├── odom_nav_demo_main.cpp
    │   ├── stereo_view_demo_main.cpp
    │   └── stereo_view_demo_non_ros_main.cpp
    ├── demo/
    ├── calibration/
    ├── control/
    ├── io/
    ├── logging/
    ├── parsing/
    └── tracking/
```

## 3. 环境与依赖

### 3.1 通用要求

- Linux
- OpenCV
- 同级目录存在 `../baton_mini_sdk_demo`

之所以要求 Linux，是因为代码里直接使用了：

- socket / ioctl / `arpa/inet.h`
- `/dev/tty`
- `ip` 命令在需要时为本机网卡配置 IPv4

### 3.2 ROS 构建要求

只有在 ROS 构建模式下才需要 ROS 依赖：

- ROS1：`roscpp`、`nav_msgs`、`geometry_msgs`、`std_msgs`
- ROS2：`rclcpp`、`nav_msgs`、`geometry_msgs`、`std_msgs`
- 如果使用 ROS2 launch，运行时还需要 `launch`、`launch_ros`

### 3.3 SDK 源码依赖方式

`CMakeLists.txt` 不是去链接一个预编译 Baton Mini SDK 库，而是直接把 `../baton_mini_sdk_demo/src/...` 下的 SDK 源文件编进当前示例程序。因此：

- `baton_mini_sdk_demo` 必须和本工程处于同一工作空间同级目录
- 如果同级目录缺失，当前工程将无法编译

## 4. 编译

### 4.1 ROS 构建脚本

在执行 `ros_build.sh` 之前，先 `source` 对应的 ROS 环境。脚本会根据 `ROS_VERSION` 自动区分 ROS1 和 ROS2，并且只编译 `baton_mini_use_demo` 这个包。

ROS1：

```bash
cd /path/to/mini_ws/src/baton_mini_use_demo
source /opt/ros/noetic/setup.bash
bash ros_build.sh
```

ROS2：

```bash
cd /path/to/mini_ws/src/baton_mini_use_demo
source /opt/ros/humble/setup.bash
bash ros_build.sh
```

脚本内部执行的是：

- ROS1：`catkin_make --pkg baton_mini_use_demo --cmake-args -DUSE_ROS=ON`
- ROS2：`colcon build --packages-select baton_mini_use_demo --cmake-args -DUSE_ROS=ON`

### 4.2 ROS1 手动编译

```bash
cd /path/to/mini_ws
source /opt/ros/<ros1-distro>/setup.bash
catkin_make --pkg baton_mini_use_demo
source devel/setup.bash
```

### 4.3 ROS2 手动编译

```bash
cd /path/to/mini_ws
source /opt/ros/<ros2-distro>/setup.bash
colcon build --packages-select baton_mini_use_demo
source install/setup.bash
```

### 4.4 Non-ROS 双目预览构建

```bash
cd /path/to/mini_ws/src/baton_mini_use_demo
bash build_non_ros.sh
```

可执行文件生成位置：

```bash
build_non_ros/baton_mini_stereo_view_demo_non_ros
```

### 4.5 编译说明

- `ros_build.sh` 用于 ROS 构建，并自动识别 ROS1 / ROS2
- ROS 构建会生成 `baton_mini_odom_nav_demo` 和 `baton_mini_stereo_view_demo`
- non-ROS 构建只生成 `baton_mini_stereo_view_demo_non_ros`
- `odom_nav_demo` 故意不提供 non-ROS 版本
- `build_non_ros.sh` 内部执行的是 `cmake .. -DUSE_ROS=OFF`
- 当 `USE_ROS=ON` 且 `ROS_VERSION=2` 时，CMake 走 ROS2 分支，否则走 ROS1 分支

## 5. 运行

### 5.1 里程计导航 demo

ROS1：

```bash
roslaunch baton_mini_use_demo odom_nav_demo.launch server_ip:=192.168.1.10
```

ROS2：

```bash
ros2 launch baton_mini_use_demo odom_nav_demo.launch.py server_ip:=192.168.1.10
```

### 5.2 双目预览 demo

ROS1：

```bash
roslaunch baton_mini_use_demo stereo_view_demo.launch server_ip:=192.168.1.10
```

指定窗口尺寸示例：

```bash
roslaunch baton_mini_use_demo stereo_view_demo.launch \
  server_ip:=192.168.1.10 \
  display_window_width:=1600 \
  display_window_height:=600
```

ROS2：

```bash
ros2 launch baton_mini_use_demo stereo_view_demo.launch.py server_ip:=192.168.1.10
```

Non-ROS：

```bash
cd /path/to/mini_ws/src/baton_mini_use_demo/build_non_ros
./baton_mini_stereo_view_demo_non_ros server_ip:=192.168.1.10 local_interface:=usb0
```

指定窗口尺寸示例：

```bash
./baton_mini_stereo_view_demo_non_ros \
  server_ip:=192.168.1.10 \
  local_interface:=usb0 \
  display_window_width:=1600 \
  display_window_height:=600
```

无桌面环境示例：

```bash
./baton_mini_stereo_view_demo_non_ros enable_display:=false
```

non-ROS 可执行文件也支持 `--key=value` 形式，例如：

```bash
./baton_mini_stereo_view_demo_non_ros --server_ip=192.168.1.10 --enable_display=false
```

## 6. 输入与输出

### 6.1 里程计导航 demo

输入：

- Baton Mini stream 位姿
- 可选 fast odom TCP 数据
- `wheel_odom_topic` 对应的轮速里程计
- 终端文本命令

输出：

- `cmd_vel_topic`：底盘速度指令
- `odom_topic`：控制器当前使用的位姿输出
- 控制台日志
- CSV 日志文件
- 外参先验文件

### 6.2 双目预览 demo

输入：

- 左目图像 TCP 数据
- 右目图像 TCP 数据

输出：

- 左右目并排显示的实时预览窗口
- SDK 登录、状态切换、图像接收相关控制台日志

## 7. 主要参数

### 7.1 里程计导航 launch 参数

下面这些参数由 `launch/odom_nav_demo.launch` 和 `launch/odom_nav_demo.launch.py` 对外暴露：

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `server_ip` | `192.168.1.10` | Baton Mini 设备 IP |
| `local_interface` | `usb0` | 本机优先使用的网卡 |
| `cmd_vel_topic` | `/cmd_vel` | 速度指令输出话题 |
| `odom_topic` | `/baton_mini_odom_nav_demo/odometry` | 控制器位姿输出话题 |
| `wheel_odom_topic` | `/odom` | 轮速里程计输入话题，不能为空 |
| `log_root_dir` | `$HOME/.ros/baton_mini_odom_nav_demo_logs` | CSV 日志根目录 |
| `linear_speed` | `0.15` | 平移控制速度，单位 m/s |
| `angular_speed` | `0.50` | 旋转控制速度，单位 rad/s |
| `min_linear_command_distance` | `0.02` | 小于该距离的线性指令会被跳过 |
| `yaw_tolerance_deg` | `2.0` | 旋转完成角度容差，单位度 |
| `command_timeout_sec` | `30.0` | 单步命令超时时间，单位秒 |
| `enable_fast_odom_tcp` | `true` | 是否尝试启用 fast odom TCP |
| `extrinsic_file_path` | `$HOME/.ros/baton_mini_odom_nav_demo/extrinsic_2d.txt` | 2D 外参文件保存路径 |
| `extrinsic_max_samples` | `400` | 标定样本缓存上限 |
| `enable_terminal_control` | `true` | 是否启用终端命令输入 |
| `enable_csv_logging` | `true` | 是否启用 CSV 日志 |
| `enable_console_debug_logging` | `false` | 是否输出更多调试日志 |

### 7.2 双目预览参数

下面这些参数由 `launch/stereo_view_demo.launch` 和 `launch/stereo_view_demo.launch.py` 对外暴露。non-ROS 可执行文件也支持用同名参数从命令行覆盖。

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `server_ip` | `192.168.1.10` | Baton Mini 设备 IP |
| `local_ip` | 空 | 可选的本机手动 IP |
| `local_interface` | `usb0` | 本机优先使用的网卡 |
| `local_interface_static_ip` | 空 | 当网卡没有 IP 时可临时配置的静态 IPv4 |
| `local_interface_static_prefix_len` | `24` | 临时静态 IPv4 的前缀长度 |
| `display_window_name` | `baton_mini_stereo_view_demo` | 预览窗口标题 |
| `display_window_width` | `1280` | 预览窗口宽度，仅影响显示窗口尺寸 |
| `display_window_height` | `480` | 预览窗口高度，仅影响显示窗口尺寸 |
| `enable_display` | `true` | 是否启用预览窗口 |
| `loop_rate_hz` | `30.0` | 预览刷新循环频率 |

## 8. 运行行为说明

### 8.1 里程计导航行为

- 控制器默认先以 `wheel_odom` 作为控制位姿源
- 当已保存先验通过验证，或在线外参达到稳定激活条件后，控制器会冻结一份控制外参并切换到 `baton_base`
- 如果此时终端命令仍在执行，控制外参的激活或替换会延后到当前命令结束后

### 8.2 fast odom 行为

当 `enable_fast_odom_tcp=true` 时，控制器会：

- 通过 SDK 请求打开 fast odom
- 启动内部 TCP 接收线程
- 在收到 fast odom 数据前持续重试请求

fast odom TCP 端口固定为 `9994`，SDK 登录控制端口固定为 `8000`，当前没有作为 launch 参数开放。

### 8.3 双目预览行为

- demo 登录设备后会直接启动左右目 TCP 接收器，并请求打开双目图像流
- 在代码收到首帧视频流数据之前，如果仍未拿到图像，会按固定间隔重试打开双目图像流；一旦收到视频流数据，就不再重复请求
- `display_window_width` 和 `display_window_height` 只控制 OpenCV 预览窗口大小，不改变设备输出图像分辨率
- 在无图形桌面环境下，可以设置 `enable_display=false`，只保留接收和日志，不创建 GUI 窗口

## 9. 主要源码入口

- `src/app/odom_nav_demo_main.cpp`：ROS 里程计导航入口
- `src/app/stereo_view_demo_main.cpp`：ROS 双目预览入口
- `src/app/stereo_view_demo_non_ros_main.cpp`：non-ROS 双目预览入口
- `src/demo/baton_mini_stereo_view_demo.cpp`：共用双目预览逻辑
- `src/control/baton_mini_simple_controller.cpp`：里程计导航主控制器
- `src/io/ros_interface.cpp`：ROS 与 non-ROS 运行环境适配层
- `src/tracking/pose_tracker.cpp`：控制位姿源选择
- `src/calibration/extrinsic_calibrator.cpp`：平面外参估计
- `src/control/command_plan_executor.cpp`：终端命令执行器
- `src/parsing/terminal_command_parser.cpp`：终端命令解析器

## 10. 注意事项

- 这是使用示例，不是完整导航系统
- 当前外参模型仍然是平面 2D 模型
- 在线标定样本采集依赖终端命令驱动的实际运动
- `wheel_odom_topic` 不能为空，否则 `odom_nav_demo` 初始化会失败
- 如果不需要终端命令输入，可将 `enable_terminal_control=false`
- 如果不需要 CSV 输出，可将 `enable_csv_logging=false`

# 智元 G1 ROH 真机接口

用于在与机器人直连的 Linux 电脑上读取状态、相机、双腕六维力和双手触觉，向双臂、双手、头腰和底盘发送指令。Python 入口为 `agibot_g1.AgibotG1Interface`，通信使用官方 GDK、DDS 和 ROS 2。默认只读。

| 接入步骤 | 入口 |
| --- | --- |
| 新电脑准备 | [安装环境](#1-安装环境) → [连接机器人](#2-连接机器人) |
| 日常启动 | [加载环境和只读检查](#3-加载环境和只读检查) |
| 程序接入 | [连接和读取](#4-连接和读取) → [状态与原始数据](#5-状态与原始数据) → [指令下发](#6-指令下发) |

## 1. 安装环境

适用环境为 Ubuntu 22.04 x86_64、Python 3.10、Conda 和 ROS 2 Humble。以下命令均在解压后的项目根目录执行。机器人的官方安装包单独获取。

先按 [ROS 2 Humble 安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置 ROS 软件源。已安装 Humble Desktop 的电脑可复用现有安装。

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake ninja-build curl iproute2 iputils-ping \
    libgl1 libglib2.0-0 ros-humble-ros-base ros-humble-rmw-fastrtps-cpp
test -f /opt/ros/humble/setup.bash

conda create -n agibot-g1 python=3.10 pip -y
conda activate agibot-g1
unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH
conda install -c conda-forge libstdcxx-ng libgcc-ng -y
python -m pip install --upgrade "pip==26.2.2" "setuptools>=77" wheel
python -m pip install -r requirements.txt
```

`requirements.txt` 固定 NumPy 2.2.6 和 SciPy 1.15.3。GDK 的依赖及 Ruckig 编译约束分别在 [requirements-gdk.txt](scripts/requirements-gdk.txt) 和 [gdk-build-constraints.txt](scripts/gdk-build-constraints.txt)。

## 2. 连接机器人

将网线接到机器人的 **Debug 网口**。电脑的有线连接设为手动 IPv4，保存并重新连接。其他网卡可以继续上网安装依赖。

| 项目 | 默认值 |
| --- | --- |
| 电脑有线地址 | `10.42.0.11`，同网段内不能重复 |
| 子网掩码 | `255.255.255.0` |
| 有线网关和 DNS | 留空 |
| 机器人地址 | `10.42.0.101` |
| DDS 发现地址 | `http://10.42.0.101:2379` |

```bash
ip -br -4 addr
ping -c 3 10.42.0.101
bash scripts/setup_gdk.sh
```

安装脚本从机器人 `http://10.42.0.101:8849/gdk_server_installer.tar.gz` 下载官方包，解压到项目内的 `a2d_sdk/`，安装 wheel 到 `a2d_sdk/python/` 并准备 ROS 转发组件。脚本不会切换模式或发运动指令。

也可以预先将厂商安装包解压到项目根目录。确认 `a2d_sdk/` 下直接包含 `env.sh`、`robot_service.py`、`conf/`、三个对应平台的 wheel 和 `forwarder_x86_v1.8.0.tar.gz`，再运行安装脚本。检测到 `a2d_sdk/env.sh` 后将跳过下载。

本包沿用的 SDK 组合为 `a2d-sdk 1.4.4`、`cosine-bus 2.0.0`、`genie-msgs-pb 0.8.0`。版本变化时要复核双手发布器、反馈缓存和 DDS 关闭函数。

## 3. 加载环境和只读检查

**每次新开终端**都要执行以下命令。若有线地址不同，先把 `LOCATOR_IP` 设为本机实际地址。`source` 会重新设置当前终端的 Python 和动态库搜索路径。

```bash
conda activate agibot-g1
export LOCATOR_IP=10.42.0.11
source scripts/env.sh
python -m agibot_g1 --check-env
```

`--check-env` 检查 GDK、DDS 消息类型、ROS 2 消息支持和关闭函数，不创建机器人客户端。`scripts/env.sh` 设置 `A2D_SDK_DIR`、`LOCATOR_IP`、`AORTA_DISCOVERY_URI`、`ROS_DOMAIN_ID=0`、`ROS_LOCALHOST_ONLY=1`、`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，并加载本机 forwarder 的 `genie_msgs`。

机器人已处于 Copilot 模式且服务正常时，直接进行只读检查。**仅在确需切换模式时**，按设备操作规程运行厂商工具，等待机器人和转发服务就绪。设备要求重启时，重启后重新检查。

```bash
python "$A2D_SDK_DIR/robot_service.py" -s -c "$A2D_SDK_DIR/conf/copilot.pbtxt"
```

确认机器人服务正常后执行只读检查。

```bash
python -m agibot_g1 --check
```

检查最多等待约 10 秒，打印关节反馈、腕力、触觉分区长度、图像尺寸、已收到的话题和缺失项。默认要求头部与左右腕 RGB。用 `--cameras` 后接所需通道名可更换检查列表，单独传入 `--cameras` 可跳过图像检查。缺少必需数据时返回非零退出码。两个检查命令均不发运动指令。

## 4. 连接和读取

通过 `source scripts/env.sh` 加载源码路径后，其他目录下的 Python 程序也可导入 `agibot_g1`。程序需在能访问 GDK 的电脑上运行，本包不启动跨机应用服务。

同一进程使用一个 `AgibotG1Interface` 实例。正常顺序为构造、连接、启动订阅、等待反馈、循环读写、关闭。也支持上下文管理，进入时连接，退出时关闭。

| 方法 | 行为 |
| --- | --- |
| `AgibotG1Interface(execute=False)` | 构造时不连接。只有明确设置 `execute=True` 才允许调用发送接口 |
| `connect()` | 创建官方 `RobotDds`，初始化后等待 0.5 秒 |
| `start_streams(cameras=None, tactile_topics=...)` | 每次连接启动一次。默认尝试 GDK 全部相机，空序列关闭相机。触觉话题按左、右顺序传入 |
| `wait_for_state(timeout_s=5, require_head=False, require_hands=False)` | 等待双臂和腰部反馈，可附加头部、双手检查。相机、腕力和触觉需另外检查 |
| `read_state()` | 只读关节、设备类型和时间戳，无需启动扩展订阅 |
| `read_hand_state()` | 单独读左右手关节、时间戳和设备类型 |
| `read_snapshot(max_age_s=0.5, include_images=True)` | 返回最新关节、传感器、原始消息及相机包。须先启动订阅 |
| `stream_status()` | 按话题和相机查看接收、错误、缺失和序号间隙 |
| `close()` | 若本实例最后发送了非零底盘速度，先尝试发零速。随后停止相机、订阅和 DDS，不自动回位 |

## 5. 状态与原始数据

`read_snapshot()` 的顶层字段为 `state`、`streams`、`images` 和本机单调时间 `received_monotonic_ns`。每次只读取各路最新值，不保存历史。

### 关节和传感器

前四项与 `read_state()` 保持一致。**头部和手指反馈用度，下发用弧度。** 双臂和双手均为先左后右。

| state 字段 | 内容与单位 |
| --- | --- |
| `arm_joints` | 14 维，左 J1–J7、右 J1–J7，rad |
| `hand_joints` | 12 维，每手 M1–M6，deg。顺序为拇指旋转、食指、中指、无名指、小指、拇指弯曲 |
| `head_joints` | 2 维，yaw、pitch，deg |
| `waist_joints` | 2 维，俯仰 rad、升降 m |
| `joint_positions` | 按名称索引双臂、头腰。角度统一为 rad，升降 m |
| `arm_timestamp_ns`、`head_timestamp_ns`、`waist_timestamp_ns` | 各组源时间戳，0 表示不可用 |
| `hand_timestamps_ns`、`hand_types` | 分别按 `left`、`right` 记录手部时间和设备类型 |
| `wrench_left`、`wrench_right` | 每腕 6 维，Fx、Fy、Fz 为 N，Tx、Ty、Tz 为 N·m |
| `hand_force` | 双腕合并的 12 维数据，任一侧缺失时为 `None` |
| `force_coordinate_left`、`force_coordinate_right` | 原始坐标系编号，0 传感器、1 工作、2 工具 |
| `tactile_left`、`tactile_right` | 每手 6 个原始数组，长度依次为 35、60、60、60、32、55，共 302 点。消息注释单位 mN，未二次标定 |
| `arm_motors_left`、`arm_motors_right` | 每臂 7 个电机原始字段。位置 rad、速度按 GDK 标注为 RPM、电流 mA、电压 V、温度 ℃，另有使能和错误码 |
| `hand_motors_left`、`hand_motors_right` | 每手 6 个电机原始字段，包含位置、电流、使能、状态等，依设备发布为准 |

未收到的扩展字段保留 `None`，不补零。触觉分区长度不符时可检查原始消息。腕部力矩与关节力矩是两类数据。当前接口未验证双臂各关节的 `effort`，不能把电流直接换算为关节力矩。

### 原始消息

`streams` 以话题名为键。每项包括解析后的 `data`、原始 `raw_bytes`、消息类型、传输方式、`source_timestamp_ns`、`source_timestamp_valid`、`received_monotonic_ns` 和 `received_unix_ns`。DDS 保存 protobuf，ROS 2 保存 CDR。完整映射见 [telemetry.py](agibot_g1/telemetry.py)。

| 话题 | 内容 |
| --- | --- |
| `/hal/arm_joint_state`、`/hal/{left,right}_arm_data` | 臂关节、详细电机、腕部六维力 |
| `/hal/neck_state`、`/hal/waist_state` | 头腰原始电机状态。原始头角为 rad |
| `/hal/{left,right}_ee_data`、`/hal/{left,right}_ee_force` | 手指电机、ROS 2 触觉 |
| `/hal/position`、`/hal/chassis_info`、`/hal/map` | 底盘位置、速度、惯性字段、底盘参数和已发布地图 |
| `/hal/batt_state`、`/hal/whole_body_status` | 电池、整机故障码、控制和急停标志 |
| `/wbc/motion_control_status` | 运控模式、错误、末端坐标系名称与位姿 |
| `/wbc/arm_command`、`/wbc/{head,waist}_command`、`/wbc/{left,right}_ee_command` | 总线上可见的关节目标 |
| `/mbc/wheel_command`、`/wbc/model_predict`、`/wbc/retarget` | 底盘和运控总线指令 |

ROS 2 还自动发现已发布的 `CameraInfo`、`Imu` 和 `Odometry`。话题已订阅不保证设备实际发数。时间戳来自不同发布者，未校准跨设备时钟。`max_age_s` 仅按本机接收时间过滤扩展消息和图像，基础关节仍为 SDK 最新缓存。控制前需确认所需反馈持续更新。

### 相机

`images` 按通道保存 `payload` 原始字节和 `metadata` 元数据。`agibot_g1.decode_image(frame)` 接收其中一项，返回 RGB 的 H×W×3 uint8 数组或 Z16 的 H×W uint16 数组。深度比例未知时不转换为米。

- RGB 通道为 `head`、`hand_left`、`hand_right`。
- 深度通道为 `head_depth`、`hand_left_depth`、`hand_right_depth`。
- 鱼眼通道为 `head_center_fisheye`、`head_left_fisheye`、`head_right_fisheye`、`hand_left_fisheye`、`hand_right_fisheye`、`back_left_fisheye`、`back_right_fisheye`。

通道由设备决定。相机后台按 120 Hz 轮询最新包，实际帧率取决于发布端。图像尺寸、编码和序号以每帧元数据为准。

## 6. 指令下发

| 方法 | 输入 | GDK 路径 |
| --- | --- | --- |
| `send_command(command)` | 14 个绝对关节角，左 7 右 7，rad | `move_arm` |
| `send_hand_command(left=None, right=None)` | 每侧 6 个绝对角，M1–M6，rad。可单独指定一只手 | 对应侧 `JointState.position` 发布器 |
| `send_posture_command(head=None, waist=None)` | 头部 yaw、pitch 均为 rad。腰部俯仰 rad、升降 m。支持单组或组合 | `BodyPose` 服务，内部将升降换算为 cm |
| `send_wheel_command(linear, angular)` | 前向线速度 m/s、绕竖直轴角速度 rad/s | `move_wheel` |

接口检查维度及数值有限性，直接传递目标。没有关节力矩或电流下发、轨迹规划、自动限速或碰撞检查。调用端负责工作范围、限位、速度、反馈超时和停机逻辑。底盘停止时应主动发送零速，进程异常终止时无法保证执行关闭逻辑。SDK 调用返回不代表实际到位，应核对反馈。

## 7. 排查

| 现象 | 检查项 |
| --- | --- |
| 依赖导入失败 | 核对 Python 3.10、ROS Humble、项目内 `a2d_sdk/python/`，重新加载 `scripts/env.sh` |
| DDS 没有数据 | 核对 Debug 网口、本机 `LOCATOR_IP`、发现地址、Copilot 服务和是否有其他程序接管 |
| 有关节但没有触觉 | 在同一环境执行 `ros2 topic list -t`，检查左右 `EndForceState`、forwarder 和 `ROS_DOMAIN_ID=0` |
| 相机缺失 | 核对实际发布的通道，使用 `stream_status()` 查看接收计数和后台错误 |
| 手或头目标偏差很大 | 核对反馈 deg 到目标 rad 的转换，确认手指电机顺序和腰部升降单位 |

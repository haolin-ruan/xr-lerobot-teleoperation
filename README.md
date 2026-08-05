# 基于 PICO 4 Ultra 手柄的 LeRobot SO-101 机械臂遥操作与数据采集

本项目提供一套基于 PICO 4 Ultra（企业版）与 LeRobot SO-101 五轴机械臂的遥操作方案。操作者通过头戴式 XR 设备观察环境，系统读取 PICO 手柄位姿，经 Placo 逆运动学（IK）解算后控制机械臂运动。本仓库聚焦遥操作链路，可作为后续采集 LeRobot 训练数据的基础。

项目基于 [LeRobot](https://github.com/huggingface/lerobot)、[SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) 与 [XR Robotics](https://github.com/XR-Robotics) 的开源工作进行适配和扩展。其中，SO-ARM100 仓库提供了 SO-100/SO-101 机械臂的结构模型、3D 打印文件及仿真模型等资源。

**作者：** 阮浩林

> [!WARNING]
> 本项目会控制真实机械臂。首次运行前请清空机械臂工作空间、限制关节单步运动幅度，并确保可以随时切断电源。因操作不当造成的设备或人身损失由使用者自行承担。

## 项目演示

### MuJoCo 仿真遥操作

![在 MuJoCo 中使用 PICO 手柄遥操作虚拟 LeRobot 机械臂](images/mujoco-teleoperation.gif)

### 实物机械臂遥操作

![使用 PICO 手柄遥操作实物机械臂](images/physical-teleoperation.gif)

### 机械臂夹取

![使用 LeRobot 机械臂夹取物体](images/robot-grasping.gif)

## 使用的开源项目

- [LeRobot](https://github.com/huggingface/lerobot)：提供 SO-101 机械臂支持、机器人控制接口以及数据采集与训练工具。
- [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)：提供 SO-100/SO-101 机械臂的结构设计、3D 模型、打印文件与仿真模型等资源。
- [XR Robotics](https://github.com/XR-Robotics)：提供 XRoboToolkit 框架、PICO 端应用、PC 服务及遥操作示例。

## 仓库结构

```text
.
├── lerobot/examples/                         # LeRobot 环境中的 ZMQ 服务端
├── xrobotoolkit/
│   ├── assets/lerobot/                       # SO-101 URDF、MuJoCo XML 与 STL
│   └── scripts/
│       ├── hardware/                         # PICO + Placo 真机遥操作
│       └── simulation/                       # MuJoCo 遥操作
├── images/                                   # README 演示图片
├── third_party_licenses/                     # 上游许可证副本
├── THIRD_PARTY_NOTICES.md
└── requirements.txt                          # ZMQ 通信依赖
```

本仓库只保存本项目新增的集成代码和运行所需模型，不重复打包完整的 LeRobot、XRoboToolkit、Conda 环境、构建目录或缓存文件。

## 1. 准备工作

### 1.1 软硬件环境

本项目使用以下环境：

- Ubuntu 22.04
- PICO 4 Ultra（企业版）
- LeRobot SO-101 五轴机械臂
- Conda
- XRoboToolkit PC Service

> ROS 2 Humble 可用于相关机器人开发，但下述 ZMQ 遥操作流程本身不依赖 ROS 2 节点通信。

![PICO 4 Ultra 与 SO-101 机械臂](images/hardware-setup.png)

### 1.2 获取项目


```bash
cd ~
git clone https://github.com/haolin-ruan/xr-lerobot-teleoperation.git
cd xr-lerobot-teleoperation
```

### 1.3 配置 LeRobot 环境

参考 [LeRobot 官方文档](https://huggingface.co/docs/lerobot)创建独立的 Conda 环境，完成 SO-101 从臂的连接、舵机校准和主从臂遥操作测试，并在该环境安装 ZMQ：

```bash
conda activate lerobot
pip install pyzmq
```

请妥善保存机械臂校准文件。PICO 手柄最终发送给从臂的关节目标数据，应与 LeRobot 主臂发送给从臂的数据格式保持一致。

### 1.4 配置 XRoboToolkit 环境

安装并启动 XRoboToolkit PC Service，然后获取 Python 遥操作示例：

```bash
cd ~
git clone https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python.git
cd XRoboToolkit-Teleop-Sample-Python

bash setup_conda.sh --conda xrobotoolkit
conda activate xrobotoolkit
bash setup_conda.sh --install

# 安装本项目的 ZMQ 通信依赖
pip install pyzmq
```

LeRobot 与 XRoboToolkit 分别运行在独立的 Conda 环境中，两个进程通过 ZMQ 通信。

### 1.5 PICO 端配置

1. 在 PICO 4 Ultra 上启用开发者模式。
2. 通过 ADB 安装 XRoboToolkit 的 PICO 应用。
3. 将 PICO 与 Ubuntu 主机连接至同一局域网。
4. 启动 Ubuntu 端的 XRoboToolkit PC Service。
5. 在 PICO 应用中启用 `Head`、`Controller` 和 `Send`；需要手部追踪时再启用 `Hand`。
6. 确认 Ubuntu 端能够通过 XR 客户端持续接收手柄位姿。

### 1.6 本项目的扩展

相较于上游项目，本项目增加或修改了以下内容：

- `teleop_pico_so101_lerobot_zmq.py`：SO-101 硬件在环遥操作脚本。
- `teleop_pico_so101_lerobot_zmq_home.py`：连接后以限速方式回到 Home 位姿，再开始遥操作。
- `teleop_lerobot_mujoco.py`：MuJoCo 软件在环遥操作脚本。
- `so101_zmq_robot_server.py`：LeRobot 侧的 SO-101 ZMQ 控制服务。
- SO-101 的 URDF、XML 与网格模型：作为 MuJoCo 仿真和 Placo IK 解算输入。

两个 Conda 环境共用本仓库中的脚本和模型，无需把完整上游项目复制进本仓库。

![MuJoCo 中的 LeRobot 模型](images/mujoco-model.png)

![MeshCat 中的 Placo IK 实时解算](images/placo-ik.png)

## 2. 运行项目

建议使用两个终端分别启动机械臂服务与 XR 遥操作程序。

### 2.1 启动设备

1. 打开 PICO 4 Ultra，并启动头显中的 XRoboToolkit 应用。
2. 在 Ubuntu 中启动 XRoboToolkit PC Service，确认头显与主机已建立连接。
3. 为 SO-101 机械臂供电，并确认 USB 串口已被系统识别且当前用户拥有访问权限。
4. 清空机械臂周围障碍物，并准备好急停或断电措施。

可使用以下命令确认串口设备：

```bash
ls -l /dev/ttyUSB*
```

### 2.2 启动 LeRobot 机械臂服务

在第一个终端中运行：

```bash
conda activate lerobot

cd ~/xr-lerobot-teleoperation
python lerobot/examples/so101_zmq_robot_server.py \
  --port /dev/ttyUSB0 \
  --id follower \
  --max-relative-target 3.0 \
  --no-calibrate
```

参数说明：

- `--port`：SO-101 对应的串口设备，请按实际情况修改。
- `--id`：机械臂标识，需要与已有校准配置一致。
- `--max-relative-target`：限制单次关节目标变化，降低突发大幅运动风险。
- `--no-calibrate`：使用已保存的校准结果；首次使用时请先按照 LeRobot 文档完成校准。

### 2.3 启动 PICO 遥操作与 Placo IK

在第二个终端中运行：

```bash
conda activate xrobotoolkit

cd ~/xr-lerobot-teleoperation
python xrobotoolkit/scripts/hardware/teleop_pico_so101_lerobot_zmq_home.py \
  --zmq-endpoint tcp://127.0.0.1:5556 \
  --visualize-placo \
  --control-mode position \
  --max-joint-step-deg 3.0
```

脚本默认读取仓库内的 `xrobotoolkit/assets/lerobot/so101_new_calib.urdf`。如需使用其他模型，可通过 `--urdf-path` 指定，并确保 ZMQ 端点与机械臂服务端配置一致。

连接成功后，机械臂会先回到 Home 位姿，再进入遥操作状态。回零过程中请勿进入机械臂工作空间。

### 2.4 启动 MuJoCo 仿真

确认 XRoboToolkit PC Service 与 PICO 已连接，然后在 XRoboToolkit 环境运行：

```bash
conda activate xrobotoolkit
cd ~/xr-lerobot-teleoperation
python xrobotoolkit/scripts/simulation/teleop_lerobot_mujoco.py
```

默认加载仓库内的 `scene.xml`、SO-101 模型和 STL 网格。

## 3. 常见问题

### 无法识别机械臂串口

- 检查 USB 连接与机械臂供电。
- 使用 `ls -l /dev/ttyUSB*` 确认设备名。
- 确认当前用户拥有串口访问权限。

### PICO 数据无法接收

- 确认 PICO 与 Ubuntu 主机处于同一局域网。
- 确认两端防火墙未阻止所需端口。
- 确认 PC Service 已启动，PICO 端已启用 `Controller` 与 `Send`。

### ZMQ 连接失败

- 检查客户端与服务端的 IP 地址和端口是否一致。
- 两个进程均在本机运行时使用 `127.0.0.1`；跨设备运行时应改为服务端主机的局域网 IP。
- 确认 LeRobot 机械臂服务已先启动。

## 4. 致谢

感谢以下开源项目及其贡献者：

- [LeRobot](https://github.com/huggingface/lerobot)：用于 SO-101 机械臂控制、机器人学习数据组织与训练工具支持。
- [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)：用于获取 SO-100/SO-101 机械臂的结构设计、3D 打印文件及仿真模型资源。
- [XR Robotics](https://github.com/XR-Robotics)：用于获取 PICO 头显及手柄数据，并提供 XR 机器人遥操作框架与示例。

## 5. 许可证

本项目基于 [Apache License 2.0](LICENSE) 发布。使用、修改和分发本项目时，请遵守仓库根目录中的 `LICENSE` 文件。第三方组件的来源与许可证副本见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) 和 `third_party_licenses/`。

本项目使用或修改了以下第三方开源软件，各组件仍须遵循其各自的许可证：

### LeRobot

- Copyright © Hugging Face, Inc. and contributors
- 许可证：Apache License 2.0
- 仓库：[huggingface/lerobot](https://github.com/huggingface/lerobot)

### SO-ARM100

- Copyright © TheRobotStudio and contributors
- 许可证：Apache License 2.0
- 仓库：[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)

### XRoboToolkit Teleoperation Sample for Python

- Copyright © XR Robotics contributors
- 许可证：MIT License
- 仓库：[XR-Robotics/XRoboToolkit-Teleop-Sample-Python](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python)

### XRoboToolkit PC Service

- Copyright © XR Robotics contributors
- 许可证：Apache License 2.0
- 仓库：[XR-Robotics/XRoboToolkit-PC-Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service)

使用、修改或分发第三方代码时，请保留其版权声明、许可证文本及必要的 NOTICE 文件。本节仅用于说明依赖关系，不替代各上游仓库中的正式许可证文本。

<div align="center">

# ROS 2 + VLM Embodied Mobile Robot

**基于 ROS 2 Humble 与云端多模态大模型（VLM）的具身移动机器人**

*自然语言理解 → 工具调度 → Nav2 自主导航 → 实时视觉问答闭环（支持 Sim2Real）*

<p>
  <a href="#目录结构">目录结构</a> &nbsp;·&nbsp;
  <a href="#环境要求ubuntu-2204-vm">环境要求</a> &nbsp;·&nbsp;
  <a href="#快速运行3-个终端">快速运行</a> &nbsp;·&nbsp;
  <a href="#后续扩展--sim2real-路线">Sim2Real 路线</a>
</p>

<img src="./assets/ros2-vlm-poster.jpg" alt="ROS 2 + VLM Embodied Mobile Robot Showcase" width="100%" />

| 机器人框架 | 仿真平台 | 自主导航 | 多模态智能体 |
| :---: | :---: | :---: | :---: |
| **`ROS 2 Humble`** | **`Gazebo · TurtleBot3`** | **`Nav2`** | **`VLM + Tool Calling`** |

</div>

---

基于 **ROS 2 Humble** 与 **云端多模态大模型（VLM）** 的具身移动机器人项目。
先在 Gazebo（TurtleBot3 Waffle）仿真环境中跑通 **“自然语言理解 → 工具调度 → Nav2 自主导航 → 实时视觉问答”** 闭环，并保持标准 ROS 2 接口设计，方便后续平滑迁移到实体小车（Sim2Real）。

## 目录结构

```text
ros2-vlm-robot/
├── .env.example                        # 云端多模态 API 配置模板
├── .gitattributes                      # 统一 LF 换行符（兼容 Windows 编辑 + Ubuntu VM 运行）
├── .gitignore
├── README.md
└── src/
    └── vlm_robot_agent/                # ROS 2 Humble Python 功能包
        ├── config/
        │   └── locations.yaml          # 语义地点坐标表（换地图或上实车只需修改此文件）
        ├── resource/vlm_robot_agent
        ├── vlm_robot_agent/
        │   ├── __init__.py
        │   └── agent_node.py           # 核心 VLM Agent + Nav2 + 视觉闭环节点
        ├── package.xml
        ├── setup.cfg
        └── setup.py
```

## 环境要求（Ubuntu 22.04 VM）

* **OS**: Ubuntu 22.04 LTS
* **ROS 2**: Humble Hawksbill (`ros-humble-desktop`)
* **Python**: 3.10

### 1. 安装 ROS 2 仿真与导航依赖

```bash
sudo apt update
sudo apt install -y \
  ros-humble-turtlebot3 \
  ros-humble-turtlebot3-simulations \
  ros-humble-turtlebot3-navigation2 \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-simple-commander \
  ros-humble-slam-toolbox \
  ros-humble-cv-bridge \
  ros-humble-rqt-image-view \
  python3-opencv
```

安装 Python SDK（注意锁定 `numpy<2` 以避免破坏 Humble 的 `cv_bridge`）：

```bash
pip install openai "numpy<2"
```

配置 TurtleBot3 环境变量（必须使用带摄像头的 `waffle`）：

```bash
echo 'export TURTLEBOT3_MODEL=waffle' >> ~/.bashrc
echo 'export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models' >> ~/.bashrc
source ~/.bashrc
```

> **VM 避坑提示**：如果虚拟机中启动 Gazebo 遇到黑屏或 OpenGL 闪退，请先执行 `export LIBGL_ALWAYS_SOFTWARE=1` 再启动。

### 2. 编译本仓库

在 Ubuntu VM 中进入本仓库根目录：

```bash
cd /path/to/ros2-vlm-robot
colcon build --symlink-install
source install/setup.bash
```

### 3. 配置云端多模态 API（默认已适配智谱 GLM-5.3-Flash / FlashX）

复制环境变量模板并填入你的智谱 API Key：

```bash
cp .env.example .env
# 编辑 .env，将 OPENAI_API_KEY 替换为你的智谱 BigModel API Key
# 默认使用 https://open.bigmodel.cn/api/paas/v4/ 与 glm-5.3-flash（也可切换为 glm-5.3-flashx）
```

## 快速运行（3 个终端）

1. **终端 1：启动 Gazebo 仿真环境**
   ```bash
   ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
   ```
2. **终端 2：启动 Nav2 导航与 RViz2（推荐加 VM 优化参数，自动定位且防心跳超时重启）**
   ```bash
   ros2 launch turtlebot3_navigation2 navigation2.launch.py \
     use_sim_time:=True \
     params_file:=$HOME/ros2-vlm-robot/src/vlm_robot_agent/config/nav2_vm_params.yaml
   ```
   > 该参数文件已自动配置 `turtlebot3_world` 初始位姿 `(-2.0, -0.5)`，无需手动点 `2D Pose Estimate`。
3. **终端 3：启动 VLM Agent 节点**
   ```bash
   cd /path/to/ros2-vlm-robot
   source install/setup.bash
   ros2 run vlm_robot_agent agent_node
   ```

试着输入自然语言指令：
* `看看你前面有什么，然后告诉我你现在在哪里`
* `去A区看一眼前方情况，再原地转180度看看身后，最后回起点汇报`

## 后续扩展 & Sim2Real 路线

* **切换多房间家庭场景**：运行 `turtlebot3_house.launch.py` + `slam_toolbox` 建图保存后，用 RViz2 的 `Publish Point` 采集客厅/卧室/走廊坐标填入 `src/vlm_robot_agent/config/locations.yaml`。
* **自定义参数启动**（例如实体小车摄像头话题不同或使用自定义地图坐标文件）：
  ```bash
  ros2 run vlm_robot_agent agent_node --ros-args \
    -p camera_topic:=/camera/color/image_raw \
    -p locations_file:=/path/to/my_home_locations.yaml
  ```

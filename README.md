# Humanoid Robot 工作区

这个工作区用于 ROS 2 Humble 下的机器人可视化、Motion Planning 和正向运动学验证。当前支持 `g1`、`n1`、`lz01`、`x1` 四种机器人模型。

## 目录结构

```text
humanoid/
├── src/
│   ├── robot_description/       # URDF 模型库（不包含 xacro）
│   │   ├── models/
│   │   │   ├── g1/              # G1 机器人（多种变体）
│   │   │   ├── n1/              # N1 机器人
│   │   │   ├── lz01/            # LZ01 Lite V3 机器人
│   │   │   └── x1/              # X1 机器人
│   │   └── inspire_hand/        # 灵巧手公共配置
│   ├── robot_bringup/           # 启动脚本 & 关节调试工具
│   │   ├── launch/display.launch.py
│   │   ├── rviz/display.rviz
│   │   └── robot_bringup/
│   │       └── joint_state_publisher_gui_editable.py
│   ├── lz01_moveit_config/      # LZ01 MoveIt2 配置
│   │   ├── config/              # kinematics / joint_limits / controllers …
│   │   └── launch/              # demo / move_group / rviz / rsp …
│   └── lens110_vr_arm_teleop/   # Pinocchio FK 冒烟测试
│       ├── lens110_vr_arm_teleop/fk_check_node.py
│       └── run_fk_check.sh
├── build/                       # colcon 构建产物（可删除）
├── install/                     # colcon 安装产物（可删除）
└── log/                         # colcon 日志（可删除）
```

---

## 环境要求

| 需求 | 说明 |
|---|---|
| 操作系统 | Ubuntu 22.04 |
| ROS 2 | Humble (apt 安装) |
| Python | 3.10（系统 Python 或 conda 环境） |
| 编译器 | colcon + ament_python |

### Conda 注意事项

ROS 2 Humble 使用 Python 3.10。如果你安装了 miniconda 且 base 环境为 Python 3.13，会导致 `rclpy` 无法导入。本项目已配置 `lens110_vr` conda 环境（Python 3.10）来运行 Pinocchio 相关节点。

构建时建议关闭 conda base 环境：

```bash
conda deactivate
# 可选：永久关闭自动激活
conda config --set auto_activate_base false
```

---

## 依赖安装

```bash
# ROS2 基础依赖
sudo apt install \
  python3-colcon-common-extensions \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-rviz2

# Pinocchio FK 依赖（通过 conda-forge）
conda create -n lens110_vr python=3.10 -y
conda install -c conda-forge pinocchio -n lens110_vr -y

# MoveIt2（如需使用 lz01_moveit_config）
sudo apt install ros-humble-moveit
```

---

## 构建

```bash
cd /home/yvjia/humanoid
conda deactivate
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` 适合开发：修改 Python / launch 文件通常不需要重新构建；新增模型、mesh 或 package 配置后建议重新构建。

---

## 功能一：RViz2 模型可视化

### 启动

```bash
# 默认 G1
ros2 launch robot_bringup display.launch.py

# 切换模型
ros2 launch robot_bringup display.launch.py model:=lz01
ros2 launch robot_bringup display.launch.py model:=n1
ros2 launch robot_bringup display.launch.py model:=x1

# G1 多 URDF 变体
ros2 launch robot_bringup display.launch.py model:=g1 urdf:=g1_23dof.urdf
ros2 launch robot_bringup display.launch.py model:=g1 urdf:=g1_29dof_with_hand.urdf

# 只验证 TF，不启动 GUI/RViz
export ROS_DOMAIN_ID=111
ros2 launch robot_bringup display.launch.py model:=lz01 gui:=false
```

### 启动参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `model` | `g1` | `src/robot_description/models/` 下的模型目录名 |
| `urdf` | 空 | 指定 URDF 文件名；为空时自动按默认表选择 |
| `gui` | `true` | 是否启动 `joint_state_publisher_gui_editable` |
| `rviz` | `true` | 是否启动 RViz2 |

### display.launch.py 做了什么

1. 根据 `model` 找到对应模型目录，自动选择 URDF。
2. 解析 URDF，推断根 link，自动设置 RViz Fixed Frame。
3. 将相对 mesh 路径改写为 `package://` 绝对路径。
4. 启动 `robot_state_publisher`、可选的调试 GUI、可选的 RViz2。

### 关节调试 GUI（joint_state_publisher_gui_editable）

基于 `joint_state_publisher_gui` 修改版，**QLineEdit 可编辑**。直接输入弧度值后按 Enter 即可设定关节角度，无需拖拽滑块。

```bash
# 直接启动（需传入 URDF）
ros2 run robot_bringup joint_state_publisher_gui_editable \
  /path/to/model.urdf
```

---

## 功能二：Pinocchio FK 冒烟测试

验证正向运动学：根据 `/joint_states` 计算左右手末端相对于 `torso_yaw_link` 的 XYZ 位置。

### 前置条件

- `lens110_vr` conda 环境已创建并安装了 Pinocchio（见上文"依赖安装"）
- 机器人端 `onnx_keyboard_node` 正在运行并发布 `/joint_states`

### 运行

```bash
cd /home/yvjia/humanoid
bash src/lens110_vr_arm_teleop/run_fk_check.sh
```

启动脚本会自动：
- 加载 ROS 2 Humble 和工作区 overlay
- 使用 `lens110_vr` conda 环境（Python 3.10 + Pinocchio 4.1）
- 设置 `ROS_DOMAIN_ID=111`、`ROS_LOCALHOST_ONLY=0`
- 以 2 Hz 频率输出 FK 结果

### 手动启动（不使用脚本）

如果你不希望用脚本一键启动，可以按以下步骤手动操作：

```bash
# 1. 激活 lens110_vr conda 环境（Python 3.10 + Pinocchio）
conda activate lens110_vr

# 2. 加载 ROS2 环境 & 工作区
source /opt/ros/humble/setup.bash
source ~/humanoid/install/setup.bash

# 3. 补齐 PYTHONPATH — rclpy 在 ROS2 系统路径，Pinocchio 在 conda 环境里
export PYTHONPATH="/opt/ros/humble/local/lib/python3.10/dist-packages:\
/opt/ros/humble/lib/python3.10/site-packages:\
/home/yvjia/humanoid/src/lens110_vr_arm_teleop:${PYTHONPATH}"

# 4. 设置网络并运行
export ROS_DOMAIN_ID=111
export ROS_LOCALHOST_ONLY=0

python3 /home/yvjia/humanoid/src/lens110_vr_arm_teleop/\
lens110_vr_arm_teleop/fk_check_node.py
```

> **提示**：如果希望每次打开终端都能直接 `ros2 run`，可以把第 3 步的 `PYTHONPATH` 写到 `~/.bashrc` 末尾，或写到 conda 环境的 `etc/conda/activate.d/` 钩子里，让激活时自动加载。

### 输出示例

```text
[INFO] [fk_check_node]: Loaded URDF: .../LZ01_Lite_V3.urdf  (njoints=22, nframes=58)
[INFO] [fk_check_node]: Reference frame 'torso_yaw_link' -> id=33
[INFO] [fk_check_node]: EE frame 'left_hand_tip' -> id=43
[INFO] [fk_check_node]: EE frame 'right_hand_tip' -> id=53
[INFO] [fk_check_node]: FK | left_hand_tip  ← torso_yaw_link: x=+0.1234  y=-0.2345  z=+0.3456
[INFO] [fk_check_node]: FK | right_hand_tip ← torso_yaw_link: x=+0.1234  y=+0.2345  z=+0.3456
```

### 判断 FK 结果是否合理

| 检查项 | 预期 |
|---|---|
| 对称性 | 零位时左右手 X、Z 接近，Y 大致互为相反数 |
| 距离量级 | 手到 torso 距离通常 0.3 ~ 0.8 m |
| 连续性 | 移动关节时 XYZ 平滑变化，无跳变 |
| 零位验证 | 全零 `/joint_states` → FK 结果与 URDF 静态布局一致 |
| 符号一致性 | 前倾时手在 torso 前方（X 增大）；侧倾时左右手 Z 变化方向相反 |

### 设计约束

- **只做 FK 验证，不做控制**：不发布 `/arm_cmd`、不控制机器人、不修改 ONNX / URDF / Pico
- **按名称匹配关节**：不依赖 `/joint_states` 数组顺序
- **不做符号映射**：`/joint_states` 角度已经是 URDF/RViz 兼容的
- **直接引用 URDF**：不复制模型文件，指向 `robot_description/models/lz01/LZ01_Lite_V3.urdf`

---

## 功能三：MoveIt2（LZ01）

LZ01 的 MoveIt2 运动规划配置，包含 kinematics、joint limits、ros2_controllers 等。

```bash
# 启动 MoveIt2 demo
ros2 launch lz01_moveit_config demo.launch.py
```

---

## 新增模型

把新模型放到 `src/robot_description/models/` 下：

```text
src/robot_description/models/my_robot/
├── my_robot.urdf
└── meshes/
    ├── link_a.STL
    └── link_b.STL
```

URDF 里建议使用相对 mesh 路径：

```xml
<mesh filename="meshes/link_a.STL"/>
```

构建并启动：

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup display.launch.py model:=my_robot urdf:=my_robot.urdf
```

---

## 故障排查

### 构建时报 `catkin_pkg` / `ament_package` 缺失

Conda Python 抢占了 ROS 2 系统 Python 路径：

```bash
conda deactivate
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

### Pinocchio 节点报 `rclpy` 导入失败

确认使用 `lens110_vr` 环境且 PYTHONPATH 包含 ROS2 路径。直接用 `run_fk_check.sh` 启动即可避免此问题。

### FK 计算报 `index out of bounds`

模型关节数（nq）与关节名称映射不匹配。检查 URDF 是否有非 1-DoF 的关节（如 floating joint），`fk_check_node.py` 已通过 `model.idx_qs` 正确处理。

### 模型不显示

检查关键 topic：

```bash
ros2 topic echo /robot_description
ros2 topic echo /joint_states
ros2 topic echo /tf
ros2 topic echo /tf_static
```

- `/robot_description` 没数据：`robot_state_publisher` 没正常启动
- `/joint_states` 没数据：`joint_state_publisher_gui` 没启动或被关闭
- `/tf` 没数据：URDF 关节结构或 joint state 发布有问题

### 提示找不到 mesh

确认 mesh 文件存在并重新构建：

```bash
find src/robot_description/models/g1/meshes -maxdepth 1 -type f | head
colcon build --symlink-install
source install/setup.bash
```

### 根 link 有 inertia 的警告

```text
The root link ... has an inertia specified in the URDF, but KDL does not support a root link with an inertia.
```

这是常见 URDF/KDL 警告，不影响 RViz 可视化。严格做法是在 URDF 顶层加一个无惯量 dummy root link，再用 fixed joint 连接原根 link。

### 拷贝项目后运行异常

清掉旧构建产物：

```bash
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

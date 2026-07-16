# 新增模型操作指南

将来新增 URDF 模型（含自有 mesh）时，按以下步骤操作。

## 快速参考

| 新增内容 | 放哪里 | 需要改什么 | 需要重编译 |
|---|---|---|---|
| 新模型 | `src/robot_description/models/新模型名/` | 无 | 是 |
| 新 `.urdf` | `models/新模型名/` | 建议启动时用 `urdf:=文件名.urdf` 指定 | 是 |
| 新 `.STL` | `models/新模型名/meshes/` | 无 | 是 |
| 新 `.rviz` 配置 | `src/robot_bringup/rviz/` | `display.launch.py` 里改 rviz 路径 | 否 |

## 完整流程（新模型带自有 mesh）

假设新模型名为 `my_robot`，URDF 文件中引用 mesh 的路径统一为 `filename="meshes/xxx.STL"`。

### 1. 放文件

```
src/robot_description/models/
└── my_robot/
    ├── my_robot.urdf          # 模型 URDF（mesh 路径写 "meshes/xxx.STL"）
    └── meshes/                # 模型专属 mesh
        ├── part_a.STL
        └── part_b.STL
```

### 2. 编译 & 运行

```bash
cd /home/yvjia/humanoid
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup display.launch.py model:=my_robot urdf:=my_robot.urdf
```

无需修改任何 CMakeLists.txt 或 launch 文件。

## URDF 中 mesh 路径规范

所有 URDF 文件中的 mesh 引用必须使用相对路径 `meshes/xxx.STL`：

```xml
<mesh filename="meshes/part_a.STL"/>
```

launch 文件会在运行时自动将 `meshes/` 转换为正确的 `package://` URL。

## 根 link 不是 pelvis

`display.launch.py` 会解析 URDF 并自动推断根 link，然后把 RViz 的 Fixed Frame 设置为该 link。一般不需要手动修改 RViz 配置。

## 现有模型列表

| 模型名 | 路径 | 说明 |
|---|---|---|
| `g1` | `models/g1/` | Unitree G1 机器人（含 23dof / 29dof 等多种变体） |
| `n1` | `models/n1/` | N1 机器人 |
| `lz01` | `models/lz01/` | LZ01 Lite V3 机器人 |
| `x1` | `models/x1/` | X1 机器人 |

## 目录结构总览

```
src/robot_description/
├── models/
│   ├── g1/              # G1 URDF + meshes
│   ├── n1/              # N1 URDF + meshes
│   └── lz01/            # LZ01 URDF + meshes
├── inspire_hand/        # 共享灵巧手模型
├── images/              # 预览图片
├── CMakeLists.txt
└── package.xml
```

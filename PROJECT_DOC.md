# Visual Inspect — 项目文档

## 1. 项目概述

**visual_inspect** 是一个 ROS2 Humble 软件包，运行在 Jetson Orin (aarch64, Ubuntu 22.04) 上，为 **dofbot_pro 5自由度机械臂** 提供**自动化三维模型视觉检测规划与执行**能力。

核心功能流程：
1. 加载待检测三维模型（STL）和预先计算好的 39 个检测视点（JSON）
2. 用户通过 PyQt5 仪表盘或 RViz2 交互标记设置模型在机器人基坐标系中的位姿
3. 将视点从模型坐标系变换到世界坐标系（`base_link`）
4. 对每个视点调用 MoveIt2 运动规划服务，评估可达性
5. 用户选择单个视点，通过 MoveGroup Action 原子化地规划并执行机械臂运动

---

## 2. 系统架构

### 2.1 硬件/仿真环境

| 项目         | 说明                                                          |
|------------|-------------------------------------------------------------|
| 平台         | NVIDIA Jetson Orin, Ubuntu 22.04, ROS2 Humble               |
| 机械臂        | dofbot_pro 5-DOF (Arm1~Arm5)                                |
| 相机         | 奥比中光深度相机 (DaBai_DCW2_Link)，固定于 Arm4_Link 上              |
| 末端执行器      | Gripping_point_Link（固定于 Arm5_Link，偏移 [0, 0.09, 0] m）     |
| 运动控制       | ros2_control mock_components/GenericSystem (仿真, 100Hz)      |
| ROS_DOMAIN_ID | 99                                                          |

### 2.2 节点图

```
┌──────────────────────────────────────────────────────────────────────┐
│                         visual_inspect.launch.py                     │
│                                                                      │
│  ┌──────────────────┐    ┌───────────────────┐    ┌────────────────┐ │
│  │ model_visualizer  │    │ inspection_planner │    │  inspection    │ │
│  │                    │    │                     │    │  _dashboard   │ │
│  │ • 发布 STL mesh    │    │ • 视点→世界坐标变换  │    │ • PyQt5 GUI   │ │
│  │ • 发布视点箭头     │    │ • IK 可达性规划     │    │ • 模型位姿控制  │ │
│  │ • 广播 TF          │    │ • MoveGroup 执行   │    │ • 视点状态表   │ │
│  │   (model_frame)   │    │                     │    │ • 日志输出     │ │
│  └────────┬─────────┘    └────────┬────────────┘    └───────┬──────┘ │
│           │                       │                          │        │
│  ┌────────┴──────────────────────┴──────────────────────────┴──────┐ │
│  │                       ROS2 通信层                                 │ │
│  │  Topics: /model_pose, /camera_target_poses, /model_mesh,        │ │
│  │          /viewpoint_markers, /execute_viewpoint_cmd,             │ │
│  │          /execute_viewpoint_result                                │ │
│  │  Services: /plan_inspection (Trigger)                            │ │
│  │  Actions: /move_action (MoveGroup)                               │ │
│  │  TF: base_link → model_frame                                    │ │
│  └──────────────────────────────────────────────────────────────────┘ │
│                                                                      │
│  ┌─────────────────────────────────────────────────────────────────┐ │
│  │  MoveIt2 (来自 dofbot_pro_moveit/demo.launch.py)                │ │
│  │  • move_group 节点 (运动规划核心)                                 │ │
│  │  • robot_state_publisher (URDF → TF)                             │ │
│  │  • ros2_control_node (mock 硬件接口)                              │ │
│  │  • joint_state_broadcaster + arm_group_controller                │ │
│  └─────────────────────────────────────────────────────────────────┘ │
│                                                                      │
│  ┌──────────┐                                                        │
│  │  RViz2   │ ← 使用 minimal.rviz 配置                               │
│  └──────────┘                                                        │
└──────────────────────────────────────────────────────────────────────┘
```

### 2.3 数据流

```
[rocket.json]                 [用户拖动/输入]
     │                              │
     ▼                              ▼
load_viewpoints()         DashboardNode.publish_model_pose()
  (mm → m)                      │
     │                          ▼
     │                   /model_pose (PoseStamped)
     │                          │
     │            ┌─────────────┴──────────────┐
     │            ▼                              ▼
     │   ModelVisualizer                  InspectionPlanner
     │   (model_frame TF,                 (model_pose_matrix)
     │    STL mesh, arrows)                     │
     │                                          │
     ▼                                          ▼
viewpoints[] ─────────────────────> _plan_cb()
                                        │
                    transform_viewpoint_to_world(vp, model_pose_matrix)
                                        │
                                ┌───────┴───────┐
                                ▼               ▼
                        _ee_targets[]     _target_poses[]
                    (Gripping_point_Link   (相机位姿 4x4,
                     世界坐标位置)           用于 RViz 可视化)
                                │
                                ▼
                    GetMotionPlan 服务 (/plan_kinematic_path)
                  (PositionConstraint: SPHERE 包围体)
                                │
                                ▼
                        可达性结果 (JSON)
                                │
                                ▼
                    Dashboard 表格更新 (绿色/红色)
                                │ (用户选择 + 点击 Execute)
                                ▼
                    /execute_viewpoint_cmd (Int32: index)
                                │
                                ▼
                    MoveGroup Action (plan_only=False)
                  (原子化: 从当前状态规划 + 执行)
                                │
                                ▼
                    /execute_viewpoint_result (String: JSON)
```

---

## 3. 机械臂运动链

### 3.1 关节配置

| 关节名        | 类型      | 轴     | 范围 (rad)          | 父→子连接 RPY            |
|-------------|---------|-------|-------------------|-----------------------|
| Arm1_Joint  | revolute | Z轴   | [-π/2, π/2]       | (0, 0, 0)            |
| Arm2_Joint  | revolute | X轴   | [-π/2, π/2]       | (π, 0, 0)            |
| Arm3_Joint  | revolute | X轴   | [-π/2, π/2]       | (0, 0, 0)            |
| Arm4_Joint  | revolute | X轴   | [-π/2, π/2]       | **(π/2, 0, 0)**      |
| Arm5_Joint  | revolute | Y轴   | [-π/2, π]          | (0, 0, 0)            |

> **注意**: Arm4_Joint 的 RPY = (π/2, 0, 0) 是理解相机和末端偏移的关键，它使 Arm4_Link 的局部坐标系绕 X 旋转了 90°。

### 3.2 固定连接 (Arm4_Link 的子节点)

| 固定关节                | 子链接              | 位移 (xyz) m             | RPY                      |
|----------------------|-------------------|------------------------|--------------------------|
| DaBai_DCW2_Joint     | DaBai_DCW2_Link   | (-0.0002, 0.0689, 0.0506) | (0.00873, 0, 0)          |
| Arm5_Joint (变量部分)  | Arm5_Link         | (0, 0.078149, 0.00215)     | —                        |
| Gripping_point_Joint | Gripping_point_Link| (0, 0.09, 0) [相对Arm5]  | (0, 0, 0)                |

### 3.3 IK 配置

```yaml
arm_group:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  position_only_ik: true                    # 仅约束位置，忽略朝向
  kinematics_solver_ik_links:
    - Gripping_point_Link                   # IK 求解目标链接
```

**设计原因**:
- 5个旋转关节提供 5 个自由度，6D 位姿约束 (3位置 + 3朝向) 是欠驱动的
- 使用 `position_only_ik: true` 只约束 3D 位置，5-DOF 系统有 2 个冗余自由度
- KDL 求解器可在 50ms 内快速收敛

---

## 4. 文件结构与模块说明

```
src/visual_inspect/
├── setup.py                           # Python 包安装配置
├── setup.cfg                          # 入口点配置
├── package.xml                        # ROS2 包描述
├── config/
│   ├── params.yaml                    # 节点参数
│   └── minimal.rviz                   # RViz2 配置
├── launch/
│   └── visual_inspect.launch.py       # 启动文件
├── resource/
│   ├── rocket.json                    # 39个检测视点数据
│   └── Rocket_Verns_2.stl             # 火箭模型网格
└── visual_inspect/
    ├── __init__.py                    # (空)
    ├── viewpoint_utils.py             # 坐标变换工具库
    ├── inspection_planner.py          # 核心规划执行节点
    ├── inspection_dashboard.py        # PyQt5 控制面板
    ├── model_visualizer.py            # RViz2 可视化节点
    └── interactive_model_pose.py      # RViz2 交互标记节点
```

### 4.1 viewpoint_utils.py — 坐标变换工具库

**职责**: 提供纯数学工具函数，无 ROS 依赖。

| 函数                              | 功能                                           |
|---------------------------------|----------------------------------------------|
| `load_viewpoints(json_path)`     | 加载 JSON 视点，mm→m 单位转换                       |
| `transform_viewpoint_to_world()` | 视点从模型坐标系→世界坐标系 (`pos_w`, `look_dir_w`)  |
| `viewpoint_to_camera_pose()`     | 从位置+看向方向构造相机 4x4 位姿矩阵                   |
| `compute_cam_link_orientation()` | 构造旋转矩阵：相机 +Y 轴 = 光轴方向                    |
| `camera_pose_to_ee_position()`   | 相机位姿→末端位置 (已不再被 planner 使用)              |
| `rotation_matrix_to_quaternion()`| 旋转矩阵→四元数 [x,y,z,w]                         |
| `quaternion_to_rotation_matrix()`| 四元数→旋转矩阵                                   |
| `pose_msg_to_matrix()`           | 位置+四元数→4x4 齐次变换                            |
| `matrix_to_pose_values()`        | 4x4 齐次变换→(位置, 四元数)                         |

**相机约定**: DaBai_DCW2_Link 的 **+Y 轴** 是光轴方向（已通过 Dofbot_Track.py 中的 EndToCamMat 验证）。

### 4.2 inspection_planner.py — 核心规划执行节点

**职责**: 接收模型位姿，计算视点目标，调用 MoveIt 规划与执行。

**ROS2 接口**:

| 类型      | 名称                         | 消息类型              | 方向   | 说明                    |
|---------|----------------------------|-------------------|---------|-----------------------|
| Service | `/plan_inspection`          | `std_srvs/Trigger`| 服务端  | 触发规划所有视点可达性      |
| Topic   | `/execute_viewpoint_cmd`    | `std_msgs/Int32`  | 订阅   | 接收要执行的视点索引        |
| Topic   | `/execute_viewpoint_result` | `std_msgs/String` | 发布   | 发布执行结果 (JSON)       |
| Topic   | `/camera_target_poses`      | `PoseArray`       | 发布   | 所有相机目标位姿 (RViz用)  |
| Topic   | `/model_pose`               | `PoseStamped`     | 订阅   | 模型在世界坐标系中的位姿     |
| Action  | `/move_action`              | `MoveGroup`       | 客户端  | MoveIt 原子规划+执行      |
| Service | `/plan_kinematic_path`      | `GetMotionPlan`   | 客户端  | MoveIt 单次运动规划服务    |

**关键内部数据**:
- `_ee_targets: list[np.ndarray]` — 每个视点对应的 Gripping_point_Link 世界坐标位置
- `_target_poses: list[np.ndarray]` — 每个视点对应的相机 4x4 位姿矩阵（仅用于可视化）
- `_trajectories: list[Optional[RobotTrajectory]]` — 缓存的运动轨迹（可达性检查用）
- `_executing: bool` — 防止并发执行的互斥标志

**关键方法**:

| 方法                     | 功能                                                             |
|------------------------|----------------------------------------------------------------|
| `_model_pose_cb()`     | 接收模型位姿，更新 `model_pose_matrix` (4x4)                        |
| `_plan_cb()`           | 服务回调：遍历所有视点, 变换到世界坐标, 调用 GetMotionPlan 检查可达性  |
| `_execute_single_cb()` | 话题回调：构建 MoveGroup.Goal, 发送到 `/move_action`, 等待完成      |
| `_build_plan_request()`| 构建 MotionPlanRequest (PositionConstraint + SPHERE 包围体)       |
| `_go_home()`           | 使用 JointConstraint 将所有关节移到 0 位置                          |
| `_startup_go_home()`   | 启动时的一次性定时器回调，自动归位                                    |
| `_publish_targets()`   | 发布 PoseArray 到 `/camera_target_poses`                         |

### 4.3 inspection_dashboard.py — PyQt5 控制面板

**职责**: 用户交互界面，连接 ROS2 节点与 Qt 事件循环。

**架构**:
```
┌─────────────┐     pyqtSignal      ┌────────────────┐
│ DashboardNode│ ──────────────────► │ DashboardWindow │
│ (ROS2 线程)  │   (线程安全桥接)     │ (Qt 主线程)     │
│              │ ◄────── 方法调用 ─── │                  │
└─────────────┘                      └────────────────┘
         ▲                                    │
         │              RosBridge             │
         │         (pyqtSignal 中转)           │
         └────────────────────────────────────┘
```

**界面组件**:
- **Model Position 区域**: XYZ (m) + Roll/Pitch/Yaw (°) 自旋框, 5Hz 自动发布位姿
- **Plan Inspection 按钮**: 调用 `/plan_inspection` 服务
- **Execute Selected 按钮**: 发送选中视点索引到 `/execute_viewpoint_cmd`
- **Home 按钮**: 回到初始位置
- **Progress Bar**: 显示可达视点数量
- **Viewpoint Table**: 39行, 列: ID / Region / Points / Status
  - Status 颜色编码: 灰色 Pending → 绿色 Reachable / 红色 Unreachable → 蓝色 Executed / 红色 Failed
- **Log 区域**: 只读文本框，实时显示操作日志

**线程安全**: `RosBridge` 使用 `pyqtSignal` 将 ROS2 回调线程中的数据安全地传递到 Qt 主线程，避免跨线程 GUI 更新崩溃。

### 4.4 model_visualizer.py — RViz2 可视化节点

**职责**: 在 RViz2 中渲染检测模型和视点标记。

**发布内容** (10Hz):
1. **TF**: `base_link` → `model_frame` (模型在世界中的位姿)
2. **Marker**: `/model_mesh` — STL 网格, 灰色半透明 (0.7, 0.7, 0.7, α=0.8)
3. **MarkerArray**: `/viewpoint_markers` — 每个视点一个绿色箭头 (3cm 长) + 白色 ID 文字标签

响应 `/model_pose` 话题实时更新模型位置。

### 4.5 interactive_model_pose.py — RViz2 交互标记

**职责**: 提供 6-DOF 交互标记，用户可在 RViz2 中拖动设置模型位姿。

发布到 `/model_pose` (PoseStamped)，可替代仪表盘的手动输入。

---

## 5. Launch 启动流程

[launch/visual_inspect.launch.py](launch/visual_inspect.launch.py) 的启动顺序:

```
1. IncludeLaunchDescription(demo.launch.py)   ← MoveIt2 完整启动
   └── use_rviz: false                         ← 不启动 MoveIt 自带的 RViz
   └── 包含: move_group, robot_state_publisher,
             ros2_control_node, controllers

2. Node(rviz2)                                 ← 自定义 minimal.rviz 配置

3. Node(model_visualizer)                      ← STL + 视点可视化
   └── 参数: params.yaml

4. Node(inspection_planner)                    ← 规划执行核心
   └── 参数: params.yaml

5. Node(inspection_dashboard)                  ← PyQt5 GUI
```

---

## 6. 配置参数

[config/params.yaml](config/params.yaml):

| 参数                    | 默认值         | 说明                              |
|-----------------------|--------------|-----------------------------------|
| `initial_x`           | 0.0          | 模型初始 X 位置 (m)                |
| `initial_y`           | 0.18         | 模型初始 Y 位置 (m)                |
| `initial_z`           | 0.065        | 模型初始 Z 位置 (m)                |
| `planning_group`      | "arm_group"  | MoveIt 规划组名称                  |
| `max_velocity_scaling`    | 0.1          | 最大速度缩放系数                |
| `max_acceleration_scaling`| 0.1          | 最大加速度缩放系数              |
| `planning_attempts`       | 5            | 规划尝试次数                    |
| `goal_position_tolerance` | 0.01     | IK 位置容差 (m)                    |
| `model_scale`         | 0.001        | STL mm→m 缩放系数                  |

---

## 7. 检测视点数据格式

[resource/rocket.json](resource/rocket.json) 示例:

```json
{
  "format_version": "1.0",
  "coordinate_frame": "model",
  "unit": "meters",
  "camera": {
    "hfov_deg": 86.0,
    "vfov_deg": 55.0,
    "diag_fov_deg": 93.5,
    "overlap_pct": 15.0,
    "max_incidence_deg": 60.0
  },
  "standoff_m": 20.0,
  "model_size_m": 145.0,
  "coverage_rate": 0.8539,
  "n_viewpoints": 39,
  "viewpoints": [
    {
      "id": 0,
      "region_id": 0,
      "type": "primary",
      "position": [-42.21, -8.58, 89.45],     // meters (模型坐标系)
      "target": [-22.57, -4.82, 89.15],       // meters (观察目标点)
      "look_dir": [0.982, 0.188, -0.015],     // 单位向量, 相机看向方向
      "normal": [...],
      "n_points": 4                            // 该视点覆盖的检测面片数
    }
  ]
}
```

- **坐标单位**: JSON 中 `unit` 声明为 meters（全尺寸 145m 火箭模型），`load_viewpoints()` 加载时乘以 0.001 将模型缩放到桌面尺度 (~0.145m)
- **id/region_id**: 从 0 开始，范围 0~38
- **type**: 字符串类型，如 `"primary"`
- **look_dir**: 已归一化的单位方向向量，对应相机光轴（+Y）方向
- **n_points**: 该视点覆盖的面片数量，范围 1~7
- **coverage_rate**: 39 个视点覆盖了火箭模型 85.39% 的表面

---

## 8. 关键设计决策

### 8.1 IK 目标选择：为什么用 Gripping_point_Link 而不是相机

- **问题**: 5-DOF 机械臂只能满足 3D 位置约束（`position_only_ik`），相机固定在 Arm4 上
- **挑战**: 如果用相机位姿反算 EE 位置，IK 求解虽能让 EE 到达正确位置，但 Arm4 朝向不受约束（2个冗余DOF），导致相机实际位置偏离期望
- **解决**: 直接用视点的世界坐标位置作为 Gripping_point_Link 的目标，简化计算链路

### 8.2 为什么用 MoveGroup Action 而不是 ExecuteTrajectory

- **问题**: 先用 GetMotionPlan 规划、再用 ExecuteTrajectory 执行的两步方式，执行时机械臂可能已经移动，导致起始状态不匹配 (error -4: START_STATE_DEVIATION)
- **解决**: 使用 MoveGroup Action（`plan_only=False`），从当前实际关节状态**原子化地规划+执行**，避免状态不一致

### 8.3 线程安全 — Qt 与 ROS2 结合

- **问题**: ROS2 回调在单独的线程中执行，直接操作 Qt 控件会导致崩溃
- **解决**: 使用 `RosBridge` 类封装 `pyqtSignal`，所有 ROS2→Qt 通信通过信号-槽机制跨线程传递

### 8.4 `_executing` 互斥标志

- 同一时间只允许一个视点在执行中，防止多个 MoveGroup Goal 冲突（避免 PREEMPTED 错误 -7）

---

## 9. 使用指南

### 9.1 编译

```bash
cd /home/jetson/dofbot_pro_ws
colcon build --packages-select visual_inspect
source install/setup.bash
```

### 9.2 启动

```bash
export ROS_DOMAIN_ID=99
export DISPLAY=:0
ros2 launch visual_inspect visual_inspect.launch.py
```

启动后会自动:
1. 启动 MoveIt2（mock 仿真控制器）
2. 打开 RViz2（显示机械臂 + 模型 + 视点）
3. 打开 PyQt5 仪表盘
4. 机械臂自动回到 Home 位置（所有关节归零）

### 9.3 操作流程

1. **调整模型位置**: 在仪表盘中修改 XYZ/RPY，或在 RViz2 中拖动交互标记
2. **规划**: 点击 "Plan Inspection"，等待所有 39 个视点的可达性检查完成
3. **查看结果**: 表格中绿色=可达，红色=不可达，进度条显示 `Reachable N/39`
4. **执行**: 选中一个绿色视点行，点击 "Execute Selected"
5. **观察**: RViz2 中机械臂移动到目标位置，表格状态变为蓝色 "Executed"

---

## 10. 依赖关系

### 10.1 ROS2 包依赖

| 包名                    | 用途                        |
|-----------------------|---------------------------|
| `dofbot_pro_moveit`    | MoveIt2 配置 (SRDF, 运动学, 控制器) |
| `dofbot_pro_description`| URDF 模型描述                |
| `rclpy`                | ROS2 Python 客户端库         |
| `moveit_msgs`          | MoveIt2 消息/服务/动作定义     |
| `geometry_msgs`        | 几何消息类型                  |
| `std_srvs`             | 标准服务 (Trigger)           |
| `tf2_ros`              | TF2 坐标变换广播              |
| `visualization_msgs`   | RViz 可视化标记               |

### 10.2 Python 依赖

| 包名     | 用途                 |
|--------|---------------------|
| numpy  | 数学计算、矩阵运算       |
| PyQt5  | GUI 界面              |

---

## 11. 话题/服务/动作 完整列表

### 本包发布的话题
| 话题名                      | 类型          | 发布者              | 描述             |
|---------------------------|-------------|-------------------|----------------|
| `/model_mesh`              | Marker      | model_visualizer   | STL 网格标记       |
| `/viewpoint_markers`       | MarkerArray | model_visualizer   | 视点箭头+标签      |
| `/camera_target_poses`     | PoseArray   | inspection_planner | 相机目标位姿数组    |
| `/execute_viewpoint_result`| String      | inspection_planner | 执行结果 JSON      |
| `/model_pose`              | PoseStamped | dashboard/interactive | 模型位姿        |

### 本包订阅的话题
| 话题名                    | 类型          | 订阅者               | 描述             |
|-------------------------|-------------|--------------------|--------------------|
| `/model_pose`            | PoseStamped | planner, visualizer | 模型位姿更新        |
| `/execute_viewpoint_cmd` | Int32       | inspection_planner  | 执行指定视点索引     |
| `/camera_target_poses`   | PoseArray   | dashboard           | 接收目标位姿数量     |
| `/execute_viewpoint_result`| String    | dashboard           | 接收执行结果        |

### 本包使用的服务
| 服务名                    | 类型             | 角色    | 描述              |
|-------------------------|-----------------|-------|-------------------|
| `/plan_inspection`       | Trigger         | 服务端  | 触发全量规划         |
| `/plan_kinematic_path`   | GetMotionPlan   | 客户端  | MoveIt2 运动规划     |

### 本包使用的动作
| 动作名           | 类型       | 角色    | 描述                    |
|----------------|----------|-------|-------------------------|
| `/move_action` | MoveGroup| 客户端  | 原子规划+执行 (MoveIt2)    |

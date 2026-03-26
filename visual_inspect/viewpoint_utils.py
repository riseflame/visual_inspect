"""
坐标变换工具库 — 视觉检测视点规划

职责:
  - 加载 JSON 视点数据 (mm → m)
  - 视点从模型坐标系变换到世界坐标系 (base_link)
  - 构造相机位姿矩阵 (DaBai_DCW2_Link)
  - 从相机位姿反算末端位置 (已弃用，保留供参考)
  - 四元数/旋转矩阵/齐次变换的转换工具函数

相机光轴约定: DaBai_DCW2_Link 的 +Y 轴是光轴方向
  (已通过 dofbot_pro_apriltag/Dofbot_Track.py 中的 EndToCamMat 验证)
"""

import json
import numpy as np


# ---------------------------------------------------------------------------
# Low‑level math helpers (pure numpy, no scipy)
# ---------------------------------------------------------------------------

def _rotation_x(angle):
    """3x3 rotation matrix about X axis."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0],
                     [0.0,  c,  -s],
                     [0.0,  s,   c]])


def make_transform(R, t):
    """Build a 4x4 homogeneous transform from 3x3 rotation and 3‑vector."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t)
    return T


def rotation_matrix_to_quaternion(R):
    """Convert 3x3 rotation matrix to quaternion [x, y, z, w] (ROS order)."""
    trace = np.trace(R)
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return np.array([x, y, z, w])


def quaternion_to_rotation_matrix(q):
    """Convert quaternion [x, y, z, w] to 3x3 rotation matrix."""
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)],
    ])


def pose_msg_to_matrix(position, quaternion_xyzw):
    """Convert position [x,y,z] and quaternion [x,y,z,w] to 4x4 matrix."""
    R = quaternion_to_rotation_matrix(quaternion_xyzw)
    return make_transform(R, position)


def matrix_to_pose_values(T):
    """Convert 4x4 homogeneous transform to (position_xyz, quaternion_xyzw)."""
    return T[:3, 3].copy(), rotation_matrix_to_quaternion(T[:3, :3])


# ---------------------------------------------------------------------------
# URDF 派生的常量变换 (Arm4_Link 的子节点)
# 以下数值直接来自 URDF 中的 fixed joint 定义
# ---------------------------------------------------------------------------

# DaBai_DCW2_Joint: 相机链接相对于 Arm4_Link 的固定变换
# xyz: (-0.0002, 0.0689, 0.0506)  rpy: (0.00873, 0, 0)
_T_CAM_FROM_ARM4 = make_transform(
    _rotation_x(0.00872664625997288),
    [-0.000199999999999811, 0.0688999999999998, 0.0506000000000001],
)

# Arm5_Joint 原点相对于 Arm4_Link 的位移 (旋转部分是变量, 取决于 q5)
_ARM5_OFFSET_IN_ARM4 = np.array([0.0, 0.0781490000000018, 0.00215000000000008])

# Gripping_point_Link 在 Arm4_Link 中的等效位移:
#   = Arm5位移 + [0, 0.09, 0] (Gripping_point_Joint 的固定偏移)
# 注意: Arm5绕Y轴旋转, 沿Y方向的偏移不受 q5 影响 (位置旋转不变)
_EE_OFFSET_IN_ARM4 = _ARM5_OFFSET_IN_ARM4 + np.array([0.0, 0.09, 0.0])


def camera_pose_to_arm5_position(T_cam):
    """由相机位姿反算 Arm5_Link 在世界中的位置.

    原理: 相机和 Arm5 都是 Arm4_Link 的子节点,
    先由 T_cam 反求 T_arm4, 再计算 Arm5 位置.

    注意: 此函数已不被 planner 使用, 保留供参考.
    """
    T_arm4 = T_cam @ np.linalg.inv(_T_CAM_FROM_ARM4)
    return (T_arm4[:3, :3] @ _ARM5_OFFSET_IN_ARM4 + T_arm4[:3, 3])


def camera_pose_to_ee_position(T_cam):
    """由相机位姿反算 Gripping_point_Link 在世界中的位置.

    Gripping_point_Link 在 Arm5_Link 沿 Y 方向偏移 [0, 0.09, 0],
    因 Arm5 绕 Y 轴旋转, 该偏移不受 q5 影响.

    注意: 此函数已不被 planner 使用 (改为直接用视点位置), 保留供参考.
    """
    T_arm4 = T_cam @ np.linalg.inv(_T_CAM_FROM_ARM4)
    return T_arm4[:3, :3] @ _EE_OFFSET_IN_ARM4 + T_arm4[:3, 3]


# ---------------------------------------------------------------------------
# Viewpoint I/O
# ---------------------------------------------------------------------------

def load_viewpoints(json_path):
    """从 JSON 加载视点数据, 位置单位 mm → m (×0.001).

    返回 (metadata_dict, viewpoint_list).
    每个视点包含: id, region_id, type, position, target, look_dir, normal, n_points
    其中 position/target/look_dir/normal 均为 numpy 数组.
    """
    with open(json_path) as f:
        data = json.load(f)

    viewpoints = []
    for vp in data['viewpoints']:
        viewpoints.append({
            'id': vp['id'],
            'region_id': vp['region_id'],
            'type': vp['type'],
            'position': np.array(vp['position'], dtype=np.float64) * 0.001,
            'target': np.array(vp['target'], dtype=np.float64) * 0.001,
            'look_dir': np.array(vp['look_dir'], dtype=np.float64),
            'normal': np.array(vp['normal'], dtype=np.float64),
            'n_points': vp['n_points'],
        })
    return data, viewpoints


# ---------------------------------------------------------------------------
# Camera frame construction
# ---------------------------------------------------------------------------

def compute_cam_link_orientation(look_dir):
    """构建 DaBai_DCW2_Link 的旋转矩阵: +Y 轴 = 相机光轴方向.

    构造过程:
      1. Y轴 = look_dir (归一化)
      2. X轴 = Y × world_up (大致水平方向)
      3. Z轴 = X × Y (大致向上)
    当 look_dir 接近垂直时, world_up 退化为 (1,0,0) 避免奇异.
    """
    y_axis = np.array(look_dir, dtype=np.float64)
    y_axis /= np.linalg.norm(y_axis)

    world_up = np.array([0.0, 0.0, 1.0])
    if abs(np.dot(y_axis, world_up)) > 0.99:
        world_up = np.array([1.0, 0.0, 0.0])

    x_axis = np.cross(y_axis, world_up)
    x_axis /= np.linalg.norm(x_axis)

    z_axis = np.cross(x_axis, y_axis)
    z_axis /= np.linalg.norm(z_axis)

    # Columns = basis vectors expressed in world frame
    return np.column_stack([x_axis, y_axis, z_axis])


# ---------------------------------------------------------------------------
# High‑level: viewpoint → camera target pose
# ---------------------------------------------------------------------------

def transform_viewpoint_to_world(vp, model_pose_matrix):
    """将视点从模型坐标系变换到世界坐标系 (base_link).

    输入: vp (含 position/look_dir), model_pose_matrix (4x4 齐次变换)
    输出: (position_world, look_dir_world) numpy 数组
    变换公式: pos_w = R * pos_model + t,  dir_w = R * dir_model
    """
    R = model_pose_matrix[:3, :3]
    t = model_pose_matrix[:3, 3]

    pos_world = R @ vp['position'] + t
    look_dir_world = R @ vp['look_dir']
    look_dir_world /= np.linalg.norm(look_dir_world)

    return pos_world, look_dir_world


def viewpoint_to_camera_pose(position_world, look_dir_world):
    """计算相机链接 (DaBai_DCW2_Link) 的目标 4x4 位姿矩阵.

    参数:
      position_world : (3,) — 相机在世界坐标系中的期望位置 [m]
      look_dir_world : (3,) — 相机光轴方向 (世界坐标系)

    返回:
      T_cam_world : (4,4) — DaBai_DCW2_Link 的齐次变换矩阵
    注意: 此矩阵仅用于 RViz 可视化, 实际 IK 目标只用位置部分.
    """
    R_cam = compute_cam_link_orientation(look_dir_world)
    return make_transform(R_cam, position_world)

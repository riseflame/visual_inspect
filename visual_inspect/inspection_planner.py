"""
Inspection planner node — 视觉检测规划执行节点

核心职责:
  1. 接收模型在世界坐标系中的位姿 (/model_pose)
  2. 将视点从模型坐标系变换到 base_link 世界坐标系
  3. 提供 /plan_inspection 服务: 逐视点调用 /plan_kinematic_path (GetMotionPlan) 检查可达性
  4. 订阅 /execute_viewpoint_cmd: 通过 /move_action (MoveGroup Action) 原子化执行单个视点

IK 策略: arm_group (5-DOF: Arm1~Arm5) + position_only_ik
  - 直接用视点世界坐标位置作为 Gripping_point_Link (末端) 目标
  - 仅约束位置，不约束朝向（5自由度无法同时满足 6D 位姿约束）
"""

import json
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped, PoseArray
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest, Constraints, MoveItErrorCodes,
    PositionConstraint, BoundingVolume, PlanningOptions,
    JointConstraint,
)
from shape_msgs.msg import SolidPrimitive

from visual_inspect.viewpoint_utils import (
    load_viewpoints,
    transform_viewpoint_to_world,
    viewpoint_to_camera_pose,
    matrix_to_pose_values,
    pose_msg_to_matrix,
)


class InspectionPlanner(Node):
    """检测规划执行节点 — 连接视点数据与 MoveIt2 运动规划/执行."""

    def __init__(self):
        super().__init__('inspection_planner')

        # 使用 ReentrantCallbackGroup 允许服务回调中嵌套调用其他服务/动作
        self._cb = ReentrantCallbackGroup()

        pkg_share = get_package_share_directory('visual_inspect')
        self.declare_parameter(
            'json_path',
            os.path.join(pkg_share, 'resource', 'rocket.json'))
        self.declare_parameter('planning_group', 'arm_group')
        self.declare_parameter('max_velocity_scaling', 0.1)
        self.declare_parameter('max_acceleration_scaling', 0.1)
        self.declare_parameter('planning_attempts', 5)
        self.declare_parameter('goal_position_tolerance', 0.01)
        self.declare_parameter('goal_orientation_tolerance', 0.1)

        json_path = self.get_parameter('json_path').value
        self.metadata, self.viewpoints = load_viewpoints(json_path)
        self.get_logger().info(f'Loaded {len(self.viewpoints)} viewpoints')

        # Initial model position from parameters (centerline, user adjusts Y distance)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.18)
        self.declare_parameter('initial_z', 0.065)

        # Current model pose (updated via /model_pose)
        self.model_pose_matrix = np.eye(4)
        self.model_pose_matrix[0, 3] = self.get_parameter('initial_x').value
        self.model_pose_matrix[1, 3] = self.get_parameter('initial_y').value
        self.model_pose_matrix[2, 3] = self.get_parameter('initial_z').value
        self.get_logger().info(
            f'Model position: ({self.model_pose_matrix[0,3]:.3f}, '
            f'{self.model_pose_matrix[1,3]:.3f}, '
            f'{self.model_pose_matrix[2,3]:.3f})')

        # ── 缓存结果 ──────────────────────────────────────────────
        self._trajectories: list = []   # 各视点的 RobotTrajectory (None=不可达)
        self._target_poses: list = []   # 各视点的相机 4x4 位姿矩阵 (仅用于 RViz 可视化)
        self._ee_targets: list = []     # 各视点在世界坐标系中的位置 → 直接作为 IK 目标

        # ---------- Topics ----------
        self.create_subscription(
            PoseStamped, '/model_pose', self._model_pose_cb, 10)
        self._targets_pub = self.create_publisher(
            PoseArray, '/camera_target_poses', 10)

        # ---------- Own services ----------
        self.create_service(
            Trigger, '/plan_inspection', self._plan_cb,
            callback_group=self._cb)

        # ---------- MoveIt2 plan service client ----------
        self._plan_srv = self.create_client(
            GetMotionPlan, '/plan_kinematic_path',
            callback_group=self._cb)

        # ---------- MoveIt2 MoveGroup action client (plan + execute) ----------
        self._move_client = ActionClient(
            self, MoveGroup, '/move_action',
            callback_group=self._cb)

        # ---------- Single viewpoint execution (topic-based) ----------
        self.create_subscription(
            Int32, '/execute_viewpoint_cmd', self._execute_single_cb, 10,
            callback_group=self._cb)
        self._vp_result_pub = self.create_publisher(
            String, '/execute_viewpoint_result', 10)
        self._executing = False

        self.get_logger().info('Waiting for /plan_kinematic_path service...')
        if self._plan_srv.wait_for_service(timeout_sec=10.0):
            self.get_logger().info('Plan service connected')
        else:
            self.get_logger().warn(
                '/plan_kinematic_path not available after 10 s')

        self.get_logger().info('Waiting for /move_action action...')
        if self._move_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().info('MoveGroup action connected')
        else:
            self.get_logger().warn(
                '/move_action not available after 10 s')

        # 启动后 1 秒自动归位（等 executor 开始 spin 后再执行）
        self._home_timer = self.create_timer(
            1.0, self._startup_go_home, callback_group=self._cb)

    # ------------------------------------------------------------------
    def _startup_go_home(self):
        """一次性定时器回调: 启动时自动将机械臂移到 Home 位置 (所有关节=0)."""
        self._home_timer.cancel()  # 取消定时器，确保只执行一次
        self._go_home()

    # ------------------------------------------------------------------
    def _model_pose_cb(self, msg):
        p = msg.pose.position
        o = msg.pose.orientation
        self.model_pose_matrix = pose_msg_to_matrix(
            [p.x, p.y, p.z], [o.x, o.y, o.z, o.w])

    # ------------------------------------------------------------------
    # 归位: 所有关节归零 (直立姿态)
    # 使用 JointConstraint 而非 PositionConstraint，可精确指定各关节角度
    # ------------------------------------------------------------------
    def _go_home(self):
        self.get_logger().info('Moving arm to home position (upright)...')

        mpr = MotionPlanRequest()
        mpr.group_name = 'arm_group'  # All 5 joints
        mpr.num_planning_attempts = 5
        mpr.allowed_planning_time = 5.0
        mpr.max_velocity_scaling_factor = 0.2
        mpr.max_acceleration_scaling_factor = 0.2

        # 关节约束: 5个关节全部归零 (对应 SRDF 中 "up" group_state)
        con = Constraints()
        for jname in ['Arm1_Joint', 'Arm2_Joint', 'Arm3_Joint',
                       'Arm4_Joint', 'Arm5_Joint']:
            jc = JointConstraint()
            jc.joint_name = jname
            jc.position = 0.0
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            con.joint_constraints.append(jc)
        mpr.goal_constraints.append(con)

        move_goal = MoveGroup.Goal()
        move_goal.request = mpr
        move_goal.planning_options = PlanningOptions()
        move_goal.planning_options.plan_only = False
        move_goal.planning_options.replan = False

        try:
            gh_future = self._move_client.send_goal_async(move_goal)
            deadline = time.monotonic() + 10.0
            while not gh_future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if not gh_future.done():
                self.get_logger().warn('Home: goal send timed out')
                return
            goal_handle = gh_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().warn('Home: goal rejected')
                return
            result_future = goal_handle.get_result_async()
            deadline = time.monotonic() + 30.0
            while not result_future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if result_future.done():
                ec = result_future.result().result.error_code.val
                if ec == MoveItErrorCodes.SUCCESS:
                    self.get_logger().info('Arm at home position')
                else:
                    self.get_logger().warn(f'Home: move failed (err={ec})')
            else:
                self.get_logger().warn('Home: execution timed out')
        except Exception as e:
            self.get_logger().error(f'Home: {e}')

    # ------------------------------------------------------------------
    def _build_plan_request(self, target_pose: Pose) -> GetMotionPlan.Request:
        """构建 MoveIt 运动规划请求.

        约束类型: PositionConstraint (SPHERE 包围体)
          - link_name = Gripping_point_Link  (末端执行器)
          - 约束区域 = 以目标位置为球心, goal_position_tolerance 为半径的球体
          - 仅约束位置, 不约束朝向 (配合 kinematics.yaml 中 position_only_ik: true)
        """
        group = self.get_parameter('planning_group').value

        mpr = MotionPlanRequest()
        mpr.group_name = group
        mpr.num_planning_attempts = self.get_parameter(
            'planning_attempts').value
        mpr.allowed_planning_time = 5.0
        mpr.max_velocity_scaling_factor = self.get_parameter(
            'max_velocity_scaling').value
        mpr.max_acceleration_scaling_factor = self.get_parameter(
            'max_acceleration_scaling').value

        # ── 位置约束 ──────────────────────────────────────────
        # 目标: Gripping_point_Link 到达指定 3D 位置
        # 约束区域: SPHERE 包围体 (球心=目标位置, 半径=goal_position_tolerance)
        # SRDF 中 arm_group 链: base_link → ... → Gripping_point_Link
        # KDL 会沿此链路求解 Arm1~Arm5 五个关节角
        pc = PositionConstraint()
        pc.header.frame_id = 'base_link'
        pc.link_name = 'Gripping_point_Link'
        bv = BoundingVolume()
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.SPHERE
        prim.dimensions = [
            self.get_parameter('goal_position_tolerance').value]
        bv.primitives.append(prim)
        bv_pose = Pose()
        bv_pose.position = target_pose.position
        bv_pose.orientation.w = 1.0
        bv.primitive_poses.append(bv_pose)
        pc.constraint_region = bv
        pc.weight = 1.0

        con = Constraints()
        con.position_constraints.append(pc)
        mpr.goal_constraints.append(con)

        req = GetMotionPlan.Request()
        req.motion_plan_request = mpr
        return req

    # ------------------------------------------------------------------
    # /plan_inspection 服务回调
    # 遍历所有视点, 变换到世界坐标, 逐个调用 GetMotionPlan 检查可达性
    # 返回 JSON: {ok: N, total: M, details: [{id, index, reachable}]}
    # ------------------------------------------------------------------
    def _plan_cb(self, request, response):
        self._trajectories.clear()
        self._target_poses.clear()
        self._ee_targets.clear()

        for vp in self.viewpoints:
            pos_w, ld_w = transform_viewpoint_to_world(
                vp, self.model_pose_matrix)
            T_cam = viewpoint_to_camera_pose(pos_w, ld_w)
            self._target_poses.append(T_cam)
            # 直接用视点世界坐标位置作为末端目标
            # (不再经过 camera_pose_to_ee_position 转换, 简化计算链路)
            self._ee_targets.append(pos_w.copy())

        self._publish_targets()

        if not self._plan_srv.service_is_ready():
            n = len(self._target_poses)
            response.success = True
            response.message = (
                f'Computed {n} target poses (plan service not ready)')
            return response

        ok = 0
        for i, ee_pos in enumerate(self._ee_targets):
            vp = self.viewpoints[i]

            target = Pose()
            target.position.x = float(ee_pos[0])
            target.position.y = float(ee_pos[1])
            target.position.z = float(ee_pos[2])
            target.orientation.w = 1.0

            srv_req = self._build_plan_request(target)

            try:
                srv_resp = self._plan_srv.call(srv_req)
                ec = srv_resp.motion_plan_response.error_code.val
                if ec == MoveItErrorCodes.SUCCESS:
                    self._trajectories.append(
                        srv_resp.motion_plan_response.trajectory)
                    ok += 1
                    self.get_logger().info(
                        f'VP {vp["id"]}: plan OK  '
                        f'ee=({ee_pos[0]:.4f}, {ee_pos[1]:.4f}, {ee_pos[2]:.4f})')
                else:
                    self._trajectories.append(None)
                    self.get_logger().warn(
                        f'VP {vp["id"]}: plan FAIL err={ec} '
                        f'ee=({ee_pos[0]:.4f}, {ee_pos[1]:.4f}, {ee_pos[2]:.4f})')
            except Exception as e:
                self._trajectories.append(None)
                self.get_logger().warn(f'VP {vp["id"]}: {e}')

        details = []
        for idx, traj in enumerate(self._trajectories):
            details.append({
                'id': self.viewpoints[idx]['id'],
                'index': idx,
                'reachable': traj is not None,
            })

        response.success = ok > 0
        response.message = json.dumps({
            'ok': ok,
            'total': len(self.viewpoints),
            'details': details,
        })
        self.get_logger().info(f'Planned {ok}/{len(self.viewpoints)} viewpoints')
        return response

    # ------------------------------------------------------------------
    # /execute_viewpoint_cmd 话题回调 — 执行单个视点
    # 使用 MoveGroup Action (plan_only=False): 从当前关节状态原子化地规划+执行
    # 比先 plan 再 execute 分步执行更安全，避免起始状态偏移 (err=-4)
    # ------------------------------------------------------------------
    def _execute_single_cb(self, msg):
        index = msg.data

        if self._executing:
            result = json.dumps({
                'index': index, 'success': False,
                'message': 'Busy executing another viewpoint'})
            self._vp_result_pub.publish(String(data=result))
            return

        if index < 0 or index >= len(self._ee_targets):
            result = json.dumps({
                'index': index, 'success': False,
                'message': f'Invalid VP index {index}'})
            self._vp_result_pub.publish(String(data=result))
            return

        if not self._move_client.server_is_ready():
            result = json.dumps({
                'index': index, 'success': False,
                'message': 'MoveGroup action not available'})
            self._vp_result_pub.publish(String(data=result))
            return

        self._executing = True  # 互斥标志: 防止并发执行导致 PREEMPTED (err=-7)
        vp_id = self.viewpoints[index]['id']
        self.get_logger().info(
            f'Executing VP {vp_id} (index {index}) via MoveGroup action...')

        try:
            # 取出该视点的世界坐标位置作为末端目标
            ee_pos = self._ee_targets[index]

            target = Pose()
            target.position.x = float(ee_pos[0])
            target.position.y = float(ee_pos[1])
            target.position.z = float(ee_pos[2])
            target.orientation.w = 1.0

            # 复用 _build_plan_request 构建 PositionConstraint 请求
            plan_req = self._build_plan_request(target).motion_plan_request

            # MoveGroup.Goal: plan_only=False → move_group 会自动从当前状态规划并执行
            # replan=True → 执行中遇到障碍可自动重新规划 (最多 3 次)
            move_goal = MoveGroup.Goal()
            move_goal.request = plan_req
            move_goal.planning_options = PlanningOptions()
            move_goal.planning_options.plan_only = False
            move_goal.planning_options.replan = True
            move_goal.planning_options.replan_attempts = 3

            gh_future = self._move_client.send_goal_async(move_goal)
            deadline = time.monotonic() + 10.0
            while not gh_future.done() and time.monotonic() < deadline:
                time.sleep(0.05)

            if not gh_future.done():
                result = json.dumps({
                    'index': index, 'success': False,
                    'message': f'VP {vp_id}: goal send timed out'})
            else:
                goal_handle = gh_future.result()
                if goal_handle is None or not goal_handle.accepted:
                    result = json.dumps({
                        'index': index, 'success': False,
                        'message': f'VP {vp_id}: goal rejected'})
                else:
                    result_future = goal_handle.get_result_async()
                    deadline = time.monotonic() + 60.0
                    while not result_future.done() and time.monotonic() < deadline:
                        time.sleep(0.05)

                    if not result_future.done():
                        goal_handle.cancel_goal_async()
                        result = json.dumps({
                            'index': index, 'success': False,
                            'message': f'VP {vp_id}: execution timed out'})
                    else:
                        move_result = result_future.result()
                        ec = move_result.result.error_code.val
                        if ec == MoveItErrorCodes.SUCCESS:
                            result = json.dumps({
                                'index': index, 'success': True,
                                'message': f'VP {vp_id}: executed successfully'})
                        else:
                            result = json.dumps({
                                'index': index, 'success': False,
                                'message': f'VP {vp_id}: failed (err={ec})'})
        except Exception as e:
            result = json.dumps({
                'index': index, 'success': False,
                'message': f'VP {vp_id}: {e}'})
        finally:
            self._executing = False

        self._vp_result_pub.publish(String(data=result))
        self.get_logger().info(json.loads(result)['message'])

    def _publish_targets(self):
        pa = PoseArray()
        pa.header.frame_id = 'base_link'
        pa.header.stamp = self.get_clock().now().to_msg()
        for T in self._target_poses:
            pos, quat = matrix_to_pose_values(T)
            p = Pose()
            p.position.x = float(pos[0])
            p.position.y = float(pos[1])
            p.position.z = float(pos[2])
            p.orientation.x = float(quat[0])
            p.orientation.y = float(quat[1])
            p.orientation.z = float(quat[2])
            p.orientation.w = float(quat[3])
            pa.poses.append(p)
        self._targets_pub.publish(pa)


def main(args=None):
    rclpy.init(args=args)
    node = InspectionPlanner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()

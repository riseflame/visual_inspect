"""
RViz2 可视化节点 — 发布检测模型与视点标记

10Hz 周期性发布:
  1. TF: base_link → model_frame (模型在世界中的位姿)
  2. Marker: /model_mesh — STL 网格 (灰色半透明)
  3. MarkerArray: /viewpoint_markers — 绿色箭头(3cm) + 白色 ID 标签

响应 /model_pose 话题动态更新模型位置.
"""

import os

import numpy as np
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

from visual_inspect.viewpoint_utils import (
    load_viewpoints,
    pose_msg_to_matrix,
    rotation_matrix_to_quaternion,
)


class ModelVisualizer(Node):
    """加载 STL 模型和视点数据, 在 RViz2 中渲染可视化."""

    def __init__(self):
        super().__init__('model_visualizer')

        pkg_share = get_package_share_directory('visual_inspect')

        self.declare_parameter(
            'json_path',
            os.path.join(pkg_share, 'resource', 'rocket.json'))
        self.declare_parameter(
            'stl_mesh_uri',
            'package://visual_inspect/resource/Rocket_Verns_2.stl')
        self.declare_parameter('model_scale', 0.001)  # STL is in mm

        json_path = self.get_parameter('json_path').value
        self.stl_mesh_uri = self.get_parameter('stl_mesh_uri').value
        self.model_scale = self.get_parameter('model_scale').value

        self.metadata, self.viewpoints = load_viewpoints(json_path)
        self.get_logger().info(f'Loaded {len(self.viewpoints)} viewpoints')

        # Initial model position from parameters (same as planner/dashboard)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.18)
        self.declare_parameter('initial_z', 0.065)

        self.model_pose_matrix = np.eye(4)
        self.model_pose_matrix[0, 3] = self.get_parameter('initial_x').value
        self.model_pose_matrix[1, 3] = self.get_parameter('initial_y').value
        self.model_pose_matrix[2, 3] = self.get_parameter('initial_z').value

        # Publishers
        self.mesh_pub = self.create_publisher(Marker, '/model_mesh', 10)
        self.vp_pub = self.create_publisher(
            MarkerArray, '/viewpoint_markers', 10)

        # Subscriber
        self.pose_sub = self.create_subscription(
            PoseStamped, '/model_pose', self._model_pose_cb, 10)

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Periodic publish at 10 Hz
        self.timer = self.create_timer(0.1, self._publish_all)

    # ------------------------------------------------------------------
    def _model_pose_cb(self, msg):
        p = msg.pose.position
        o = msg.pose.orientation
        self.model_pose_matrix = pose_msg_to_matrix(
            [p.x, p.y, p.z], [o.x, o.y, o.z, o.w])

    # ------------------------------------------------------------------
    def _publish_all(self):
        stamp = self.get_clock().now().to_msg()
        self._broadcast_tf(stamp)
        self._publish_mesh(stamp)
        self._publish_viewpoints(stamp)

    # ------------------------------------------------------------------
    def _broadcast_tf(self, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'model_frame'

        pos = self.model_pose_matrix[:3, 3]
        q = rotation_matrix_to_quaternion(self.model_pose_matrix[:3, :3])

        t.transform.translation.x = float(pos[0])
        t.transform.translation.y = float(pos[1])
        t.transform.translation.z = float(pos[2])
        t.transform.rotation.x = float(q[0])
        t.transform.rotation.y = float(q[1])
        t.transform.rotation.z = float(q[2])
        t.transform.rotation.w = float(q[3])

        self.tf_broadcaster.sendTransform(t)

    # ------------------------------------------------------------------
    def _publish_mesh(self, stamp):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'model_frame'
        m.ns = 'model'
        m.id = 0
        m.type = Marker.MESH_RESOURCE
        m.action = Marker.ADD
        m.mesh_resource = self.stl_mesh_uri

        s = self.model_scale
        m.scale.x = s
        m.scale.y = s
        m.scale.z = s

        m.pose.orientation.w = 1.0

        m.color.r = 0.7
        m.color.g = 0.7
        m.color.b = 0.7
        m.color.a = 0.8

        self.mesh_pub.publish(m)

    # ------------------------------------------------------------------
    def _publish_viewpoints(self, stamp):
        R = self.model_pose_matrix[:3, :3]
        t = self.model_pose_matrix[:3, 3]

        ma = MarkerArray()
        for vp in self.viewpoints:
            pos_w = R @ vp['position'] + t
            ld_w = R @ vp['look_dir']
            ld_w /= np.linalg.norm(ld_w)

            # Arrow: start → end
            arrow = Marker()
            arrow.header.stamp = stamp
            arrow.header.frame_id = 'base_link'
            arrow.ns = 'viewpoints'
            arrow.id = vp['id']
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD

            start = Point(x=float(pos_w[0]),
                          y=float(pos_w[1]),
                          z=float(pos_w[2]))
            end_pos = pos_w + ld_w * 0.03  # 3 cm arrow
            end = Point(x=float(end_pos[0]),
                        y=float(end_pos[1]),
                        z=float(end_pos[2]))
            arrow.points = [start, end]

            arrow.scale.x = 0.004   # shaft diameter
            arrow.scale.y = 0.008   # head diameter
            arrow.scale.z = 0.0     # auto head length

            arrow.color.g = 1.0
            arrow.color.a = 0.9

            ma.markers.append(arrow)

            # ID label
            txt = Marker()
            txt.header.stamp = stamp
            txt.header.frame_id = 'base_link'
            txt.ns = 'vp_labels'
            txt.id = vp['id']
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = float(pos_w[0])
            txt.pose.position.y = float(pos_w[1])
            txt.pose.position.z = float(pos_w[2]) + 0.012
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.007
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 0.8
            txt.text = str(vp['id'])

            ma.markers.append(txt)

        self.vp_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = ModelVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

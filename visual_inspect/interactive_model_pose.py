"""Interactive marker node for setting the inspection model pose in RViz2."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import (
    InteractiveMarker,
    InteractiveMarkerControl,
    Marker,
)
from interactive_markers import InteractiveMarkerServer


class InteractiveModelPose(Node):

    def __init__(self):
        super().__init__('interactive_model_pose')

        self.declare_parameter('initial_x', 0.15)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_z', 0.05)
        self.declare_parameter('enable_rotation', True)

        ix = self.get_parameter('initial_x').value
        iy = self.get_parameter('initial_y').value
        iz = self.get_parameter('initial_z').value
        self.enable_rotation = self.get_parameter('enable_rotation').value

        self.pose_pub = self.create_publisher(PoseStamped, '/model_pose', 10)
        self.server = InteractiveMarkerServer(self, 'model_pose_marker')

        int_marker = self._build_marker(ix, iy, iz)
        self.server.insert(int_marker,
                           feedback_callback=self._feedback_cb)
        self.server.applyChanges()

        # Publish initial pose immediately
        self._publish_pose(int_marker.pose)
        self.get_logger().info('Interactive model pose marker ready')

    # ------------------------------------------------------------------
    def _build_marker(self, x, y, z):
        im = InteractiveMarker()
        im.header.frame_id = 'base_link'
        im.name = 'model_pose'
        im.description = 'Drag to position the inspection model'
        im.scale = 0.08

        im.pose.position.x = x
        im.pose.position.y = y
        im.pose.position.z = z
        im.pose.orientation.w = 1.0

        # Visual: small orange cube
        box = Marker()
        box.type = Marker.CUBE
        box.scale.x = 0.025
        box.scale.y = 0.025
        box.scale.z = 0.025
        box.color.r = 1.0
        box.color.g = 0.5
        box.color.a = 0.7

        vis_ctrl = InteractiveMarkerControl()
        vis_ctrl.always_visible = True
        vis_ctrl.markers.append(box)
        im.controls.append(vis_ctrl)

        # 6‑DOF controls (3 translate, optionally 3 rotate)
        axes = [
            ('move_x', 1.0, 0.0, 0.0),
            ('move_y', 0.0, 1.0, 0.0),
            ('move_z', 0.0, 0.0, 1.0),
        ]
        for name, ax, ay, az in axes:
            c = InteractiveMarkerControl()
            c.name = name
            c.orientation.w = 1.0
            c.orientation.x = ax
            c.orientation.y = ay
            c.orientation.z = az
            c.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            im.controls.append(c)

            if self.enable_rotation:
                r = InteractiveMarkerControl()
                r.name = name.replace('move', 'rotate')
                r.orientation.w = 1.0
                r.orientation.x = ax
                r.orientation.y = ay
                r.orientation.z = az
                r.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
                im.controls.append(r)

        return im

    # ------------------------------------------------------------------
    def _feedback_cb(self, feedback):
        self._publish_pose(feedback.pose)

    def _publish_pose(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose = pose
        self.pose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = InteractiveModelPose()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

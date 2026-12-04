"""wrist_3_link -> camera optical frame (mount values from lab5/lab7).

child_frame is the color frame for ArUco, the depth frame for the point cloud.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


class CameraMountTF(Node):
    def __init__(self):
        super().__init__('camera_mount_tf')
        self.br = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'wrist_3_link'
        self.declare_parameter('child_frame', 'camera_color_optical_frame')
        t.child_frame_id = self.get_parameter('child_frame').value
        t.transform.translation.x = -0.025
        t.transform.translation.y = 0.13
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0
        self.br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = CameraMountTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

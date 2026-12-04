"""wrist_3_link -> camera_depth_optical_frame, same as lab5.

Resent at 20 Hz: the RealSense driver also publishes a parent for this frame.
child_frame is only changed by the launch file in detector:=tag mode.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


class ConstantTransformPublisher(Node):
    def __init__(self):
        super().__init__('constant_tf_publisher')
        self.br = StaticTransformBroadcaster(self)
        self.declare_parameter('child_frame', 'camera_depth_optical_frame')
        self.transform = TransformStamped()
        self.transform.header.frame_id = 'wrist_3_link'
        self.transform.child_frame_id = self.get_parameter('child_frame').value
        self.transform.transform.translation.x = -0.025
        self.transform.transform.translation.y = 0.13
        self.transform.transform.translation.z = 0.0
        self.transform.transform.rotation.w = 1.0  # no rotation
        self.create_timer(0.05, self.broadcast_tf)

    def broadcast_tf(self):
        self.transform.header.stamp = self.get_clock().now().to_msg()
        self.br.sendTransform(self.transform)


def main(args=None):
    rclpy.init(args=args)
    node = ConstantTransformPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

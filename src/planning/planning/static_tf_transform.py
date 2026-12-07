"""wrist_3_link -> both RealSense optical frames, resent at 20 Hz as in lab5/lab7.

Depth (point cloud, color detector) and color (images, ArUco tags) get the same
mount values. The RealSense driver also publishes parents for these frames, which
is why this keeps resending.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

CAMERA_FRAMES = ('camera_depth_optical_frame', 'camera_color_optical_frame')


def mount_transform(child):
    t = TransformStamped()
    t.header.frame_id = 'wrist_3_link'
    t.child_frame_id = child
    t.transform.translation.x = -0.025
    t.transform.translation.y = 0.13
    t.transform.translation.z = 0.0
    t.transform.rotation.w = 1.0  # no rotation
    return t


class ConstantTransformPublisher(Node):
    def __init__(self):
        super().__init__('constant_tf_publisher')
        self.br = StaticTransformBroadcaster(self)
        self.transforms = [mount_transform(child) for child in CAMERA_FRAMES]
        self.create_timer(0.05, self.broadcast_tf)

    def broadcast_tf(self):
        now = self.get_clock().now().to_msg()
        for t in self.transforms:
            t.header.stamp = now
        # one message with both: a static broadcaster keeps only what it last sent
        self.br.sendTransform(self.transforms)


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

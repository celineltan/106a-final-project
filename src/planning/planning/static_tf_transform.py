"""Attach the RealSense TF tree using the depth optical mount calibration."""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener


class ConstantTransformPublisher(Node):
    def __init__(self):
        super().__init__('constant_tf_publisher')
        self.br = StaticTransformBroadcaster(self)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.timer = self.create_timer(0.2, self.broadcast_tf)

    def broadcast_tf(self):
        try:
            optical_from_camera = self.buffer.lookup_transform(
                'camera_depth_optical_frame', 'camera_link', Time()).transform
        except TransformException:
            self.get_logger().info('Waiting for RealSense depth optical TF',
                                   throttle_duration_sec=5.0)
            return

        # Compose wrist <- depth optical <- camera_link. The original wrist
        # calibration has identity rotation, so only its translation is added.
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'wrist_3_link'
        transform.child_frame_id = 'camera_link'
        offset = optical_from_camera.translation
        mount = transform.transform.translation
        mount.x = -0.025 + offset.x
        mount.y = 0.13 + offset.y
        mount.z = offset.z
        transform.transform.rotation = optical_from_camera.rotation
        self.br.sendTransform(transform)
        self.timer.cancel()
        self.get_logger().info('Attached RealSense camera_link to wrist_3_link')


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

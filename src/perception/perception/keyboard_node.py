"""Type a button number, publish it. For testing the arm without gestures."""
import rclpy
from std_msgs.msg import Int32


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('keyboard')
    pub = node.create_publisher(Int32, '/button_command', 10)
    try:
        while rclpy.ok():
            text = input('button number (q to quit): ').strip()
            if text == 'q':
                break
            if text.isdigit():
                pub.publish(Int32(data=int(text)))
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

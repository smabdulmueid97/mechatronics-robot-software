"""ROS 2 example node. Needs a ROS 2 install with rclpy. Not run in CI."""

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Pose2D
except ImportError:
    rclpy = None


def main():
    if rclpy is None:
        print("Install ROS 2 first, then source its setup file.")
        return
    rclpy.init()
    node = Node("pose_subscriber")

    def callback(msg):
        node.get_logger().info(f"x={msg.x:.2f} y={msg.y:.2f} theta={msg.theta:.2f}")

    node.create_subscription(Pose2D, "robot_pose", callback, 10)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

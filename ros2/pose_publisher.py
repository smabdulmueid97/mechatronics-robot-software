"""ROS 2 example node. Needs a ROS 2 install with rclpy. Not run in CI."""

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Pose2D
except ImportError:  # Guarded so the file can be read without ROS 2.
    rclpy = None


def main():
    if rclpy is None:
        print("Install ROS 2 first, then source its setup file.")
        return
    rclpy.init()
    node = Node("pose_publisher")
    publisher = node.create_publisher(Pose2D, "robot_pose", 10)
    msg = Pose2D(x=0.5, y=0.0, theta=0.0)
    publisher.publish(msg)
    node.get_logger().info("published one pose")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

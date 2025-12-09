#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Int32

class RobotState:
    ON_ROAD = 0
    ON_TRAM = 1

class TestVisualization(Node):
    def __init__(self):
        super().__init__('test_visualization')
        # Publishers
        self.map_pub = self.create_publisher(MarkerArray, '/map_layers', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/map_matched_pose', 10)
        self.gps_pub = self.create_publisher(Marker, '/raw_gps_points', 10)
        self.state_pub = self.create_publisher(Int32, '/robot_state', 10)
        self.state_marker_pub = self.create_publisher(Marker, '/robot_state_marker', 10)

        # Publish test data
        self.publish_test_data()

    def publish_test_data(self):
        # Publish a simple "map" (2 tram lines and 2 roads)
        tram_line1 = [Point(x=0.0, y=0.0), Point(x=5.0, y=0.0), Point(x=10.0, y=0.0)]
        tram_line2 = [Point(x=0.0, y=2.0), Point(x=5.0, y=2.0), Point(x=10.0, y=2.0)]
        road_line1 = [Point(x=0.0, y=-2.0), Point(x=5.0, y=-2.0), Point(x=10.0, y=-2.0)]
        road_line2 = [Point(x=0.0, y=4.0), Point(x=5.0, y=4.0), Point(x=10.0, y=4.0)]

        marker_array = MarkerArray()
        # Tram lines (red)
        for i, line in enumerate([tram_line1, tram_line2]):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.2
            marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            marker.points = line
            marker_array.markers.append(marker)
        # Road lines (gray)
        for i, line in enumerate([road_line1, road_line2], start=2):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.1
            marker.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=1.0)
            marker.points = line
            marker_array.markers.append(marker)
        self.map_pub.publish(marker_array)

        # Publish a test robot pose (on tram line)
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.frame_id = "map"
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.pose.pose.position.x = 5.0
        pose_msg.pose.pose.position.y = 0.0
        pose_msg.pose.pose.orientation.w = 1.0
        pose_msg.pose.covariance = [0.1] * 36  # Simple covariance
        self.pose_pub.publish(pose_msg)

        # Publish a test GPS point (near tram line)
        gps_marker = Marker()
        gps_marker.header.frame_id = "map"
        gps_marker.header.stamp = self.get_clock().now().to_msg()
        gps_marker.id = 0
        gps_marker.type = Marker.SPHERE
        gps_marker.action = Marker.ADD
        gps_marker.scale.x = 0.3
        gps_marker.scale.y = 0.3
        gps_marker.scale.z = 0.3
        gps_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        gps_marker.pose.position.x = 5.1
        gps_marker.pose.position.y = 0.1
        self.gps_pub.publish(gps_marker)

        # Publish robot state (ON_TRAM)
        self.state_pub.publish(Int32(data=RobotState.ON_TRAM))
        state_marker = Marker()
        state_marker.header.frame_id = "map"
        state_marker.header.stamp = self.get_clock().now().to_msg()
        state_marker.id = 0
        state_marker.type = Marker.TEXT_VIEW_FACING
        state_marker.action = Marker.ADD
        state_marker.scale.z = 0.5
        state_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        state_marker.pose.position.x = 5.0
        state_marker.pose.position.y = 0.0
        state_marker.pose.position.z = 1.0
        state_marker.text = "TRAM"
        self.state_marker_pub.publish(state_marker)

        self.get_logger().info("Published test visualization data!")

def main(args=None):
    rclpy.init(args=args)
    node = TestVisualization()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

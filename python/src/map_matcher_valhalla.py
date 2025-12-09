import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
import requests
import math

VALHALLA_URL = "http://127.0.0.1:8002/trace_attributes"

class ValhallaMapMatcher(Node):
    def __init__(self):
        super().__init__('valhalla_map_matcher')

        self.gps_sub = self.create_subscription(
            NavSatFix, '/mavs/gps_fix', self.gps_callback, 10)

        self.odom_sub = self.create_subscription(
            Odometry, '/mavs/odometry_true', self.odom_callback, 10)

        self.path_pub = self.create_publisher(Path, '/matched_path', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/matched_pose', 10)

        self.gps_buffer = []
        self.last_x = None
        self.last_y = None

    def gps_callback(self, msg):
        msg.latitude = 47.05961087447362
        msg.longitude = 15.459039031969535

        point = {"lat": msg.latitude, "lon": msg.longitude}
        self.gps_buffer.append(point)

        # limit buffer length
        if len(self.gps_buffer) > 50:
            self.gps_buffer.pop(0)

    def odom_callback(self, msg):
        # Trigger map matching when vehicle moved ~1 meter
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.last_x is None:
            self.last_x, self.last_y = x, y
            return

        # dist = math.sqrt((x - self.last_x)**2 + (y - self.last_y)**2)
    # if dist > 1.0:  # threshold
        self.last_x, self.last_y = x, y
        self.run_map_matching()

    def run_map_matching(self):
        if len(self.gps_buffer) < 2:
            return

        payload = {
            "costing": "auto",
            "shape": self.gps_buffer,
            "shape_match": "map_snap",
            "search_radius": 25
        }

        try:
            resp = requests.post(VALHALLA_URL, json=payload)
            result = resp.json()
        except Exception as e:
            self.get_logger().error(f"Valhalla request failed: {e}")
            return

        if "matched_points" not in result:
            self.get_logger().warn("No matched_points in Valhalla response")
            return

        path_msg = Path()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()

        print("response: ")
        print(result)
        
        for p in result["matched_points"]:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = p["lon"]
            ps.pose.position.y = p["lat"]
            path_msg.poses.append(ps)

        self.path_pub.publish(path_msg)

        if path_msg.poses:
            self.pose_pub.publish(path_msg.poses[-1])

def main(args=None):
    rclpy.init(args=args)
    node = ValhallaMapMatcher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()

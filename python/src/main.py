import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
import requests
from pyproj import Transformer, CRS
import polyline
import math
from sensor_msgs.msg import NavSatFix

class ValhallaVisualizer(Node):
    def __init__(self):
        super().__init__('valhalla_visualizer')

        self.gps_history = []          # list of dicts {"lat": ..., "lon": ...}
        self.max_history = 20          # last 20 fixes
        self.create_subscription(NavSatFix, '/simulated_gps_route', self.gps_callback, 10)

        self.marker_pub = self.create_publisher(MarkerArray, '/valhalla_edges', 10)

        crs_wgs84 = CRS.from_epsg(4326)
        crs_utm = CRS.from_epsg(32633)
        self.transformer = Transformer.from_crs(crs_wgs84, crs_utm, always_xy=True)

        self.origin_x_utm = None
        self.origin_y_utm = None

        self.base_url = "http://localhost:8002"
        self.trace_url = f"{self.base_url}/trace_attributes"
        self.locate_url = f"{self.base_url}/locate"
        self.candidate_radius_m = 100.0

        self.timer = self.create_timer(1.0, self.query_and_publish_edges)

    def gps_callback(self, msg: NavSatFix):
            self.gps_history.append({"lat": msg.latitude, "lon": msg.longitude})
            if len(self.gps_history) > self.max_history:
                self.gps_history.pop(0)


    def query_and_publish_edges(self):
        # Not enough points yet to query Valhalla
        if len(self.gps_history) < 2:
            return

        shape = list(self.gps_history)

        trace_payload = {
            "costing": "auto",
            "shape": shape,
            "shape_match": "map_snap",
            "search_radius": 25
        }

        response = requests.post(self.trace_url, json=trace_payload).json()
        locate_payload = {
            "verbose": True,
            "locations": [
                {
                    "lat": s["lat"],
                    "lon": s["lon"],
                    "radius": self.candidate_radius_m
                }
                for s in shape
            ],
            "costing": "auto"
        }
        response_candidate = requests.post(self.locate_url, json=locate_payload).json()
        self.get_logger().info(f"Valhalla response edges: {len(response.get('edges', []))}")
        self.get_logger().info(f"Valhalla matched_points: {len(response.get('matched_points', []))}")
        self.get_logger().info(f"Candidate edges: {len(response_candidate)}")
        decoded_shape = polyline.decode(response['shape'], precision=6)
        self.get_logger().info(f"Decoded shape points: {len(decoded_shape)}")
        self.get_logger().info(f"Decoded shape points: {len(decoded_shape)}")

        trace_edges = response.get("edges", [])
        matched_points = response.get("matched_points", [])

        marker_array = MarkerArray()
        marker_id = 0

        seen_shapes = set()

        for loc_idx, loc_result in enumerate(response_candidate):
            edges = loc_result.get("edges", [])
            self.get_logger().info(
                f"locate: location {loc_idx} has {len(edges)} candidate edges"
            )

            for edge in edges:
                edge_info = edge.get("edge_info", {})
                shape_enc = edge_info.get("shape")
                way_id = edge_info.get("way_id")

                if not shape_enc:
                    continue

                # De-duplicate by encoded shape string
                if shape_enc in seen_shapes:
                    continue
                seen_shapes.add(shape_enc)

                candidate_shape = polyline.decode(shape_enc, precision=6)

                local_points = []
                last_pt = None
                for lat, lon in candidate_shape:
                    x_local, y_local = self.lonlat_to_local(lon, lat)
                    self.get_logger().info(
                        f"locate edge way_id={way_id}: lat={lat}, lon={lon} -> local=({x_local}, {y_local})"
                    )

                    if last_pt is not None:
                        dx = x_local - last_pt[0]
                        dy = y_local - last_pt[1]
                        if abs(dx) < 1e-3 and abs(dy) < 1e-3:
                            continue

                    local_points.append((x_local, y_local))
                    last_pt = (x_local, y_local)

                if len(local_points) < 2:
                    continue

                marker = Marker()
                marker.header.frame_id = "map"
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns = "valhalla_locate_candidates"
                marker.id = marker_id
                marker_id += 1

                marker.type = Marker.LINE_STRIP
                marker.action = Marker.ADD
                marker.lifetime.sec = 0
                marker.lifetime.nanosec = 0

                marker.scale.x = 0.1  # thinner than main edges
                # cyan-ish color for locate candidates
                marker.color = ColorRGBA(r=0.0, g=1.0, b=1.0, a=0.8)

                for x_local, y_local in local_points:
                    marker.points.append(Point(x=x_local, y=y_local, z=0.0))

                marker_array.markers.append(marker)

        # 2) Draw the road as LINE_STRIP (only edges belonging to our way)
        for edge in trace_edges:
            way_id = edge.get('way_id')

            self.get_logger().info(
                f"Using edge with way_id={way_id}, "
                f"begin_shape_index={edge['begin_shape_index']}, "
                f"end_shape_index={edge['end_shape_index']}"
            )

            begin_idx = edge['begin_shape_index']
            end_idx = edge['end_shape_index']
            edge_shape = decoded_shape[begin_idx:end_idx + 1]

            local_points = []
            last_pt = None

            for lat, lon in edge_shape:
                x_local, y_local = self.lonlat_to_local(lon, lat)
                self.get_logger().info(f"edge point lat={lat}, lon={lon} -> local=({x_local}, {y_local})")

                if last_pt is not None:
                    dx = x_local - last_pt[0]
                    dy = y_local - last_pt[1]
                    if abs(dx) < 1e-3 and abs(dy) < 1e-3:
                        continue

                local_points.append((x_local, y_local))
                last_pt = (x_local, y_local)

            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = f"valhalla_way_{way_id}"
            marker.id = marker_id
            marker_id += 1

            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.lifetime.sec = 0
            marker.lifetime.nanosec = 0

            marker.scale.x = 0.2  # line width
            marker.color = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)  # blue road

            for x_local, y_local in local_points:
                marker.points.append(Point(x=x_local, y=y_local, z=0.0))

            marker_array.markers.append(marker)

        # 3) Draw snapped robot locations as SPHERE_LIST from matched_points
        snapped_history_points = []
        last_snap_xy = None

        for mp in matched_points:
            raw_index = mp.get("edge_index")
            dist_along = mp.get("distance_along_edge", 0.0)

            try:
                edge_index = int(raw_index)
            except (TypeError, ValueError, OverflowError):
                self.get_logger().warn(f"Skipping matched_point with bad edge_index={raw_index!r}")
                continue

            if edge_index < 0 or edge_index >= len(trace_edges):
                self.get_logger().warn(
                    f"Skipping matched_point: edge_index={edge_index} "
                    f"out of range (len(trace_edges)={len(trace_edges)})"
                )
                continue

            edge = trace_edges[edge_index]
            if "begin_shape_index" not in edge or "end_shape_index" not in edge:
                continue

            begin_idx = edge["begin_shape_index"]
            end_idx = edge["end_shape_index"]
            edge_shape_latlon = decoded_shape[begin_idx:end_idx + 1]

            x_local, y_local = self.interpolate_along_edge(edge_shape_latlon, dist_along)
            snapped_history_points.append((x_local, y_local))
            last_snap_xy = (x_local, y_local)

        # 3a) (optional) history of snapped positions as SPHERE_LIST
        if snapped_history_points:
            history_marker = Marker()
            history_marker.header.frame_id = "map"
            history_marker.header.stamp = self.get_clock().now().to_msg()
            history_marker.ns = "valhalla_robot_snap_history"
            history_marker.id = marker_id
            marker_id += 1

            history_marker.type = Marker.SPHERE_LIST
            history_marker.action = Marker.ADD
            history_marker.lifetime.sec = 0
            history_marker.lifetime.nanosec = 0

            history_marker.scale.x = 0.3
            history_marker.scale.y = 0.3
            history_marker.scale.z = 0.3
            history_marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.5)

            for x_local, y_local in snapped_history_points:
                history_marker.points.append(Point(x=x_local, y=y_local, z=0.0))

            marker_array.markers.append(history_marker)

        # 3b) current robot position as a single SPHERE marker (overwrites every time)
        if last_snap_xy is not None:
            x_local, y_local = last_snap_xy

            current_marker = Marker()
            current_marker.header.frame_id = "map"
            current_marker.header.stamp = self.get_clock().now().to_msg()
            current_marker.ns = "valhalla_robot_snap_current"
            current_marker.id = 0
            current_marker.type = Marker.SPHERE
            current_marker.action = Marker.ADD
            current_marker.lifetime.sec = 0
            current_marker.lifetime.nanosec = 0

            current_marker.scale.x = 0.8
            current_marker.scale.y = 0.8
            current_marker.scale.z = 0.8
            current_marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)

            current_marker.pose.position.x = x_local
            current_marker.pose.position.y = y_local
            current_marker.pose.position.z = 0.0

            marker_array.markers.append(current_marker)
        else:
            self.get_logger().warn("No matched_points in Valhalla response.")

        gps_marker = Marker()
        gps_marker.header.frame_id = "map"
        gps_marker.header.stamp = self.get_clock().now().to_msg()
        gps_marker.ns = "valhalla_robot_gps_raw"
        gps_marker.id = marker_id
        marker_id += 1

        gps_marker.type = Marker.SPHERE_LIST
        gps_marker.action = Marker.ADD
        gps_marker.lifetime.sec = 0
        gps_marker.lifetime.nanosec = 0

        gps_marker.scale.x = 0.5
        gps_marker.scale.y = 0.5
        gps_marker.scale.z = 0.5

        # Red = raw GPS reported by robot
        gps_marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)

        for s in shape:
            lat = s["lat"]
            lon = s["lon"]
            x_local, y_local = self.lonlat_to_local(lon, lat)
            self.get_logger().info(
                f"raw GPS lat={lat}, lon={lon} -> local=({x_local}, {y_local})"
            )
            gps_marker.points.append(Point(x=x_local, y=y_local, z=0.0))

        marker_array.markers.append(gps_marker)

        self.marker_pub.publish(marker_array)

    def lonlat_to_utm(self, lon, lat):
        try:
            return self.transformer.transform(lon, lat)
        except Exception as e:
            self.get_logger().error(f"Failed to transform {lon}, {lat}: {e}")
            return 0.0, 0.0

    def lonlat_to_local(self, lon, lat):
        x_utm, y_utm = self.lonlat_to_utm(lon, lat)

        if self.origin_x_utm is None or self.origin_y_utm is None:
            self.origin_x_utm = x_utm
            self.origin_y_utm = y_utm
            self.get_logger().info(
                f"Setting local map origin at UTM ({self.origin_x_utm}, {self.origin_y_utm})"
            )

        x_local = x_utm - self.origin_x_utm
        y_local = y_utm - self.origin_y_utm
        return x_local, y_local


    def interpolate_along_edge(self, edge_shape_latlon, distance_along_edge):
        """
        edge_shape_latlon: list[(lat, lon)] for this edge (as returned from decoded_shape slice)
        distance_along_edge: float in [0, 1] from Valhalla matched_points

        Returns: (x_local, y_local) of the snapped point along this edge in the local 'map' frame.
        """
        # Convert to local coordinates first
        local_pts = []
        for lat, lon in edge_shape_latlon:
            x, y = self.lonlat_to_local(lon, lat)
            local_pts.append((x, y))

        if len(local_pts) == 0:
            return 0.0, 0.0
        if len(local_pts) == 1:
            return local_pts[0]

        # Compute segment lengths
        seg_lengths = []
        total_len = 0.0
        for i in range(len(local_pts) - 1):
            x0, y0 = local_pts[i]
            x1, y1 = local_pts[i + 1]
            dx = x1 - x0
            dy = y1 - y0
            L = math.hypot(dx, dy)
            seg_lengths.append(L)
            total_len += L

        if total_len == 0.0:
            # Degenerate edge, just use first point
            return local_pts[0]

        # Clamp distance_along_edge to [0,1]
        t = max(0.0, min(1.0, distance_along_edge))
        target_len = t * total_len

        # Walk along segments until we hit target_len
        acc = 0.0
        for i, seg_len in enumerate(seg_lengths):
            if acc + seg_len >= target_len:
                # Fraction along this segment
                remain = target_len - acc
                if seg_len == 0.0:
                    return local_pts[i]
                alpha = remain / seg_len
                x0, y0 = local_pts[i]
                x1, y1 = local_pts[i + 1]
                x_snap = x0 + alpha * (x1 - x0)
                y_snap = y0 + alpha * (y1 - y0)
                return x_snap, y_snap
            acc += seg_len

        # If something goes wrong with floating point, return last point
        return local_pts[-1]


def main(args=None):
    rclpy.init(args=args)
    node = ValhallaVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

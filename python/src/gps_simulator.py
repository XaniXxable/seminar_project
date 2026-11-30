#!/usr/bin/env python3
import json
import math
import os
import random
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Tuple

import polyline
import rclpy
import requests
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from pyproj import CRS, Transformer
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Header


@dataclass
class GpsLogRecord:
    lat_true: float
    lon_true: float
    lat: float
    lon: float
    alt: float
    cov_xx: float
    cov_yy: float
    ts_unix_ns: int

    def append_jsonl(self, file_path: Path) -> None:
        file_path.parent.mkdir(parents=True, exist_ok=True)
        line = json.dumps(asdict(self), ensure_ascii=False) + "\n"
        with file_path.open("a", encoding="utf-8") as f:
            f.write(line)
            f.flush()
            os.fsync(f.fileno())


class RouteGpsSimulator(Node):
    """
    GPS simulator that follows a Valhalla route:
      - calls /route once to get a polyline along the road network
      - moves along that polyline at constant speed
      - publishes noisy NavSatFix on /simulated_gps_route
    """

    _EPS = 1e-4

    def __init__(self):
        random.seed(1234)
        super().__init__("route_gps_simulator")

        self.gps_noise_topic = "/simulated_gps_route"
        self.gps_truth_topic = "/truth_gps_route"
        self.gps_pose_topic = "/gps_pose"

        # --- Publishers ---
        self.pub_fix_noisy = self.create_publisher(NavSatFix, self.gps_noise_topic, 10)
        self.pub_fix_truth = self.create_publisher(NavSatFix, self.gps_truth_topic, 10)
        self.pub_gps_pose = self.create_publisher(
            PoseWithCovarianceStamped, self.gps_pose_topic, 10
        )

        # Valhalla
        self.base_url = "http://localhost:8002"
        self.route_url = f"{self.base_url}/route"

        self.start_lat, self.start_lon = 47.058275, 15.455773
        self.end_lat, self.end_lon = 47.060892, 15.460843

        self.update_rate_hz = 2.0
        self.speed_mps = 1.0  # robot "speed" along route

        # {1,2,4,8,16} noise level (meters, 1-sigma)
        self.sigma_m = 16
        self._save_loc = Path.cwd().joinpath(
            f"resources/output/std_{self.sigma_m}_m/gps_simulation.jsonl"
        )

        self.route_latlon = []
        self.route_seg_len = []
        self.route_total_len = 0.0

        # --- Coordinate transform WGS84 -> UTM (EPSG:32633) ---
        crs_wgs84 = CRS.from_epsg(4326)
        crs_utm = CRS.from_epsg(32633)
        self.transformer = Transformer.from_crs(crs_wgs84, crs_utm, always_xy=True)
        self.transformer_inv = Transformer.from_crs(crs_utm, crs_wgs84, always_xy=True)

        # Build route once
        self._build_route()

        if self.route_total_len <= 0.0:
            self.get_logger().error("No valid route, simulator will not publish.")
            return

        # distance travelled along route [0, route_total_len]
        self.s = 0.0

        self.timer = self.create_timer(1.0 / self.update_rate_hz, self.timer_callback)

        self.get_logger().info(
            f"Route GPS simulator started. Route length ~{self.route_total_len:.1f} m"
        )

    def _build_route(self):
        """
        Call Valhalla /route and decode the polyline into route_latlon,
        then precompute segment lengths in meters.
        """
        payload = {
            "locations": [
                {"lat": self.start_lat, "lon": self.start_lon},
                {"lat": self.end_lat, "lon": self.end_lon},
            ],
            "costing": "pedestrian",
        }

        try:
            resp = requests.post(self.route_url, json=payload).json()
        except Exception as e:
            self.get_logger().error(f"Failed to call Valhalla /route: {e}")
            return

        try:
            shape_enc = resp["trip"]["legs"][0]["shape"]
        except Exception as e:
            self.get_logger().error(f"Unexpected /route response format: {e} / {resp}")
            return

        coords = polyline.decode(shape_enc, precision=6)
        if len(coords) < 2:
            self.get_logger().error("Decoded route has fewer than 2 points.")
            return

        self.route_latlon = coords

        # Precompute segment lengths in meters using simple equirectangular approx
        self.route_seg_len = []
        total = 0.0
        for i in range(len(coords) - 1):
            lat1, lon1 = coords[i]
            lat2, lon2 = coords[i + 1]
            L = self._approx_distance_m(lat1, lon1, lat2, lon2)
            self.route_seg_len.append(L)
            total += L

        self.route_total_len = total

    def timer_callback(self):
        if self.route_total_len <= 0.0:
            return

        dt = 1.0 / self.update_rate_hz
        self.s += self.speed_mps * dt

        if self.s > self.route_total_len:
            self.s -= self.route_total_len

        lat_true, lon_true = self._interpolate_route(self.s)

        # Calculate meters per degree for latitude and longitude
        meters_per_deg_lat = 111_320.0
        meters_per_deg_lon = 111_320.0 * math.cos(math.radians(lat_true))

        # Calculate standard deviations for noise
        sigma_lat = self.sigma_m / meters_per_deg_lat
        sigma_lon = self.sigma_m / meters_per_deg_lon

        lat_noisy = lat_true + random.gauss(0.0, sigma_lat)
        lon_noisy = lon_true + random.gauss(0.0, sigma_lon)

        stamp = self.get_clock().now().to_msg()

        noisy_msg = self._generate_navsat_msg(
            lat_noisy, lon_noisy, stamp, sigma_m=self.sigma_m
        )
        self.pub_fix_noisy.publish(noisy_msg)

        x_utm, y_utm = self._lonlat_to_utm(lon_noisy, lat_noisy)

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = "map"
        pose_msg.pose.pose.position.x = x_utm
        pose_msg.pose.pose.position.y = y_utm
        pose_msg.pose.pose.position.z = 0.0
        pose_msg.pose.pose.orientation.w = 1.0  # identity; you only fuse x/y

        Rxx = float(self.sigma_m) ** 2
        Ryy = float(self.sigma_m) ** 2
        pose_msg.pose.covariance = self._pose_cov6_from_xy(Rxx, Ryy)

        self.pub_gps_pose.publish(pose_msg)

        truth_msg = self._generate_navsat_msg(lat_true, lon_true, stamp, sigma_m=0.0)
        # set truth covariance to tiny epsilon
        truth_msg.position_covariance = [
            self._EPS,
            0.0,
            0.0,
            0.0,
            self._EPS,
            0.0,
            0.0,
            0.0,
            100.0**2,
        ]
        self.pub_fix_truth.publish(truth_msg)

        ts_sec = int(stamp.sec)
        ts_nsec = int(stamp.nanosec)
        ts_unix_ns = ts_sec * 1_000_000_000 + ts_nsec

        rec = GpsLogRecord(
            lat_true=lat_true,
            lon_true=lon_true,
            lat=noisy_msg.latitude,
            lon=noisy_msg.longitude,
            alt=noisy_msg.altitude,
            cov_xx=noisy_msg.position_covariance[0],
            cov_yy=noisy_msg.position_covariance[4],
            ts_unix_ns=int(ts_unix_ns),
        )
        rec.append_jsonl(self._save_loc)

    def _interpolate_route(self, s) -> Tuple[float, float]:
        """
        Interpolate along the route at distance s [m] from start.
        Returns (lat, lon) lying exactly on the route polyline.
        """
        if s <= 0.0:
            return self.route_latlon[0]
        if s >= self.route_total_len:
            return self.route_latlon[-1]

        acc = 0.0
        for i, seg_len in enumerate(self.route_seg_len):
            if acc + seg_len >= s:
                # position is within segment i -> i+1
                remain = s - acc
                alpha = remain / seg_len if seg_len > 0.0 else 0.0
                lat1, lon1 = self.route_latlon[i]
                lat2, lon2 = self.route_latlon[i + 1]
                lat = lat1 + alpha * (lat2 - lat1)
                lon = lon1 + alpha * (lon2 - lon1)
                return lat, lon
            acc += seg_len

        return self.route_latlon[-1]

    def _approx_distance_m(self, lat1, lon1, lat2, lon2):
        """
        Approximate distance between two WGS84 points using a simple
        equirectangular projection. Sufficient for short routes.
        """
        R = 6371000.0
        lat1_rad = math.radians(lat1)
        lon1_rad = math.radians(lon1)
        lat2_rad = math.radians(lat2)
        lon2_rad = math.radians(lon2)
        x = (lon2_rad - lon1_rad) * math.cos(0.5 * (lat1_rad + lat2_rad))
        y = lat2_rad - lat1_rad
        return math.hypot(x, y) * R

    def _generate_navsat_msg(
        self, lat: float, lon: float, stamp: Time, sigma_m: float
    ) -> NavSatFix:
        msg = NavSatFix()
        msg.header = Header(stamp=stamp, frame_id="gps")

        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS

        msg.latitude = lat
        msg.longitude = lon
        msg.altitude = 0.0

        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        sigma_e_m = float(sigma_m)
        sigma_n_m = float(sigma_m)
        sigma_u_m = 100.0

        msg.position_covariance = [
            sigma_e_m**2,
            0.0,
            0.0,
            0.0,
            sigma_n_m**2,
            0.0,
            0.0,
            0.0,
            sigma_u_m**2,
        ]
        return msg

    def _lonlat_to_utm(self, lon: float, lat: float) -> Tuple[float, float]:
        x_utm, y_utm = self.transformer.transform(lon, lat)
        return float(x_utm), float(y_utm)

    def _pose_cov6_from_xy(
        self, rxx: float, ryy: float, rxy: float = 0.0
    ) -> list[float]:
        cov = [0.0] * 36
        cov[0] = rxx
        cov[1] = rxy
        cov[6] = rxy
        cov[7] = ryy

        # Set large variances for z/roll/pitch/yaw so downstream filters don’t interpret the unused fields as “perfectly known”.
        big = 1e6
        cov[14] = big  # z
        cov[21] = big  # roll
        cov[28] = big  # pitch
        cov[35] = big  # yaw
        return cov


def main(args=None):
    rclpy.init(args=args)
    node = RouteGpsSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

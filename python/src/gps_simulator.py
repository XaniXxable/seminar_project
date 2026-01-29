#!/usr/bin/env python3
import math
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Header
import requests
import polyline
import json
import os
from pathlib import Path
from dataclasses import dataclass, asdict

from typing import Tuple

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

    def __init__(self):
        random.seed(1234)
        super().__init__('route_gps_simulator')

        self._save_loc = Path.cwd().joinpath("resources/output/gps_simulation.jsonl")
        
        self.pub = self.create_publisher(NavSatFix, '/simulated_gps_route', 10)

        self.base_url = "http://localhost:8002"
        self.route_url = f"{self.base_url}/route"

        # self.start_lat = 47.059890
        # self.start_lon = 15.459132
        # self.end_lat = 47.060324
        # self.end_lon = 15.460478
        
        self.start_lat, self.start_lon = 47.058275, 15.455773
        self.end_lat, self.end_lon = 47.060892, 15.460843

        self.update_rate_hz = 2.0 
        self.speed_mps = 1.0             # robot "speed" along route
        # {1,2,8,16} noise level
        self.sigma_m = 4

        self.route_latlon = []
        self.route_seg_len = []
        self.route_total_len = 0.0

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
                {"lat": self.end_lat,  "lon": self.end_lon},
            ],
            "costing": "pedestrian"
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

        meters_per_deg_lat = 111_320.0
        meters_per_deg_lon = 111_320.0 * math.cos(math.radians(lat_true))

        sigma_lat = self.sigma_m / meters_per_deg_lat
        sigma_lon = self.sigma_m / meters_per_deg_lon

        lat_noisy = lat_true + random.gauss(0.0, sigma_lat)
        lon_noisy = lon_true + random.gauss(0.0, sigma_lon)

        tmp_ts = self.get_clock().now().to_msg()
        
        msg = NavSatFix()
        msg.header = Header()
        msg.header.stamp = tmp_ts
        msg.header.frame_id = "gps"   # or "map"

        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS

        msg.latitude = lat_noisy
        msg.longitude = lon_noisy
        msg.altitude = 0.0

        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        var = 1.0
        msg.position_covariance = [
            var, 0.0, 0.0,
            0.0, var, 0.0,
            0.0, 0.0, var
        ]

        self.pub.publish(msg)
        
        ts_sec = int(tmp_ts.sec)
        ts_nsec = int(tmp_ts.nanosec)
        ts_unix_ns = ts_sec * 1_000_000_000 + ts_nsec
        
        rec = GpsLogRecord(
            lat_true=lat_true,
            lon_true=lon_true,
            lat=msg.latitude,
            lon=msg.longitude,
            alt=msg.altitude,
            cov_xx=msg.position_covariance[0],
            cov_yy=msg.position_covariance[4],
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
        y = (lat2_rad - lat1_rad)
        return math.hypot(x, y) * R


def main(args=None):
    rclpy.init(args=args)
    node = RouteGpsSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

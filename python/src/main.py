import json
import math
import os
from dataclasses import asdict, dataclass
from math import sqrt
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import polyline
import rclpy
import requests
from geometry_msgs.msg import PoseWithCovarianceStamped
from pyproj import CRS, Transformer
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix


@dataclass
class SnapFrame:
    x: float
    y: float
    tx: float
    ty: float
    nx: float
    ny: float


@dataclass
class SnapParameters:
    amb: bool
    snap: SnapFrame
    gps_x: float
    gps_y: float
    snap_lat: float
    snap_lon: float
    origin_x_utm: float
    origin_y_utm: float
    edge_index: int
    dist_along: float
    sigma_gps: float
    sigma_match: float
    sigma_map: float
    sigma_perp: float
    sigma_par: float
    d_best: float
    gap: float
    dists_sorted: List[float]
    rxx: float
    rxy: float
    ryy: float
    inflation: float
    ts_unix_ns: int

    def to_dict(self) -> Dict[str, str]:
        return asdict(self)

    def append_jsonl(self, file_path: Path) -> None:
        file_path.parent.mkdir(parents=True, exist_ok=True)

        record = self.to_dict()
        line = json.dumps(record, ensure_ascii=False) + "\n"
        with file_path.open("a", encoding="utf-8") as f:
            f.write(line)
            f.flush()
            os.fsync(f.fileno())  # best-effort durability


class ValhallaVisualizer(Node):
    _EPS = 1e-9

    def __init__(self):
        super().__init__("valhalla_map_snap_publisher")
        self._init_parameters()

        # --- Runtime state ---
        self._save_loc: Optional[Path] = None
        self.origin_x_utm: Optional[float] = None
        self.origin_y_utm: Optional[float] = None
        self.gps_history: List[Dict[str, float]] = []
        self._last_navsat: Optional[NavSatFix] = None
        self._last_gps_seq = None
        self._last_gps_stamp: Optional[Time] = None

        p = self.get_parameter

        self.gps_topic = p("topics.gps").value
        self.out_topic = p("topics.out_pose").value
        self.frame_id = p("frame_id").value

        self.base_url = p("valhalla.base_url").value
        self.trace_url = f"{self.base_url}/trace_attributes"
        self.locate_url = f"{self.base_url}/locate"
        self.trace_search_radius_m = float(p("valhalla.trace_search_radius_m").value)
        self.candidate_radius_m = float(p("valhalla.candidate_radius_m").value)
        self.costing = p("valhalla.costing").value
        self.shape_match = p("valhalla.shape_match").value

        self.max_history = int(p("history.max_len").value)
        self.timer_period_s = float(p("timer.period_s").value)

        self.sigma_osm_base = float(p("uncertainty.sigma_osm_base").value)
        self.ambiguity_gap_m = float(p("uncertainty.ambiguity_gap_m").value)
        self.sigma_match_ambiguous = float(p("uncertainty.sigma_match_ambiguous").value)
        self.sigma_perp_min = float(p("uncertainty.sigma_perp_min").value)
        self.sigma_perp_max = float(p("uncertainty.sigma_perp_max").value)
        self.sigma_par_min = float(p("uncertainty.sigma_par_min").value)
        self.sigma_par_factor = float(p("uncertainty.sigma_par_factor").value)
        self.sigma_gps_fallback = float(p("uncertainty.sigma_gps_fallback").value)

        self.sigma_gps_default = float(p("gps.sigma_default").value)
        self.sigma_match_floor = float(p("gps.sigma_match_floor").value)

        self.hard_tie_tol_m = float(p("ambiguity.hard_tie_tol_m").value)
        self.hard_tie_rel = float(p("ambiguity.hard_tie_rel").value)
        self.soft_gap_m = float(p("ambiguity.soft_gap_m").value)
        self.sigma_penalty = float(p("ambiguity.sigma_penalty").value)

        wgs84_epsg = int(p("crs.wgs84_epsg").value)
        utm_epsg = int(p("crs.utm_epsg").value)

        # ... build CRS/transformer from these epsg values ...
        crs_wgs84 = CRS.from_epsg(wgs84_epsg)
        crs_utm = CRS.from_epsg(utm_epsg)
        self.transformer = Transformer.from_crs(crs_wgs84, crs_utm, always_xy=True)
        self.transformer_inv = Transformer.from_crs(crs_utm, crs_wgs84, always_xy=True)

        # ---- ROS I/O ----
        self.create_subscription(NavSatFix, self.gps_topic, self.gps_callback, 10)
        self.snap_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, self.out_topic, 10
        )

        # ---- Timer ----
        self.create_timer(self.timer_period_s, self.query_and_publish_edges)

        self.sigma_gps_std = self.sigma_gps_default  # updated per-fix
        self.R_gps_xy = np.diag([self.sigma_gps_default**2, self.sigma_gps_default**2])

    def _init_parameters(self) -> None:
        # ---- Declare parameters (grouped) ----
        # Topics / frames
        self.declare_parameter("topics.gps", "/simulated_gps_route")
        self.declare_parameter("topics.out_pose", "/map_snap/pose")
        self.declare_parameter("frame_id", "map")

        # Valhalla
        self.declare_parameter("valhalla.base_url", "http://localhost:8002")
        self.declare_parameter("valhalla.trace_search_radius_m", 15.0)
        self.declare_parameter("valhalla.candidate_radius_m", 10.0)
        self.declare_parameter("valhalla.costing", "auto")
        self.declare_parameter("valhalla.shape_match", "map_snap")

        # History / timer
        self.declare_parameter("history.max_len", 20)
        self.declare_parameter("timer.period_s", 1.0)

        # Uncertainty tuning
        self.declare_parameter("uncertainty.sigma_osm_base", 1.5)
        self.declare_parameter("uncertainty.ambiguity_gap_m", 1.0)
        self.declare_parameter("uncertainty.sigma_match_ambiguous", 10.0)
        self.declare_parameter("uncertainty.sigma_perp_min", 0.5)
        self.declare_parameter("uncertainty.sigma_perp_max", 20.0)
        self.declare_parameter("uncertainty.sigma_par_min", 10.0)
        self.declare_parameter("uncertainty.sigma_par_factor", 5.0)
        self.declare_parameter("uncertainty.sigma_gps_fallback", 2.0)

        # GPS uncertainty handling
        self.declare_parameter("gps.sigma_default", 6.0)
        self.declare_parameter("gps.sigma_match_floor", 4.0)

        # Ambiguity logic
        self.declare_parameter("ambiguity.hard_tie_tol_m", 0.05)
        self.declare_parameter("ambiguity.hard_tie_rel", 0.1)
        self.declare_parameter("ambiguity.soft_gap_m", 1.0)
        self.declare_parameter("ambiguity.sigma_penalty", 3.0)

        # CRS / EPSG
        self.declare_parameter("crs.wgs84_epsg", 4326)
        self.declare_parameter("crs.utm_epsg", 32633)

    def gps_callback(self, msg: NavSatFix):
        self._update_gps_uncertainty_from_fix(msg)
        self._last_gps_stamp = msg.header.stamp
        self._last_navsat = msg
        self.gps_history.append(
            {"lat": float(msg.latitude), "lon": float(msg.longitude)}
        )
        if len(self.gps_history) > self.max_history:
            self.gps_history.pop(0)
        if self._save_loc is None:
            var = sqrt(msg.position_covariance[0])
            self._save_loc = Path.cwd().joinpath(
                f"resources/output/std_{(int(var))}_m/snapping_tool.jsonl"
            )

    def query_and_publish_edges(self):
        if len(self.gps_history) < 2:
            return

        if self._last_gps_stamp is None:
            return
        if getattr(self, "_processed_stamp", None) == self._last_gps_stamp:
            return
        self._processed_stamp = self._last_gps_stamp

        N = 5
        shape = list(self.gps_history[-N:])

        trace_payload: Dict[str, Any] = {
            "costing": self.costing,
            "shape": shape,
            "shape_match": self.shape_match,
            "search_radius": self.trace_search_radius_m,
        }
        locate_payload: Dict[str, Any] = {
            "verbose": True,
            "locations": [
                {
                    "lat": s["lat"],
                    "lon": s["lon"],
                    "radius": self.candidate_radius_m,
                }
                for s in shape
            ],
            "costing": "auto",
        }

        try:
            trace = requests.post(
                self.trace_url, json=trace_payload, timeout=2.0
            ).json()
            locate = requests.post(
                self.locate_url, json=locate_payload, timeout=2.0
            ).json()
        except Exception as e:
            self.get_logger().warn(f"Valhalla request failed: {e}")
            return

        trace_edges = trace.get("edges", []) or []
        matched_points = trace.get("matched_points", []) or []
        if not trace_edges or not matched_points:
            self.get_logger().warn("No trace_edges or matched_points from Valhalla.")
            return

        try:
            decoded_shape = polyline.decode(trace["shape"], precision=6)
        except Exception as e:
            self.get_logger().warn(f"Failed to decode trace shape: {e}")
            return

        mp_last = matched_points[-1]
        edge_index_raw = mp_last.get("edge_index")
        dist_along = float(mp_last.get("distance_along_edge", 0.0))

        try:
            edge_index = int(edge_index_raw)
        except Exception:
            self.get_logger().warn(
                f"Bad edge_index in matched_point: {edge_index_raw!r}"
            )
            return

        if edge_index < 0 or edge_index >= len(trace_edges):
            self.get_logger().warn(
                f"edge_index out of range: {edge_index} / {len(trace_edges)}"
            )
            return

        edge = trace_edges[edge_index]
        begin_idx = edge.get("begin_shape_index")
        end_idx = edge.get("end_shape_index")
        if begin_idx is None or end_idx is None:
            self.get_logger().warn("Trace edge missing begin/end shape indices.")
            return

        edge_shape_latlon = decoded_shape[begin_idx : end_idx + 1]
        snap = self.interpolate_along_edge_with_frame(edge_shape_latlon, dist_along)
        if snap is None:
            self.get_logger().warn("Failed to compute snapped pose.")
            return

        cand_loc = locate[-1] if isinstance(locate, list) and locate else {}
        cand_edges = cand_loc.get("edges", []) if isinstance(cand_loc, dict) else []

        sigma_gps = (
            self._sigma_gps_from_navsat(self._last_navsat)
            if self._last_navsat
            else self.sigma_gps_fallback
        )
        sigma_match, d_best, gap, dists_sorted = self._sigma_match_from_candidates(
            cand_edges
        )

        best_cand = self._best_candidate_edge(cand_edges)
        sigma_map = (
            self._sigma_map_from_candidate_edge(best_cand)
            if best_cand
            else float(self.sigma_osm_base)
        )

        sigma_perp = math.sqrt(sigma_match**2 + sigma_map**2)
        sigma_perp = max(self.sigma_perp_min, min(self.sigma_perp_max, sigma_perp))
        sigma_par = max(self.sigma_par_min, self.sigma_par_factor * sigma_perp)

        rxx, rxy, ryy = self._xy_cov_from_tn(
            snap.tx, snap.ty, snap.nx, snap.ny, sigma_par, sigma_perp
        )

        # Inflate the snap measurement covariance when the map match is unreliable (ambiguous candidates or edge-endpoint sn ap),
        # so the EKF downweights this correction instead of trusting it as strongly as a confident match.
        inflation = 1.0
        if gap <= 0.0 or sigma_match >= (self.sigma_match_ambiguous - 1e-9):
            inflation *= 25.0
        if dist_along <= 0.01 or dist_along >= 0.99:
            inflation *= 50.0
        rxx *= inflation
        rxy *= inflation
        ryy *= inflation

        cov6 = self._build_pose_covariance_6x6(rxx, rxy, ryy)

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self._last_gps_stamp
        msg.header.frame_id = self.frame_id
        msg.pose.pose.position.x = float(snap.x)
        msg.pose.pose.position.y = float(snap.y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = (
            1.0  # keep identity; fuse only x/y in robot_localization
        )
        msg.pose.covariance = cov6

        gps_lon = float(self._last_navsat.longitude)
        gps_lat = float(self._last_navsat.latitude)
        gps_x, gps_y = self.lonlat_to_local(gps_lon, gps_lat)
        snap_lat, snap_lon = self.utm_to_lonlat(snap.x, snap.y)
        self.snap_pose_pub.publish(msg)

        ts_sec = int(self._last_gps_stamp.sec)
        ts_nsec = int(self._last_gps_stamp.nanosec)
        ts_unix_ns = ts_sec * 1_000_000_000 + ts_nsec

        hard_tie_abs = (len(dists_sorted) > 1) and (gap <= self.hard_tie_tol_m)
        hard_tie_rel = (len(dists_sorted) > 1) and (
            gap / max(d_best, self._EPS) <= self.hard_tie_rel
        )
        hard_tie = hard_tie_abs or hard_tie_rel
        ambiguous = hard_tie or (sigma_match >= self.sigma_match_ambiguous - 1e-9)

        snap_param = SnapParameters(
            amb=ambiguous,
            snap=snap,
            origin_x_utm=self.origin_x_utm,
            origin_y_utm=self.origin_y_utm,
            gps_x=gps_x,
            gps_y=gps_y,
            snap_lat=snap_lat,
            snap_lon=snap_lon,
            edge_index=edge_index,
            dist_along=dist_along,
            sigma_gps=sigma_gps,
            sigma_match=sigma_match,
            sigma_map=sigma_map,
            sigma_perp=sigma_perp,
            sigma_par=sigma_par,
            d_best=d_best,
            gap=gap,
            dists_sorted=dists_sorted,
            rxx=rxx,
            rxy=rxy,
            ryy=ryy,
            inflation=inflation,
            ts_unix_ns=ts_unix_ns,
        )
        snap_param.append_jsonl(self._save_loc)
        self._log_uncertainty(snap_param=snap_param)

    def _sigma_gps_from_navsat(self, msg: NavSatFix) -> float:
        try:
            cov = list(msg.position_covariance)
        except Exception:
            return float(self.sigma_gps_fallback)

        if len(cov) != 9:
            return float(self.sigma_gps_fallback)

        vx = float(cov[0])
        vy = float(cov[4])

        if vx <= 0.0 or vy <= 0.0:
            return float(self.sigma_gps_fallback)

        return math.sqrt(0.5 * (vx + vy))

    def _best_candidate_edge(
        self, cand_edges: List[Dict[str, Any]]
    ) -> Optional[Dict[str, Any]]:
        best = None
        best_d = float("inf")
        for e in cand_edges:
            if "distance" not in e:
                continue
            try:
                d = float(e["distance"])
            except Exception:
                continue
            if d < best_d:
                best_d = d
                best = e
        return best

    def _sigma_map_from_candidate_edge(self, cand_edge: Dict[str, Any]) -> float:
        sigma = float(self.sigma_osm_base)

        edge = cand_edge.get("edge", {}) or {}
        classification = edge.get("classification", {}) or {}
        use = (classification.get("use") or "").lower()
        surface = (classification.get("surface") or "").lower()

        if use in {"service", "track", "path", "footway", "cycleway"}:
            sigma *= 2.0
        if "unpaved" in surface:
            sigma *= 1.5

        length_m = (edge.get("geo_attributes") or {}).get("length", 0) or 0
        try:
            length_m = float(length_m)
        except Exception:
            length_m = 0.0
        if length_m < 10.0:
            sigma *= 1.2

        return min(sigma, 10.0)

    def _sigma_match_from_candidates(
        self, cand_edges: List[Dict[str, Any]]
    ) -> Tuple[float, float, float, List[float]]:
        best_by_key: Dict[Any, float] = {}

        for e in cand_edges:
            if "distance" not in e:
                continue
            try:
                d = float(e["distance"])
            except Exception:
                continue

            edge_info = e.get("edge_info", {}) or {}
            shape_key = edge_info.get("shape")

            edge_id = e.get("edge_id", {}) or {}
            edge_id_value = edge_id.get("value", None)

            way_id = edge_info.get("way_id", None)

            key = (
                shape_key
                if shape_key
                else (way_id if way_id is not None else edge_id_value)
            )
            if key is None:
                key = (edge_info.get("shape"), edge_info.get("names", [None])[0])

            prev = best_by_key.get(key)
            if prev is None or d < prev:
                best_by_key[key] = d

        dists = sorted(best_by_key.values())

        if not dists:
            return float(self.sigma_match_ambiguous), float("inf"), float("inf"), []

        d_best = dists[0]
        d_second = dists[1] if len(dists) > 1 else float("inf")
        gap = d_second - d_best
        rel_gap = gap / max(d_best, self._EPS)

        # If only one unique candidate, treat as unambiguous
        if len(dists) == 1:
            sigma_match = max(0.5, 0.5 * d_best)
            self.get_logger().info("Only one candidate.")
            return float(sigma_match), float(d_best), float("inf"), dists

        if abs(gap) <= self.hard_tie_tol_m or rel_gap <= self.hard_tie_rel:
            self.get_logger().info("Gap is to small.")
            return float(self.sigma_match_ambiguous), float(d_best), float(gap), dists

        conf = max(0.0, min(1.0, gap / (gap + d_best + self._EPS)))
        self.get_logger().info(f"Confident: {(conf) * 100:.3f}%.")
        sigma_base = max(float(self.sigma_match_floor), float(self.sigma_gps_std))
        sigma_match = sigma_base + (1.0 - conf) * self.sigma_penalty
        return float(sigma_match), float(d_best), float(gap), dists

    def _xy_cov_from_tn(
        self,
        tx: float,
        ty: float,
        nx: float,
        ny: float,
        sigma_par: float,
        sigma_perp: float,
    ) -> Tuple[float, float, float]:
        sp2 = float(sigma_par) * float(sigma_par)
        sn2 = float(sigma_perp) * float(sigma_perp)
        rxx = sp2 * tx * tx + sn2 * nx * nx
        rxy = sp2 * tx * ty + sn2 * nx * ny
        ryy = sp2 * ty * ty + sn2 * ny * ny
        return float(rxx), float(rxy), float(ryy)

    def _build_pose_covariance_6x6(
        self, rxx: float, rxy: float, ryy: float
    ) -> List[float]:
        cov = [0.0] * 36
        cov[0] = rxx
        cov[1] = rxy
        cov[6] = rxy
        cov[7] = ryy

        # Set large variances for z/roll/pitch/yaw so downstream filters don’t interpret the unused fields as
        # “perfectly known” (0 variance).
        big = 1e6
        cov[14] = big  # z
        cov[21] = big  # roll
        cov[28] = big  # pitch
        cov[35] = big  # yaw
        return cov

    def interpolate_along_edge_with_frame(
        self, edge_shape_latlon: List[Tuple[float, float]], distance_along_edge: float
    ) -> Optional[SnapFrame]:
        local_pts: List[Tuple[float, float]] = []
        for lat, lon in edge_shape_latlon:
            x, y = self.lonlat_to_utm(float(lon), float(lat))
            local_pts.append((x, y))

        if len(local_pts) == 0:
            return None
        if len(local_pts) == 1:
            x0, y0 = local_pts[0]
            return SnapFrame(x0, y0, 1.0, 0.0, 0.0, 1.0)

        seg_lengths, total_len = self._compute_segment_lengths(local_pts)
        if not seg_lengths or total_len <= self._EPS:
            x0, y0 = local_pts[0]
            return SnapFrame(x0, y0, 1.0, 0.0, 0.0, 1.0)

        t = max(0.0, min(1.0, float(distance_along_edge)))
        target_len = t * total_len

        return self._walk_along_segments_till_target_len_with_frame(
            local_pts, seg_lengths, target_len
        )

    def _compute_segment_lengths(
        self,
        local_pts: List[Tuple[float, float]],
    ) -> Tuple[List[float], float]:
        seg_lengths: List[float] = []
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
            return [], 0.0

        return seg_lengths, total_len

    def _walk_along_segments_till_target_len_with_frame(
        self,
        local_pts: List[Tuple[float, float]],
        seg_lengths: List[float],
        target_len: float,
    ) -> SnapFrame:
        acc = 0.0
        for i, seg_len in enumerate(seg_lengths):
            if acc + seg_len >= target_len:
                remain = target_len - acc

                x0, y0 = local_pts[i]
                x1, y1 = local_pts[i + 1]

                # snapped point
                if seg_len <= self._EPS:
                    x_snap, y_snap = x0, y0
                    tx, ty = 1.0, 0.0
                else:
                    alpha = remain / seg_len
                    x_snap = x0 + alpha * (x1 - x0)
                    y_snap = y0 + alpha * (y1 - y0)

                    # tangent from segment direction
                    dx = x1 - x0
                    dy = y1 - y0
                    norm = math.hypot(dx, dy)
                    if norm <= self._EPS:
                        tx, ty = 1.0, 0.0
                    else:
                        tx, ty = dx / norm, dy / norm

                # left-hand normal
                nx, ny = -ty, tx
                return SnapFrame(
                    float(x_snap),
                    float(y_snap),
                    float(tx),
                    float(ty),
                    float(nx),
                    float(ny),
                )

            acc += seg_len

        # fallback: end of polyline; direction from last non-degenerate segment
        x_end, y_end = local_pts[-1]
        # find last segment with length
        for j in range(len(seg_lengths) - 1, -1, -1):
            x0, y0 = local_pts[j]
            x1, y1 = local_pts[j + 1]
            dx = x1 - x0
            dy = y1 - y0
            norm = math.hypot(dx, dy)
            if norm > self._EPS:
                tx, ty = dx / norm, dy / norm
                nx, ny = -ty, tx
                return SnapFrame(
                    float(x_end),
                    float(y_end),
                    float(tx),
                    float(ty),
                    float(nx),
                    float(ny),
                )

        return SnapFrame(float(x_end), float(y_end), 1.0, 0.0, 0.0, 1.0)

    def lonlat_to_utm(self, lon: float, lat: float) -> Tuple[float, float]:
        x_utm, y_utm = self.transformer.transform(lon, lat)
        return float(x_utm), float(y_utm)

    def utm_to_lonlat(self, x_utm: float, y_utm: float) -> Tuple[float, float]:
        lon, lat = self.transformer_inv.transform(x_utm, y_utm)
        return float(lat), float(lon)

    def lonlat_to_local(self, lon: float, lat: float) -> Tuple[float, float]:
        x_utm, y_utm = self.lonlat_to_utm(lon, lat)

        if self.origin_x_utm is None or self.origin_y_utm is None:
            self.origin_x_utm = x_utm
            self.origin_y_utm = y_utm
            self.get_logger().info(
                f"Setting local origin at UTM ({self.origin_x_utm:.3f}, {self.origin_y_utm:.3f})"
            )

        return float(x_utm - self.origin_x_utm), float(y_utm - self.origin_y_utm)

    def _log_uncertainty(self, snap_param: SnapParameters) -> None:

        def fmt_vec2(x: float, y: float, w: int = 7, p: int = 3) -> str:
            return f"({x:{w}.{p}f},{y:{w}.{p}f})"

        def fmt_scalar(x: float, w: int = 6, p: int = 2) -> str:
            if not math.isfinite(x):
                return f"{'inf':>{w}}"
            return f"{x:{w}.{p}f}"

        def fmt_list(xs: List[float], p: int = 2, max_n: int = 5) -> str:
            if not xs:
                return "[]"
            head = xs[:max_n]
            s = ", ".join(f"{float(v):.{p}f}" for v in head)
            if len(xs) > max_n:
                s += f", …(+{len(xs) - max_n})"
            return f"[{s}]"

        def fmt_R(rxx_: float, rxy_: float, ryy_: float, w: int = 8, p: int = 2) -> str:
            return (
                f"[[{rxx_:{w}.{p}f},{rxy_:{w}.{p}f}],[{rxy_:{w}.{p}f},{ryy_:{w}.{p}f}]]"
            )

        snap = snap_param.snap
        x = snap.x
        y = snap.y
        tx = snap.tx
        ty = snap.ty
        nx = snap.nx
        ny = snap.ny
        uniq_cands_str = f"{len(snap_param.dists_sorted):<2d}"

        status = "AMB" if snap_param.amb else "OK "

        msg = (
            f"\nmap_snap[{status}] \n"
            f"\tedge={snap_param.edge_index:>2d}  along={snap_param.dist_along:5.3f}  \n"
            f"\tsnap={fmt_vec2(x, y)}  \n"
            f"\tt={fmt_vec2(tx, ty)}  \n"
            f"\tn={fmt_vec2(nx, ny)}  \n"
            f"\tcands={uniq_cands_str}  \n"
            f"\td0={fmt_scalar(snap_param.d_best, w=6, p=2)}  gap={fmt_scalar(snap_param.gap, w=6, p=2)}  \n"
            f"\tsig(gps/match/map)={snap_param.sigma_gps:4.2f}/{snap_param.sigma_match:4.2f}/{snap_param.sigma_map:4.2f}  \n"
            f"\tsig(perp/par)={snap_param.sigma_perp:5.2f}/{snap_param.sigma_par:5.2f}  \n"
            f"\ttop={fmt_list(snap_param.dists_sorted, p=2, max_n=5)}  \n"
            f"\tRxy={fmt_R(snap_param.rxx, snap_param.rxy, snap_param.ryy)}\n"
        )

        self.get_logger().info(msg)

    def _update_gps_uncertainty_from_fix(self, msg: NavSatFix) -> None:
        """
        Updates:
        - self.R_gps_xy (2x2) in m^2
        - self.sigma_gps_std (scalar) in m (isotropic equivalent)
        """
        C = np.array(msg.position_covariance, dtype=float).reshape(3, 3)
        # NavSatFix covariance is in meters^2; take horizontal block (x,y)
        Rxy = C[0:2, 0:2].copy()

        # Basic sanity: enforce symmetry + PD-ish
        Rxy = 0.5 * (Rxy + Rxy.T)

        # If the matrix is numerically bad, fall back
        tr = float(np.trace(Rxy))
        if not np.isfinite(tr) or tr <= 0:
            self.R_gps_xy = np.diag(
                [self.sigma_gps_default**2, self.sigma_gps_default**2]
            )
            self.sigma_gps_std = self.sigma_gps_default
            return

        # Isotropic equivalent std: sqrt(mean variance)
        sigma_equiv = math.sqrt(max(1e-9, 0.5 * tr))

        # Clamp to prevent absurd values from dominating
        sigma_equiv = float(np.clip(sigma_equiv, 0.5, 50.0))

        self.R_gps_xy = Rxy
        self.sigma_gps_std = sigma_equiv


def main():
    rclpy.init()
    node = ValhallaVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

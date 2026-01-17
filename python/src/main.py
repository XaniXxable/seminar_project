import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import polyline
import requests
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseWithCovarianceStamped
from pyproj import CRS, Transformer


@dataclass
class SnapFrame:
    x: float
    y: float
    tx: float
    ty: float
    nx: float
    ny: float


class ValhallaVisualizer(Node):
    _EPS = 1e-9

    def __init__(self):
        super().__init__("valhalla_map_snap_publisher")

        # --- Topics ---
        self.gps_topic = "/simulated_gps_route"
        self.out_topic = "/map_snap/pose"
        self.frame_id = "map"

        # --- Valhalla ---
        self.base_url = "http://localhost:8002"
        self.trace_url = f"{self.base_url}/trace_attributes"
        self.locate_url = f"{self.base_url}/locate"
        self.trace_search_radius_m = 15.0
        self.candidate_radius_m = 10.0
        self.costing = "auto"
        self.shape_match = "map_snap"

        # --- History for trace ---
        self.max_history = 20
        self.gps_history: List[Dict[str, float]] = []
        self._last_navsat: Optional[NavSatFix] = None
        self._last_gps_seq = None
        self._last_gps_stamp = None

        # --- Uncertainty model tuning (meters) ---
        self.sigma_osm_base = 1.5         # OSM geometry prior
        self.ambiguity_gap_m = 1.0        # if (2nd-best - best) < gap => ambiguous
        self.sigma_match_ambiguous = 10.0 # big => very weak constraint
        self.sigma_perp_min = 0.5
        self.sigma_perp_max = 20.0
        self.sigma_par_min = 10.0
        self.sigma_par_factor = 5.0       # sigma_par = max(min, factor*sigma_perp)
        self.sigma_gps_fallback = 2.0     # used if NavSatFix covariance is missing/zero

         # --- Ambiguous logic ---
        self.hard_tie_tol_m = 0.05      # treat as equal if within 5 cm
        self.soft_gap_m = 1.0          # “small gap” region
        self.sigma_penalty = 3.0       # used for soft ambiguity

        # --- Logging controls ---
        self.log_top_k_candidates = 5      # log the best K candidate distances
        self.log_every_n_ticks = 1         # increase to reduce spam

        # --- Coordinate transform WGS84 -> UTM (EPSG:32633) ---
        crs_wgs84 = CRS.from_epsg(4326)
        crs_utm = CRS.from_epsg(32633)
        self.transformer = Transformer.from_crs(crs_wgs84, crs_utm, always_xy=True)

        self.origin_x_utm: Optional[float] = None
        self.origin_y_utm: Optional[float] = None

        # --- ROS I/O ---
        self.create_subscription(NavSatFix, self.gps_topic, self.gps_callback, 10)
        self.snap_pose_pub = self.create_publisher(PoseWithCovarianceStamped, self.out_topic, 10)

        # --- Timer ---
        self.timer_period_s = 1.0
        self.create_timer(self.timer_period_s, self.query_and_publish_edges)

    def gps_callback(self, msg: NavSatFix):
        self._last_gps_stamp = msg.header.stamp
        self._last_navsat = msg
        self.gps_history.append({"lat": float(msg.latitude), "lon": float(msg.longitude)})
        if len(self.gps_history) > self.max_history:
            self.gps_history.pop(0)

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
            trace = requests.post(self.trace_url, json=trace_payload, timeout=2.0).json()
            locate = requests.post(self.locate_url, json=locate_payload, timeout=2.0).json()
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
            self.get_logger().warn(f"Bad edge_index in matched_point: {edge_index_raw!r}")
            return

        if edge_index < 0 or edge_index >= len(trace_edges):
            self.get_logger().warn(f"edge_index out of range: {edge_index} / {len(trace_edges)}")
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

        cand_loc = locate[0] if isinstance(locate, list) and locate else {}
        cand_edges = cand_loc.get("edges", []) if isinstance(cand_loc, dict) else []

        sigma_gps = self._sigma_gps_from_navsat(self._last_navsat) if self._last_navsat else self.sigma_gps_fallback
        sigma_match, d_best, gap, dists_sorted = self._sigma_match_from_candidates(cand_edges)

        best_cand = self._best_candidate_edge(cand_edges)
        sigma_map = self._sigma_map_from_candidate_edge(best_cand) if best_cand else float(self.sigma_osm_base)

        sigma_perp = math.sqrt(sigma_gps**2 + sigma_match**2 + sigma_map**2)
        sigma_perp = max(self.sigma_perp_min, min(self.sigma_perp_max, sigma_perp))
        sigma_par = max(self.sigma_par_min, self.sigma_par_factor * sigma_perp)

        rxx, rxy, ryy = self._xy_cov_from_tn(snap.tx, snap.ty, snap.nx, snap.ny, sigma_par, sigma_perp)
        cov6 = self._build_pose_covariance_6x6(rxx, rxy, ryy)

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.pose.position.x = float(snap.x)
        msg.pose.pose.position.y = float(snap.y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.w = 1.0  # keep identity; fuse only x/y in robot_localization
        msg.pose.covariance = cov6

        self.snap_pose_pub.publish(msg)

        self._log_uncertainty(
            snap=snap,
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
        )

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

    def _best_candidate_edge(self, cand_edges: List[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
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

        length_m = ((edge.get("geo_attributes") or {}).get("length", 0) or 0)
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

            key = shape_key if shape_key else (way_id if way_id is not None else edge_id_value)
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

        # If only one unique candidate, treat as unambiguous
        if len(dists) == 1:
            sigma_match = max(0.5, 0.5 * d_best)
            return float(sigma_match), float(d_best), float("inf"), dists

        if abs(gap) <= self.hard_tie_tol_m:
            return float(self.sigma_match_ambiguous), float(d_best), float(gap), dists

        eps = 1e-6
        conf = max(0.0, min(1.0, gap / (gap + d_best + eps)))
        sigma_base = max(0.5, 0.5 * d_best)
        sigma_match = sigma_base + (1.0 - conf) * self.sigma_penalty
        return float(sigma_match), float(d_best), float(gap), dists

    def _xy_cov_from_tn(self, tx: float, ty:float, nx:float, ny:float, sigma_par:float, sigma_perp:float) -> Tuple[float, float, float]:
        sp2 = float(sigma_par) * float(sigma_par)
        sn2 = float(sigma_perp) * float(sigma_perp)
        rxx = sp2 * tx * tx + sn2 * nx * nx
        rxy = sp2 * tx * ty + sn2 * nx * ny
        ryy = sp2 * ty * ty + sn2 * ny * ny
        return float(rxx), float(rxy), float(ryy)

    def _build_pose_covariance_6x6(self, rxx:float, rxy:float, ryy:float) -> List[float]:
        cov = [0.0] * 36
        cov[0] = rxx
        cov[1] = rxy
        cov[6] = rxy
        cov[7] = ryy
        return cov

    def interpolate_along_edge_with_frame(
        self, edge_shape_latlon: List[Tuple[float, float]], distance_along_edge: float
    ) -> Optional[SnapFrame]:
        local_pts: List[Tuple[float, float]] = []
        for lat, lon in edge_shape_latlon:
            x, y = self.lonlat_to_local(float(lon), float(lat))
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

        return self._walk_along_segments_till_target_len_with_frame(local_pts, seg_lengths, target_len)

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
                return SnapFrame(float(x_snap), float(y_snap), float(tx), float(ty), float(nx), float(ny))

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
                return SnapFrame(float(x_end), float(y_end), float(tx), float(ty), float(nx), float(ny))

        return SnapFrame(float(x_end), float(y_end), 1.0, 0.0, 0.0, 1.0)

    def lonlat_to_utm(self, lon: float, lat: float) -> Tuple[float, float]:
        x_utm, y_utm = self.transformer.transform(lon, lat)
        return float(x_utm), float(y_utm)

    def lonlat_to_local(self, lon: float, lat: float) -> Tuple[float, float]:
        x_utm, y_utm = self.lonlat_to_utm(lon, lat)

        if self.origin_x_utm is None or self.origin_y_utm is None:
            self.origin_x_utm = x_utm
            self.origin_y_utm = y_utm
            self.get_logger().info(
                f"Setting local origin at UTM ({self.origin_x_utm:.3f}, {self.origin_y_utm:.3f})"
            )

        return float(x_utm - self.origin_x_utm), float(y_utm - self.origin_y_utm)


    def _log_uncertainty(
        self,
        snap: SnapFrame,
        edge_index: int,
        dist_along: float,
        sigma_gps: float,
        sigma_match: float,
        sigma_map: float,
        sigma_perp: float,
        sigma_par: float,
        d_best: float,
        gap: float,
        dists_sorted: List[float],
        rxx: float,
        rxy: float,
        ryy: float,
    ) -> None:
        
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
                s += f", …(+{len(xs)-max_n})"
            return f"[{s}]"

        def fmt_R(rxx_: float, rxy_: float, ryy_: float, w: int = 8, p: int = 2) -> str:
            return f"[[{rxx_:{w}.{p}f},{rxy_:{w}.{p}f}],[{rxy_:{w}.{p}f},{ryy_:{w}.{p}f}]]"
        
        x = snap.x
        y = snap.y
        tx = snap.tx
        ty = snap.ty
        nx = snap.nx
        ny = snap.ny
        hard_tie = (len(dists_sorted) > 1) and (abs(gap) <= self.hard_tie_tol_m)
        ambiguous = hard_tie or (sigma_match >= self.sigma_match_ambiguous - 1e-9)
        # If you store raw candidate count in the frame, log it; otherwise show '?'.
        uniq_cands_str = f"{len(dists_sorted):<2d}"

        status = "AMB" if ambiguous else "OK "

        msg = (
            f"map_snap[{status}] \n"
            f"edge={edge_index:>2d}  along={dist_along:5.3f}  \n"
            f"snap={fmt_vec2(x, y)}  \n"
            f"t={fmt_vec2(tx, ty)}  \n"
            f"n={fmt_vec2(nx, ny)}  \n"
            f"cands={uniq_cands_str}  \n"
            f"d0={fmt_scalar(d_best, w=6, p=2)}  gap={fmt_scalar(gap, w=6, p=2)}  \n"
            f"sig(gps/match/map)={sigma_gps:4.2f}/{sigma_match:4.2f}/{sigma_map:4.2f}  \n"
            f"sig(perp/par)={sigma_perp:5.2f}/{sigma_par:5.2f}  \n"
            f"top={fmt_list(dists_sorted, p=2, max_n=5)}  \n"
            f"Rxy={fmt_R(rxx, rxy, ryy)}\n"
        )

        self.get_logger().info(msg)

        

def main():
    rclpy.init()
    node = ValhallaVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

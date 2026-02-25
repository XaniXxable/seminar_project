# ValhallaVisualizer ROS 2 Parameters

This node consumes simulated GPS fixes (`sensor_msgs/NavSatFix`), queries a Valhalla instance for map snapping, and publishes a map-snapped pose with covariance (`geometry_msgs/PoseWithCovarianceStamped`). Parameters control ROS I/O, Valhalla query behavior, buffering, coordinate conversion, and the uncertainty/ambiguity model.

---

## Parameter Reference

### `topics.gps` (string)
**Default:** `/simulated_gps_route`  
Input topic for GPS fixes (`sensor_msgs/NavSatFix`).

### `topics.out_pose` (string)
**Default:** `/map_snap/pose`  
Output topic for the snapped pose (`geometry_msgs/PoseWithCovarianceStamped`).

### `frame_id` (string)
**Default:** `map`  
Frame ID set on published poses.

---

## Valhalla Client

### `valhalla.base_url` (string)
**Default:** `http://localhost:8002`  
Base URL of the Valhalla service. The node derives endpoints from this:
- `trace_attributes` → `${base_url}/trace_attributes`
- `locate` → `${base_url}/locate`

### `valhalla.trace_search_radius_m` (float, meters)
**Default:** `15.0`  
Search radius used when requesting trace-based snapping. Larger values increase tolerance to noisy GPS but can increase ambiguity and runtime.

### `valhalla.candidate_radius_m` (float, meters)
**Default:** `10.0`  
Radius used when evaluating local candidate edges/points around the GPS fix. Larger values consider more candidates and may increase ambiguity.

### `valhalla.costing` (string)
**Default:** `auto`  
Valhalla costing model used for matching (e.g., `auto`, `pedestrian`, `bicycle`). Must be supported by the running Valhalla configuration.

### `valhalla.shape_match` (string)
**Default:** `map_snap`  
Valhalla shape matching mode for trace requests. Typically `map_snap` for snapping noisy points onto the road graph.

---

## History and Scheduling

### `history.max_len` (int)
**Default:** `20`  
Maximum number of recent GPS fixes retained for trace-based requests. Higher values smooth matching but increase latency and request payload size.

### `timer.period_s` (float, seconds)
**Default:** `1.0`  
Timer period for calling the map-matching query/publish cycle. Lower values increase update rate but also load (ROS + Valhalla).

---

## Uncertainty Model

These parameters tune how the node converts map-matching outputs and ambiguity into covariance values for the published pose. Units are meters unless stated otherwise.

### `uncertainty.sigma_osm_base` (float, meters)
**Default:** `1.5`  
Baseline prior uncertainty attributed to the underlying map geometry (e.g., OSM centerline and map quality).

### `uncertainty.ambiguity_gap_m` (float, meters)
**Default:** `1.0`  
Ambiguity threshold for candidate selection. If `(second_best_distance - best_distance) < ambiguity_gap_m`, the match is treated as ambiguous.

### `uncertainty.sigma_match_ambiguous` (float, meters)
**Default:** `10.0`  
Match uncertainty used when a fix is deemed ambiguous. Larger values mean the published pose is treated as a weak constraint downstream.

### `uncertainty.sigma_perp_min` (float, meters)
**Default:** `0.5`  
Lower bound on the perpendicular (cross-track) standard deviation.

### `uncertainty.sigma_perp_max` (float, meters)
**Default:** `20.0`  
Upper bound on the perpendicular (cross-track) standard deviation.

### `uncertainty.sigma_par_min` (float, meters)
**Default:** `10.0`  
Lower bound on the parallel (along-track) standard deviation.

### `uncertainty.sigma_par_factor` (float, unitless)
**Default:** `5.0`  
Coupling factor from perpendicular to parallel uncertainty:
`σ_parallel = max(sigma_par_min, sigma_par_factor * σ_perpendicular)`.

### `uncertainty.sigma_gps_fallback` (float, meters)
**Default:** `2.0`  
Fallback GPS standard deviation used when the incoming `NavSatFix` covariance is missing or zero (legacy compatibility). If you use `gps.sigma_default`, keep these consistent.

---

## GPS Uncertainty Handling

### `gps.sigma_default` (float, meters)
**Default:** `6.0`  
Default GPS standard deviation used when the incoming `NavSatFix.position_covariance` is unknown, missing, or effectively zero. This value may also be used to initialize internal XY covariance.

### `gps.sigma_match_floor` (float, meters)
**Default:** `4.0`  
Lower bound (floor) on the map-matching standard deviation. Prevents the node from publishing an unrealistically confident snap even if Valhalla returns a very close match.

---

## Ambiguity Logic

These parameters tune how ties and near-ties between candidates are handled.

### `ambiguity.hard_tie_tol_m` (float, meters)
**Default:** `0.05`  
Absolute tolerance for treating two candidates as equal (“hard tie”). If best and second-best differ by less than this, they are treated as tied.

### `ambiguity.hard_tie_rel` (float, unitless)
**Default:** `0.1`  
Relative tolerance used alongside `hard_tie_tol_m` for tie detection. Helps scale the tie check when distances grow.

### `ambiguity.soft_gap_m` (float, meters)
**Default:** `1.0`  
Defines the “small gap” region where matches are not strictly tied but still considered weakly separable. Typically used to apply a partial penalty to confidence.

### `ambiguity.sigma_penalty` (float, unitless)
**Default:** `3.0`  
Penalty factor applied to uncertainty in the soft-ambiguity region (increases published covariance to reduce overconfidence).

---

## Coordinate Reference Systems

### `crs.wgs84_epsg` (int)
**Default:** `4326`  
EPSG code of the input GPS coordinate system (WGS84 latitude/longitude).

### `crs.utm_epsg` (int)
**Default:** `32633`  
EPSG code used for the internal local metric projection (UTM). Choose the correct UTM zone for your operating region.

---

## Example YAML

```yaml
valhalla_map_snap_publisher:
  ros__parameters:
    topics:
      gps: /simulated_gps_route
      out_pose: /map_snap/pose
    frame_id: map

    valhalla:
      base_url: http://localhost:8002
      trace_search_radius_m: 15.0
      candidate_radius_m: 10.0
      costing: auto
      shape_match: map_snap

    history:
      max_len: 20

    timer:
      period_s: 1.0

    uncertainty:
      sigma_osm_base: 1.5
      ambiguity_gap_m: 1.0
      sigma_match_ambiguous: 10.0
      sigma_perp_min: 0.5
      sigma_perp_max: 20.0
      sigma_par_min: 10.0
      sigma_par_factor: 5.0
      sigma_gps_fallback: 2.0

    gps:
      sigma_default: 6.0
      sigma_match_floor: 4.0

    ambiguity:
      hard_tie_tol_m: 0.05
      hard_tie_rel: 0.1
      soft_gap_m: 1.0
      sigma_penalty: 3.0

    crs:
      wgs84_epsg: 4326
      utm_epsg: 32633
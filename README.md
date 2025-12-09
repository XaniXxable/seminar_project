 # Troubleshooting

When no topics can be found use the following command:

```bash
ros2 daemon stop
ros2 daemon start
```

Forwarding xhost via

```bash
xhost +local:root
```
```
                                   ┌────────────────────────────┐
                                   │        Multi-Layer Map     │
                                   │ (Lanelet2 + Indoor + Grid) │
                                   └──────────────┬─────────────┘
                                                  │
                                        Map Adapter / Preprocessing
                                                  │
                                                  ▼
                                   ┌────────────────────────────┐
                                   │   Environment Detector      │
                                   │ (GPS/LiDAR/Camera-based)    │
                                   └──────────────┬─────────────┘
                                                  │
                                                  ▼
                                   ┌────────────────────────────┐
                                   │     Hybrid Map Matcher      │
                                   │ (Graph-based + LiDAR + PF)  │
                                   ├────────────────────────────┤
 Sensors →                         │ 1. Environment-aware       │
 ┌────────────────────────────────┐ │    candidate search        │
 │ /gps/fix (NavSatFix)           │ │ 2. Multi-sensor emission   │
 │ /imu/data (Imu)        ────────┼▶│    probability             │
 │ /wheel/odom (Odometry)         │ │ 3. Adaptive transition     │
 │ /scan (LaserScan)              │ │    probability             │
 │ /image (Camera)                │ │ 4. Most-likely pose        │
 └────────────────────────────────┘ └──────────────┬─────────────┘
                                                  │
                                                  ▼
                                   ┌────────────────────────────┐
                                   │   Adaptive Sensor Fusion    │
                                   │ (EKF/UKF/LIO/VIO + fallback)│
                                   ├────────────────────────────┤
                                   │ Fuses:                     │
                                   │ - Map-matched pose         │
                                   │ - IMU                      │
                                   │ - Odometry                 │
                                   │ - LiDAR odometry           │
                                   │ - Camera odometry          │
                                   │ Outputs: filtered pose     │
                                   └──────────────┬─────────────┘
                                                  │
                                 TF: map → base_link transform
                                                  │
                                                  ▼
                                   ┌────────────────────────────┐
                                   │   Localization Monitor     │
                                   │ (Quality, recovery)        │
                                   └──────────────┬─────────────┘
                                                  │
                                                  ▼
                                   ┌────────────────────────────┐
                                   │          Nav2              │
                                   │ (Planner: lane/grid-based) │
                                   └────────────────────────────┘
```

---

### **PoC Summary: Tram-Aware Map Matching with Valhalla**

#### **Goal:**
Build a **proof-of-concept (PoC)** system that uses **Valhalla** and **ROS** to:
- Match a robot’s GPS trajectory to **tram lines** (or roads) in an urban environment.
- Detect when the robot **enters/exits a tram line** and update its state accordingly.
- Provide a **corrected, map-matched pose** for downstream navigation.

---

### **How It Works:**

#### **1. Valhalla Setup**
- **Input:** OSM data (with tram lines tagged as `railway=tram`).
- **Configuration:**
  - Customize Valhalla’s `costing_options.json` to **prioritize tram edges** and **penalize roads/sidewalks** for the `tram` costing profile.
  - Rebuild Valhalla’s routing tiles with the new profile.

#### **2. Map Matching Pipeline**
- **Inputs:**
  - GPS fixes (`/gps/fix`).
  - Odometry/IMU (`/imu/data`, `/wheel/odom`) for dead reckoning.
- **Process:**
  1. For each GPS point, query Valhalla **twice**:
     - With `costing=auto` (for roads/sidewalks).
     - With `costing=tram` (for tram lines).
  2. **Combine results** and label edges by type (tram/road).
  3. **Select the best edge** based on:
     - Distance from GPS to edge.
     - Heading alignment.
     - Current robot state (`ON_TRAM` or `ON_ROAD`).
  4. **Update robot state** if the matched edge type changes (e.g., tram → road).
  5. **Project the robot’s pose** onto the matched edge and publish the corrected pose (`/map_matched_pose`).

#### **3. State Management**
- The robot maintains a **state** (`ON_TRAM` or `ON_ROAD`).
- State transitions are triggered by **matched edge type changes**.
- State is published (`/robot_state`) for visualization or downstream logic.

#### **4. Outputs**
- **Corrected Pose:** `PoseWithCovarianceStamped` (snapped to the matched edge).
- **Robot State:** `Int32` (`0` for road, `1` for tram).
- **Visualization:** RViz shows matched edges, robot pose, and state.

---

### **Key Features:**
✅ **Tram-Aware Matching:** Uses Valhalla’s custom costing to prioritize tram lines.
✅ **State Awareness:** Detects entry/exit from tram lines and updates robot state.
✅ **Sensor Fusion:** Combines GPS, odometry, and IMU for robust matching.
✅ **Modular Design:** Easy to extend for indoor maps or other transport layers.

---

### **What You Need to Do:**
1. **Set up Valhalla** with your city’s OSM data and the tram costing profile.
2. **Implement the ROS node** (Python) to query Valhalla and manage state.
3. **Test with real GPS logs** of tram rides and road segments.
4. **Tune Valhalla parameters** (`edge_cost`, `search_radius`, etc.) for accuracy.

---
### **Expected Outcome:**
- A robot that **knows when it’s on a tram line** and **corrects its pose** to match the map.
- A foundation for **extended localization** (e.g., indoor maps, multi-modal transport).
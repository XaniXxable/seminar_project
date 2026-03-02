uint32 edge_index

# identifiers / names
string way_id
string road_name
string ref
string pronunciation            # if present
string language                 # BCP47 if known (e.g., "de", "en-US")

# classification
ros2_valhalla_msg/RoadClass road_class               # string avoids enum lock-in
ros2_valhalla_msg/Surface surface                  # e.g., asphalt/gravel if known
bool is_oneway
bool is_tunnel
bool is_bridge
bool is_ramp
bool is_roundabout
bool is_ferry
bool is_private_access

# geometry/kinematics
float64 length_m
float64 speed_mps
float64 speed_limit_mps
float64 density

# lane / access
uint32 lane_count
string[] access_modes           # e.g., ["auto","bicycle"]
string[] restrictions           # textual tags

# administrative context
TraceAdmin admin

# optional node linkage
uint32 begin_node_index
uint32 end_node_index
uint64 way_id
uint64 valhalla_id
float64 length_m
float64 distance_from_start_node # length * source_percent_along

ros2_valhalla_msg/RoadClass road_class
ros2_valhalla_msg/Travers travers
ros2_valhalla_msg/Surface surface
ros2_valhalla_msg/Use use

bool drive_on_right
float64 speed_m
bool roundabout
bool bridge
bool tunnel
bool forward # Helps resolve ambiguity in direction.

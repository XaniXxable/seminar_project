std_msgs/Header header
string request_id

bool ok
string status_message

TraceInputPoint[] input
TraceMatchedPoint[] matched_points

TraceShapePoint[] matched_shape

TraceEdge[] edges
TraceNode[] nodes

# for debugging only
string raw_json
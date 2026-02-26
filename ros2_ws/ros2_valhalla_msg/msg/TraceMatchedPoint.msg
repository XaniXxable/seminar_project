uint32 index                    # aligns with TraceInputPoint index

# original fix timestamp is in input[index].fix.header.stamp
Wgs84PointStamped matched        # matched point with its own stamp

# match quality
bool is_valid
float64 distance_from_input_m

# certainty model output (your computed value)
float64 confidence              # (e.g., [0,1])

float64 likelihood
float64 ambiguity
float64 residual_m

Covariance2D matched_covariance
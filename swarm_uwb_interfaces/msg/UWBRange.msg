# Single UWB range measurement – all four ranging methods
int32   from_id       # robot that made the measurement
int32   to_id         # 0 = static anchor, >0 = robot ID
bool    is_anchor     # true if to_id == 0
bool    nlos          # true if NLOS condition was simulated

float64 true_range    # ground-truth distance (metres) – for evaluation only

# Four independent range estimates (metres)
float64 range_toa     # Time of Arrival
float64 range_tdoa    # Time Difference of Arrival (recovered range)
float64 range_rssi    # RSSI path-loss inversion
float64 range_rtt     # Round-Trip Time

# Fused range (filled by localizer after sensor fusion)
float64 range_fused
float64 range_fused_std   # standard deviation of fused estimate

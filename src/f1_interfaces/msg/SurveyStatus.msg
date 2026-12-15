# Source of the current map-frame boat pose during RTK + WT102 operation.
std_msgs/Header header
int32 trajectory_id
bool registered
bool position_fresh
bool heading_valid
string source
# Live outdoor-layer diagnostics. A valid pose alone cannot clear water.
bool water_updating
uint64 water_observations
# Sticky for the current survey. An observation or projection exceeded the extent limit.
bool water_capacity_exceeded
bool gyro_calibrated

include "pavo2_2d.lua"

-- Use the same tracking origin as localization.lua. Repeated near-stationary
-- scans in a small basin must accumulate enough evidence before map export.
options.tracking_frame = "base_link"
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.25
return options

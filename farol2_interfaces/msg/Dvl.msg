# Bottom-tracking DVL measurement. All vectors/covariances use the sensor
# axes of header.frame_id and refer to the sensor origin, not the body origin.
# Farol Isaac publishes forward/right/down sensor axes. The stamp is the
# measurement time, shared with measurement/velocity_over_ground.
std_msgs/Header header
uint64 sequence

uint8 STATUS_VALID=0
uint8 STATUS_DRY=1
uint8 STATUS_INSUFFICIENT_BEAMS=2
uint8 STATUS_INVALID_VELOCITY=3
uint8 STATUS_NO_MEASUREMENT=4
uint8 status
bool submerged
bool velocity_valid

geometry_msgs/Vector3 velocity # Bottom-relative XYZ velocity (m/s); NaN when invalid
float64[9] velocity_covariance # Row-major 3x3 covariance in sensor axes, (m/s)^2; NaN when invalid

float64 min_range # Configured minimum slant range (m)
float64 max_range # Configured maximum slant range (m)
# All beams are included, even on dropout. Beam count/order is instrument-specific;
# Farol Isaac supplies ids 0..3; default native azimuths are 45/135/225/315 deg.
DvlBeam[] beams

std_msgs/Header header
# idle, selecting, waiting, tracking, reached, failed
string state
# Reference currently being streamed: idle, depth, altitude.
string mode
# True while the manager is publishing a held reference, including while waiting for feedback.
bool reference_active
# Current tolerance check while holding a target; latched true after surface completes.
bool reached
# Metres. NaN when there is no held target or no valid, fresh measurement.
float32 target
float32 measurement
# target - measurement, in metres; NaN when unavailable.
float32 error
string message

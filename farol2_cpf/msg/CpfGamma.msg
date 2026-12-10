# Fleet identity is the Farol2 vehicle_id, also used as the topology row/column.
std_msgs/Header header
uint32 vehicle_id
float64 gamma
float64 vd
# False withdraws a stopped/stale vehicle from coordination immediately.
bool active

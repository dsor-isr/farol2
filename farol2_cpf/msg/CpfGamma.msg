# One fleet member's progress, exchanged on /cpf/<fleet>/gamma.
std_msgs/Header header
# The sender, e.g. myellow0. Each receiver finds it in its own member list and
# ignores senders that are not in it.
string vehicle
float64 gamma
float64 vd
# False withdraws a stopped/stale vehicle from coordination immediately.
bool active

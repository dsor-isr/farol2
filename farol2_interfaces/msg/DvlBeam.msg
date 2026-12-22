# One DVL beam, expressed in the parent Dvl.header.frame_id.
# id identifies the transducer; missing beams retain their id and direction.
uint8 id
geometry_msgs/Vector3 direction # Unit vector along the outgoing acoustic beam

bool valid
float64 range # Slant range (m); +inf when invalid
float64 range_variance # m^2; NaN when invalid
float64 radial_velocity # m/s, positive for sensor motion along direction toward the bottom
float64 radial_velocity_variance # (m/s)^2; NaN when invalid

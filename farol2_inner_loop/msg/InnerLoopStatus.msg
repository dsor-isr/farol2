std_msgs/Header header
string velocity_mode
# Effective control: attitude, survey_course_ground, angular_velocity, mixed, idle.
string attitude_mode
# Configured attitude feedback to resume when body-rate commands are absent.
string attitude_reference_mode
string vertical_mode
string vertical_reason
# Ordered Fx, Fy, Fz, Tx, Ty, Tz. Empty source means no owner.
string[6] source
bool[6] active
string[6] reason

# Direct open-loop RPM output is independent of the six force/torque channels.
bool rpm_active
string rpm_reason

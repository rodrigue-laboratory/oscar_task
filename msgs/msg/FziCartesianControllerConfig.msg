float64 error_scale             # Scale the PID controlled error uniformly with this value (min=1.0, default=0.0, max=10)
int32   iterations              # Number of solver iterations per control cycle (min=10, default=1, max=100)
bool    publish_state_feedback  # Whether or not to publish the controller's current end-effector pose and twist (default=false)

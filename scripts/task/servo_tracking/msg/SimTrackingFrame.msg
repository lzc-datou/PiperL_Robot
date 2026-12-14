# RViz only. The header is the stamp of the simulated joint feedback.
std_msgs/Header header
float64[6] feedback
bool has_target
# BOARD stays the default for the independent visual simulation.
uint8 BOARD=0
uint8 MARKER=1
uint8 POINT=2
uint8 reference
geometry_msgs/Pose board
float64[2] size_m
float64 distance_m
# MARKER is the latest drag sample, never a command or an extrapolation.
geometry_msgs/Pose marker
# POINT must show the exact validated planning branch.
float64[6] preview

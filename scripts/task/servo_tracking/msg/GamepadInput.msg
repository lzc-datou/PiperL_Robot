std_msgs/Header header
string guid
string source
string device_name
string connection_type
uint64 generation
uint64 sequence
# Latest safety edges in this connection generation; zero means none observed.
uint64 b_press_sequence
uint64 lb_release_sequence
bool connected
bool link_verified
bool mapping_verified
float32[4] axes
int8[4] dpad
bool lb
bool b
bool home

# ANPP packet 29. Header stamp is receipt time; device time is valid only when time_valid is true.
# Position and velocity are not corrected for antenna position or lever-arm offsets.
std_msgs/Header header
adnav_interfaces/ANPPHeader anpp_header

uint32 unix_time_seconds
uint32 microseconds
float64[3] position  # latitude and longitude in radians, height in metres
float32[3] velocity  # north, east, down in m/s; valid when velocity_valid
float32[3] position_standard_deviation  # latitude, longitude, height in metres
float32 tilt  # radians; valid when tilt_valid
float32 heading  # radians; valid when heading_valid
float32 tilt_standard_deviation  # radians; valid when tilt_valid
float32 heading_standard_deviation  # radians; valid when heading_valid

# Preserve all flag bits as well as their decoded meanings.
uint16 flags
uint8 fix_type
bool velocity_valid
bool time_valid
bool external_gnss
bool tilt_valid
bool heading_valid
bool floating_ambiguity_heading
# Antenna and receiver fault bits may be unavailable for some GNSS receivers.
bool antenna_1_disconnected
bool antenna_2_disconnected
bool antenna_1_short
bool antenna_2_short
bool gnss_1_failure
bool gnss_2_failure

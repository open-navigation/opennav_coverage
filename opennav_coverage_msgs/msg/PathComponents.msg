# An ordered set of swaths (if route generated) and turns (if path generated)
# Headland passes are part of turns

# Section types, as in Fields2Cover
uint8 SWATH=1
uint8 TURN=2
uint8 HL_SWATH=3  # headland pass

std_msgs/Header header
opennav_coverage_msgs/Swath[] swaths
nav_msgs/Path[] turns
bool contains_turns
bool swaths_ordered

# Per-pose velocity (m/s), direction flags and section type, parallel to nav_path.poses.
# Populated only when generate_path=true. Empty when path is not generated.
float64[] velocities
bool[] is_backward
uint8[] section_types

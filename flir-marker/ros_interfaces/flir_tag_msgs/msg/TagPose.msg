# Pose of one configured tag in the optical frame of TagPoseArray.header.
# detected: a real valid detection in this camera frame.
# buffered: usable last-known pose, NOT detected in this frame.
# If both are false, pose is unset and MUST NOT be used.
uint32 tag_id
string category
bool detected
bool buffered
# Original measurement time/frame, never refreshed by buffering.
builtin_interfaces/Time measurement_stamp
int64 measurement_frame_number
geometry_msgs/Pose pose
float64 tag_size_m
string reason

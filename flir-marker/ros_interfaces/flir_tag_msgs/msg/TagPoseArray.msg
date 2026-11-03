# One camera frame/status. tags[0] is object; tags[1] is robot.
# A buffered tag uses its OWN original measurement_stamp/frame, not this header.
# Stamp is host frame-receive time, not the camera exposure time.
std_msgs/Header header
string tag_family
int64 camera_frame_number
# Stable source identity (camera serial), independent of changing IP addresses.
string camera_id
TagPose[2] tags

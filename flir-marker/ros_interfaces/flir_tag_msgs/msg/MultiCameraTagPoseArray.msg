# Latest independent readings from BOTH cameras. No common optical frame.
# This header is publication time only; use each cameras[i].header timestamp
# for freshness. Publishing again MUST NOT refresh a camera measurement.
std_msgs/Header header
TagPoseArray[] cameras

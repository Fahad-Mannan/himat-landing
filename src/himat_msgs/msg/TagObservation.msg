# One AprilTag observation, expressed in camera, body and local frames.
# header.stamp = image stamp; header.frame_id = local frame ("map", MAVROS local ENU).
std_msgs/Header header
string camera                       # "down" | "front"
int32 tag_id
float32 decision_margin
float32 pixel_size                  # mean edge length of the detected quad [px]
geometry_msgs/Point p_cam           # tag centre in the camera optical frame [m]
geometry_msgs/Quaternion q_cam_tag  # tag orientation in the camera optical frame
geometry_msgs/Point p_body          # tag centre in base_link (FLU) [m]
geometry_msgs/Point p_local         # tag centre in map (ENU) [m]
geometry_msgs/Vector3 p_rel_level   # tag minus vehicle (base_link) in level ENU axes, attitude at image time [m];
                                    # independent of EKF position (drift-free relative measurement)
geometry_msgs/Quaternion q_local_tag  # tag orientation in map (tag x right, y image-top, z up)
float32 range_m                     # |p_cam|
float32 view_angle_deg              # angle between the camera ray and the tag normal
float32 pose_dt_s                   # image stamp minus nearest vehicle-pose stamp used
bool pose_extrapolated              # true if the image stamp was outside the pose buffer

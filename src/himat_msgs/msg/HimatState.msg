# HiMAT controller state, published every control cycle (20 Hz). Local frame = map (MAVROS ENU).
std_msgs/Header header
string state                          # SEARCH_GUIDANCE, APPROACH, HANDOFF, ALIGN, DESCEND, LOST_LANDING, LOST_ALL, LAND, ABORT, DONE
string variant                        # handoff variant / method name
geometry_msgs/Point vehicle_local
geometry_msgs/Point target_local      # horizontal target (z = altitude target)
geometry_msgs/Vector3 cmd_vel         # commanded velocity (ENU)
bool pred_tagframe_valid              # landing-tag prediction from ID 0 with b in the guidance-tag frame
geometry_msgs/Point pred_tagframe
bool pred_enu_valid                   # landing-tag prediction from ID 0 with b in surveyed ENU
geometry_msgs/Point pred_enu
bool landing_valid                    # landing-tag estimate from ID 1 observations
geometry_msgs/Point landing_est
float32 height_above_tag              # base_link height above the tag plane (estimate)
float32 horiz_err_est                 # |vehicle - target| horizontal (estimate)
float32 guidance_age_s                # time since last ID 0 observation (-1 = never)
float32 landing_age_s                 # time since last ID 1 observation (-1 = never)

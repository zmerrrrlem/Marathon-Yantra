std_msgs/Header header
string kind            # "forward", "left", "right", "finish"
string marker_name     # e.g. "m007_left", "finish_line"
float32 dx             # meters ahead in robot base_link frame (+X)
float32 dy             # meters left in robot base_link frame (+Y)
float32 bearing_rad    # atan2(dy, dx) in radians (+ = left / CCW)
float32 confidence     # [0.0, 1.0] (1.0 in dummy vision)

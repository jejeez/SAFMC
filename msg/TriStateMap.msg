# The shared exploration map (plan.md section 10). PROPOSED: the teammate doing map merging must agree.
std_msgs/Header header          # frame: map
uint8 UNEXPLORED=0
uint8 EXPLORED=1                # the camera has covered it
uint8 OCCUPIED=2                # the LiDAR sees an obstacle
uint8 drone_id
nav_msgs/MapMetaData info       # resolution, width, height, origin
uint8[] data                    # width*height values, row-major, x fastest

# Yaw-aligned grid in header.frame_id, world vertical.
# Requires size_x_m / resolution and size_y_m / resolution to be integers (closed interval points).
# X covers [offset_x - (size_x - 1)*resolution/2, offset_x + (size_x - 1)*resolution/2] (ascending)
# Y covers [offset_y - (size_y - 1)*resolution/2, offset_y + (size_y - 1)*resolution/2] (ascending)
# data[y * size_x + x] = sensor_z - ground_z [m], finite only, before policy height_offset.
std_msgs/Header header
builtin_interfaces/Time measurement_stamp
float32 resolution
uint32 size_x
uint32 size_y
float32 offset_x
float32 offset_y
string ordering
float32[] data

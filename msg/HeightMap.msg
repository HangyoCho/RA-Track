std_msgs/Header header
nav_msgs/MapMetaData info
float32[] top
float32[] bottom

# Multi-floor support
uint8 max_layers
float32[] floors
# floors is packed: size = width * height * max_layers
# floors[cell * max_layers + layer] = floor z (NAN if no floor at that layer)
# layers are sorted by z ascending per cell

# Wall z range per cell (NAN if no wall)
float32[] wall_z_min
float32[] wall_z_max

# Hole-filled cell flag (1 = interpolated, 0 = measured)
uint8[] filled

# Dominant ground-plane normal (unit vector, +z hemisphere). Zero vector if unavailable.
geometry_msgs/Vector3 ground_normal

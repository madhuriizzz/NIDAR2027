# Published by detector on <id>/detector/blobs: candidate survivors in pixel coordinates.
# header.stamp = time the image was received on the drone (same clock as the pose).
std_msgs/Header header
uint32 width
uint32 height
float32[] u                  # centroid column, pixels
float32[] v                  # centroid row, pixels
float32[] area               # pixels

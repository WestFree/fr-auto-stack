# 单次测量帧内的有效目标检测快照。
# objects 为空且 header 有效时，表示当前帧未检测到目标。
std_msgs/Header header
DetectedObject[] objects

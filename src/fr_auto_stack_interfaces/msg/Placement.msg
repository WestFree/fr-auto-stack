# 排样计划中的单个放置目标。
# pose 是待放置物体的顶面中心在计划 header 坐标系下的位姿。
# rotated=true 表示物体绕托盘 +z 轴旋转 +90 度。
uint32 index
geometry_msgs/Pose pose
bool rotated

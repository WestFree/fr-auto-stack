# 有效的托盘检测结果。
# pose 是托盘顶面中心在 header.frame_id 坐标系下的位姿；x 轴沿长边，
# y 轴沿短边，z 轴为顶面朝外的法线方向。
# size 为沿托盘自身 x/y/z 轴的外形尺寸，单位为米。
std_msgs/Header header
string tray_id
geometry_msgs/Pose pose
geometry_msgs/Vector3 size
float32 confidence

# 单个有效目标检测结果。
# pose 是物体顶面中心在 header.frame_id 坐标系下的位姿；x 轴沿长边，
# y 轴沿短边，z 轴垂直于顶面并朝外。
# /vision/bottle_axis 上 pose 的原点为瓶轴中心，x 轴为瓶体水平长轴。
# size 为沿物体自身 x/y/z 轴的外形尺寸，单位为米。
std_msgs/Header header
string object_id
string class_name
geometry_msgs/Pose pose
geometry_msgs/Vector3 size
float32 confidence

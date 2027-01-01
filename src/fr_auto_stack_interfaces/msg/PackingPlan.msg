# 排样计算结果。
# success 为 false 时，error_code 必须为非 OK，且 placements 必须为空。
std_msgs/Header header
bool success
string error_code
string message
Placement[] placements

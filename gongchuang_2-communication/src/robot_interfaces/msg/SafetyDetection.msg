std_msgs/Header header
string flag
bool detected
bool full
bool ok
# 原图像素坐标。
geometry_msgs/Point32[] polygon
# 底部三分之一画面里本方颜色的占比，ground_team 为空表示没有队伍信息。
string ground_team
float64 ground_ratio

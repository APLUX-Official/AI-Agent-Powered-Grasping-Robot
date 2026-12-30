# 视觉节点计算出的单次抓取目标。所有长度使用米，位姿位于 base_link。
std_msgs/Header header
string target_name
geometry_msgs/Pose grasp_pose
geometry_msgs/Pose pre_grasp_pose
float64 suggested_gripper_position
float64 confidence

# 一整圈雷达点云，逐点携带真实角度和采样时间，不做栅格化。
#
# 数组等长，按采样时间顺序排列：time_offset_us 单调递增；angles 为 ROS 约定
# （逆时针为正，0 = 雷达 x 轴），顺时针雷达使 angles 递减并在 0/2π 处回绕。

std_msgs/Header header    # stamp 为本圈第一个点的采样时间

uint32 rev_seq            # MCU 圈序号，与 LIDAR_SCAN_SEGMENT.rev_seq 一致
uint32 point_count        # 各数组长度，便于校验
float32 scan_time         # 本圈周期 [s]

float32[] ranges          # 距离 [m]，无效点为 +inf
float32[] angles          # 逐点角度 [rad]，范围 [0, 2π)
uint32[] time_offset_us   # 相对 header.stamp 的采样时间偏移 [us]，单调递增
uint8[] intensities       # 原始强度 0..255

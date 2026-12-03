# 定时速度，对应下位机 CMD_VEL_TIME（0x02）。
# 按 twist 跑 dur_ms 后自动停车，停车时刻精度 1 ms。
# twist 与 /block_perception/odom_aligned 一致：x 向前、y 向左，单位 m/s、rad/s；节点直通。
geometry_msgs/Twist twist
uint16 dur_ms

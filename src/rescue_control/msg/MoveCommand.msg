# 开环定点移动，对应下位机 CMD_MOVE（0x03）。
#
# 坐标与 /block_perception/odom_aligned 一致：x 向前、y 向左，单位 cm。
# 下位机已同步为同一约定，节点直通，不做轴交换。
# 下位机把速度夹在 5~100 cm/s；没有位置闭环，落点误差几 cm 到几十 cm。
int16 x_cm
int16 y_cm
uint16 speed_cm_s

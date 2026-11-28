# 车体系开环定点移动，对应下位机 CMD_MOVE（0x03）。
#
# 坐标按 ROS base_link 约定：x 向前、y 向左，单位 cm。
# 下位机内部是 x 向右、y 向前，节点里统一换算，调用侧不用管。
# 下位机把速度夹在 5~100 cm/s；没有位置闭环，落点误差几 cm 到几十 cm。
int16 x_cm
int16 y_cm
uint16 speed_cm_s

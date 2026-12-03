# 下位机 EVENT（0x06）：异步事件。
# code=2 收到急停；code=3 CMD_POSE 超时（已停车、退出场地系模式）。
uint8 code
uint8 data

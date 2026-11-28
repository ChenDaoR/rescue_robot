# 下位机 ACK（0x00）：确认上行的 CMD_MOVE / CMD_VEL_TIME / CMD_SERVO / ESTOP。
# CMD_VEL 在 HOST 模式下正常接受时不回 ACK。
uint8 cmd_type
uint8 cmd_seq
uint8 result      # 0 成功 / 1 帧错 / 2 不支持 / 3 当前模式拒绝

# 下位机 MOVE_DONE（0x08）：CMD_MOVE / CMD_VEL_TIME 结束或被打断。
# CMD_VEL 永远不会产生本消息。
uint8 cmd_type  # 0x02 = CMD_VEL_TIME，0x03 = CMD_MOVE
uint8 cmd_seq   # 原始指令的 SEQ，用于配对
uint8 result    # 0 正常跑完 / 3 被打断

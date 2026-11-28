# 舵机控制，对应下位机 CMD_SERVO（0x04）。
uint8 id          # 1 或 2，其它值下位机回 ACK(2)
float32 angle_deg # 0~270，270 度舵机；135 是上电中位

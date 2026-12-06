# 下位机 FIELD_STATUS（0x01）：比赛场地信息，长按确认后连发 10 帧。
# 上位机只能靠这一帧得知出生点和颜色。
uint8 spawn_id  # 出生点 1~4
uint8 safe_zone # 1 红 / 2 蓝

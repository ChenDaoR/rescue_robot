# 下位机 STATE（0x02）：上电 1 次，之后只在控制源变化时发。
uint8 source    # 0 遥控 / 1 上位机 / 2 强制停车
uint16 fault    # 故障位图，目前恒 0
uint32 uptime_ms

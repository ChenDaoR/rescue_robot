# 场地系速度 + 车头朝向，对应下位机 CMD_POSE（0x07）。
# 场地系（与 /block_perception/odom_aligned 同向）：+x 向前、+y 向左，俯视逆时针为正。
float32 vx_w # 场地系 x 速度，m/s（建议 |v| ≤ 1.3）
float32 vy_w # 场地系 y 速度，m/s
float32 yaw  # 车头朝向，rad，0 = +x，俯视逆时针为正（内部归一到 0~360°）
float32 wz   # 自转角速度，rad/s，俯视逆时针为正（建议 |wz| ≤ 13）

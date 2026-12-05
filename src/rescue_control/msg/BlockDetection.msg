# 与 block_localizer/BlockDetection 字段完全一致（md5 兼容，可直接订阅）。
# 相机坐标系下的一个物块：只有相对量，不含任何位姿信息。
uint8 class_id          # 0 material / 1 danger / 2 core / 3 casualty
string class_name       # 类别可读名
float32 confidence      # YOLO 置信度
float32 forward_m       # 相机系 x：向前为正
float32 left_m          # 相机系 y：向左为正
float32 range_m         # 相机到地面落点的水平距离
float32 bearing_deg     # 相对光轴的方位角，图像右侧为正
float32 v_px            # 实际参与解算的像素行

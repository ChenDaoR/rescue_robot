# 近端框口判定：110° 时套取框在共用相机图像里的开口多边形，
# 用完整 bbox（考虑物块体积）判断框内目标数量，决定是微调、打散还是直接套取。
std_msgs/Header header

bool valid              # 本周期检测可用
bool frame_known        # 框口多边形已标定
uint8 target_count      # 画面内目标类别检测总数
uint8 inside_target_count   # 完整落在框口内的目标数
uint8 partial_target_count  # 与框口相交但没完整落入的目标数
uint8 inside_other_count    # 与框口相交的非目标物块数
bool suitable           # 框内和压边合计恰有 1 个目标，且没有其他类别
bool separable          # 可微调以保留单个目标
bool forbidden_blocked  # danger 与框口相交
float32 pair_gap        # 框内两块沿连线方向的归一化间隙（负值=重叠）
float32 adjust_vx       # 微调时车体系单位移动方向，+x 前
float32 adjust_vy       # +y 左
float32 keeper_u        # 建议保留块的锚点
float32 keeper_v
int16 keeper_class_id   # 建议保留块的类别；-1 表示没有保留块
uint64 detection_seq    # 原始检测消息序号；重复反馈沿用同一序号
float32 other_u         # 建议移出框口的另一块锚点
float32 other_v
float32 confidence      # 0..1
string state            # uncalibrated / no_target / single_ok / pair_separated
                        # / pair_tight / multi / partial / other_block

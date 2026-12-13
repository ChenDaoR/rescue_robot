# 近距校准节点 -> 决策层的行为反馈。
# 校准节点自己根据近处相机的原始图像 / 原始 YOLO 框计算控制量；
# 决策层只做限幅、超时与停车兜底，不参与校准算法本身。
# 替换校准节点时，只要保持本消息字段不变，行为树与 decision_node 不用改。
std_msgs/Header header

bool valid              # 本周期有可用估计
bool ready_to_enclose   # 物块已确认在框内且周围没有第二块，可以直接落框
bool centered           # 目标锚点已稳定落在中心邻域内（不要求只有一块）
bool target_in_frame    # 近端目标区域内出现目标，可用于流程一触发打散
float32 vx              # 建议车体速度，+x 前，m/s
float32 vy              # 建议车体速度，+y 左，m/s
float32 wz              # 建议角速度，俯视逆时针为正，rad/s
float32 err_u           # 归一化图像横向误差：目标锚点 - 区域中心
float32 err_v           # 归一化图像纵向误差
float32 confidence      # 0..1，估计质量
int16 target_class_id    # 当前对准目标类别；-1 表示没有目标
string state            # 调试状态：centering / ready / multi / no_target ...

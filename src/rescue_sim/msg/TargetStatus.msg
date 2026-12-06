# 单个目标在场地中的判定状态
string name
string type              # supply|core|injured|hazard|unknown
string placement         # FREE|RED_SUPPLY|RED_INJURED|RED_WRONG|
                         # BLUE_SUPPLY|BLUE_INJURED|BLUE_WRONG|
                         # OUT_OF_FIELD|MISSING
string credited_team     # red|blue|""
bool settled             # 已获得有效分
bool penalized           # 已因放错区域扣过分（每目标每场最多一次）
int32 points             # 本目标当前净得分
geometry_msgs/Pose pose
float64 stable_time      # 当前 placement 已稳定时长（仿真秒）

std_msgs/Header header
uint32 seq
string event_type        # MATCH_START|MATCH_END|TARGET_SETTLED|WRONG_AREA|
                         # OUT_OF_FIELD|TARGET_RETURNED|ROBOT_OPPONENT_ZONE|
                         # PREREQUISITE_VIOLATION|HAZARD_IN_ZONE|
                         # HAZARD_OUT_OF_FIELD|TIME_UP|ALL_TARGETS_PLACED|
                         # SCENE_RESET|ENV_COMMAND
string team
string target_name
string target_type
string zone              # red|blue|""
int32 points             # 本事件分数增量
string message

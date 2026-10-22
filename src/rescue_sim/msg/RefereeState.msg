std_msgs/Header header
string match_state       # IDLE|READY|RUNNING|FINISHED
string end_reason
string team              # 我方 red|blue
string opponent_team
int32 start_zone
float64 duration
float64 elapsed
float64 remaining
bool physics_paused
int32 red_score
int32 blue_score
int32 own_score
int32 opponent_score
uint32 scene_epoch
uint32 catalog_revision
TargetStatus[] targets

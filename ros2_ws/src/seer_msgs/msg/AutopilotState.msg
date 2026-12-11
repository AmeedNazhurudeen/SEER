std_msgs/Header header
string mode            # off | hold | mission | done
uint8 leg
uint8 legs
float32 depth_target
float32 yaw_target_deg
bool blocked           # forward speed limited to zero by the sonar
float32 speed_limit    # 0..1 scale applied to forward speed

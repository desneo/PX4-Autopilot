uint64  timestamp
uint64  timestamp_seekerdata
uint8   self_check_result
uint8   work_status
float32 track_confidence
float32 track_box_width
float32 track_box_height
float32 los_rate_pitch
float32 los_rate_yaw
float32 misalign_pitch
float32 misalign_yaw
float32 frame_angle_pitch
float32 frame_angle_yaw
bool    bool_search
bool    bool_request
uint8   arming_state
float32 current_roll
float32 current_pitch
float32 current_yaw
float32 current_vx
float32 current_vy
float32 current_vz
float32 current_posn
float32 current_pose
float32 current_posd
float32 current_thr
float32 current_vel_mag
float32 houver_thr
float32 p
float32 q
float32 r
float32 time_gate
uint8   guided_state
uint64  cmd_timestamp
uint32  cmd_command
float32 cmd_param1
float32 cmd_param2
float32 cmd_param3
float32 cmd_param4
float32 cmd_param5
float32 cmd_param6
float32 cmd_param7
float32 cmd_valid
uint8 desired_state # 0 = Stop、1 = Start
uint8 ready      # 0 = NoReady、1 = ready
uint8 ready_msg  #
uint8 state      # 0 = NotStarted、1 = Striking、 2 = Succeeded、 3 = Failed

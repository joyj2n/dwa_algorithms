# TrajectoryRequest.msg
std_msgs/Header header
float32[] current_state  # [x, y, yaw, velocity, steering]
float32[] goal_point     # [x, y]
float32[] obstacles      # [x1, y1, x2, y2, ...]
int32 num_trajectories
float32 predict_time

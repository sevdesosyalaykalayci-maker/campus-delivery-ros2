# Periodically published by every robot (shared with the fleet and the other robot).
uint8 IDLE=0
uint8 PLANNING=1
uint8 NAVIGATING=2
uint8 LOADING=3
uint8 UNLOADING=4
uint8 BLOCKED=5

string robot_id
geometry_msgs/PoseStamped pose    # pose in the shared "map" frame
uint8 state
float32 current_load_kg
float32 capacity_kg
string[] onboard_request_ids
string current_target_location

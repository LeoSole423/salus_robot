# Closed-loop controller evidence, published by the FollowPath plugin.
uint8 PLAN_RECEIVED=1
uint8 COLLISION_PREDICTED=2
uint8 COMMAND_PREVIEW=3

builtin_interfaces/Time stamp
uint8 kind
# Counter scoped to the controller plugin instance.
uint64 plan_sequence
# Original planner header, before RPP prunes the path.
std_msgs/Header path_header
uint32 pose_count
# Successful RPP command for the loaded plan (used as restart evidence).
float64 curvature

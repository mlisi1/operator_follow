# One tracked person in hi-vis clothing (operator_tracker). Not used to choose who to follow.
uint8 PROBABLE = 1    # orange without tape yet, or tape on something that never moved
uint8 CONFIRMED = 2
uint32 id
uint8 status
uint8 color           # CandidateColors: 0 unknown, 1 yellow, 2 orange
geometry_msgs/Point position   # frame of the array header
geometry_msgs/Vector3 velocity # over the ground, same frame [m/s]
float32 variance      # position variance per axis [m^2]
float32 age_unseen    # time since last lidar hit [s]

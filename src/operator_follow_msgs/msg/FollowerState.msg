# State of operator_tracker. Published on every change and periodically.
uint8 IDLE = 0
uint8 LOCKING = 1
uint8 FOLLOWING = 2
uint8 AMBIGUOUS = 3
uint8 LOST_HOLD = 4

std_msgs/Header header
uint8 state
string reason                    # why the last transition happened
builtin_interfaces/Time since    # when the current state was entered

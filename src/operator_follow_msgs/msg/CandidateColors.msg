# Vest colour of each candidate in the OperatorCandidateArray with the same stamp (same order).
uint8 UNKNOWN = 0     # not in view, no vest-coloured patch, or two people share the patch
uint8 YELLOW = 1
uint8 ORANGE = 2
std_msgs/Header header
uint8[] color
float32[] area        # size of the patch [m^2]
float32 processing_ms

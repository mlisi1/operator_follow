# One lidar cluster that may be an operator in hi-vis clothing (reflective_cluster_detector).
# Positions are in the frame of the parent OperatorCandidateArray header (base_link).

uint8 FLAG_GEOMETRY_OK = 1       # size and shape of a standing person (within sensor visibility)
uint8 FLAG_HAS_REFLECTOR = 2     # >= min reflective points at plausible body heights
uint8 FLAG_SIGN_LIKE = 4         # reflective part high, large or dominant (sign, delineator)
uint8 FLAG_CAR_LIKE = 8          # too wide/long, or only a low small reflector (plate, tail light)
uint8 FLAG_TOP_TRUNCATED = 16    # top above the highest ring at this range: height is a lower bound
uint8 FLAG_BOTTOM_HIDDEN = 32    # ground not visible under the cluster at this range
uint8 FLAG_FROM_DEPTH = 64       # from D456 depth, front or back (depth_person_detector), not the lidar: never any tape

geometry_msgs/Point position     # cluster centroid (x, y), z = local ground height [m]
float32 range                    # horizontal distance from base_link [m]
float32 height                   # top above local ground [m]
float32 bottom                   # lowest point above local ground [m]
float32 width                    # extent along the major horizontal axis [m]
float32 depth                    # extent along the minor horizontal axis [m]
uint32 n_points
uint32 n_reflective              # points with intensity >= reflective threshold
uint32 n_reflective_rings        # distinct lidar rings among reflective points
float32 reflective_fraction      # n_reflective / n_points
float32[] band_heights           # reflective bands (height above ground of each band centre) [m]
float32 max_intensity
float32 geometry_score           # 0..1
float32 reflective_score         # 0..1, single-scan evidence
float32 static_seconds           # how long reflective returns have stayed in the same odom cells [s]
uint8 flags

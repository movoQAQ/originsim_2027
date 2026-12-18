uint8 TENTATIVE=0
uint8 MOVING=1
uint8 QUASI_STATIC=2

uint32 id
uint8 state
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
float32 radius_m
geometry_msgs/Vector3 bbox_size
float32 confidence

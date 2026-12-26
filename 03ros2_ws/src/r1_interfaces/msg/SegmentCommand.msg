# Mission and base run on the same RK host. No motion is authorized by upload alone.
uint8 UPLOAD=1
uint8 START=2
uint8 PULSE=3
uint8 CANCEL=4
uint8 action
uint32 token
uint64 sent_ns
uint32 timeout_ms
float64[3] map_from_odom
r1_interfaces/MotionSegment[<=24] parts

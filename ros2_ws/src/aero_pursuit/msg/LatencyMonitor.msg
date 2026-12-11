# Ages along the perception -> control chain (chain_monitor.py, /monitor/latency), at 2 Hz.
# For each stage: age = (clock when chain_monitor received the message) - header.stamp, i.e. how old
# the information is when it gets there. The stamp travels with the image: the detection, the 3D
# position and the filter estimate keep the stamp of the image they came from, so their age is the
# time since the camera took the picture. Statistics over the last `window` seconds.
std_msgs/Header header
float32 window               # [s]
string[] stage               # e.g. camera, detection, position_3d, estimate, control
float32[] age_last           # [ms]
float32[] age_mean           # [ms]
float32[] age_p99            # [ms]
float32[] age_max            # [ms]
float32[] rate               # messages per second
float32[] max_gap            # longest interval between two messages [ms]

# Something the target estimator (target_estimator_node) did to its filter, published when it
# happens on /target_estimator/events. Used by the GCS (Monitor tab) and chain_monitor.py.
std_msgs/Header header    # stamp: the measurement that caused it (now for SOURCE and MODEL)
uint8 INIT=0              # first measurement: the filter starts on it
uint8 TIMEOUT=1           # gap since the previous measurement > reset_timeout (or time went back)
uint8 GATING=2            # max_gate_rejections measurements rejected in a row: restart on this one
uint8 REJECTED=3          # one measurement outside the gate (chi² > gating_chi2): prediction only
uint8 SOURCE=4            # measurement source changed (vision <-> target TF)
uint8 MODEL=5             # filter parameters changed (kf_model, noises): rebuilt
uint8 kind
string kind_name
float32 gap               # time since the previous measurement [s] (NaN if none)
float32 nis               # normalized innovation squared of this measurement (NaN if not computed)
uint32 resets             # resets so far (INIT, TIMEOUT, GATING, SOURCE, MODEL)
uint32 rejections         # rejected measurements so far

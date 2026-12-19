# The filter's surprise at each measurement (target_estimator_node, /target_estimator/innovation),
# accepted or rejected by the gate. Works with real measurements too (no simulator truth needed).
#   innovation y = z - predicted position: how far the measurement fell from the prediction
#   S = H P H' + R: how far the filter expected it to fall (its own doubt + the measurement noise)
#   NIS = y' S^-1 y: surprise against expected surprise. An honest filter (Q and R true to the
#   world) averages 3 (one per axis); above: it trusts itself too much; below: too little.
std_msgs/Header header       # stamp of the measurement (ENU frame of the estimate)
float32[3] innovation        # y [m]
float32[3] sigma             # sqrt of the diagonal of S [m]: the expected surprise per axis
float32 nis                  # y' S^-1 y of this measurement
bool accepted                # false: NIS > gating_chi2 (prediction only)
# Over the last `window` seconds of measurements:
float32 window
uint32 samples
float32 mean_nis
float32 mean_nis_lo          # 95 % band of mean_nis for an honest filter with this many samples
float32 mean_nis_hi          #   (chi² with 3*samples degrees of freedom, divided by samples)
